"""Chunk frame accounting and complete, raw temporal retrieval without a simulator."""
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock

import numpy as np

from amp.geometry.embodiment import Embodiment
from amp.robot_server.executor import Executor
from amp.robot_server.tactile import HISTORY_SECONDS
from .helpers import frames, observation
from .test_api import dispatch, sdk, server


def executing_server(enabled=True):
    srv = server(enabled)
    srv.embodiment = srv.obs.embodiment = Embodiment.droid()
    srv.trace = srv.log = Mock()
    srv.world.gripper_opened.return_value = (None, None)
    srv.episode.step = 0
    srv.episode.abort = srv.episode.publishing = None
    srv.episode.set_mode = lambda mode: setattr(srv.episode, 'mode', mode)
    srv.planning = NS(on_chunk_done=Mock(), kick=Mock(), holding_turn=lambda: False,
                      executing=lambda: False)
    srv.executor = Executor(srv, NS(lead=False, handoff=False))
    srv.executor._expect = Mock()
    srv.executor._learn_masks = Mock(return_value=None)
    srv.executor._trace_chunk = Mock()
    srv.ingest(observation(frames()))
    return srv


def begin(srv, n=2):
    result = NS(actions=np.zeros((n, 8)), tcp_planned=np.zeros((n, 7)),
                start_q=np.zeros(7), dt=.04)
    with srv.cond:
        return srv.executor.begin_chunk('plan', {}, result)


def action(srv):
    srv.executor._dispense(srv.executor.chunk)


def finish(srv):
    with srv.cond:
        return srv.executor.drop('done')


class ChunkTests(unittest.TestCase):
    def test_ranges_complete_sdk_samples_and_old_id(self):
        srv = executing_server()
        first = begin(srv)
        action(srv)
        srv.ingest(observation(frames(20), step=2))
        action(srv)
        srv.ingest(observation(frames(30, received=False), step=3))
        entry = finish(srv)
        self.assertEqual(entry['frame_seq_range'], [2, 3])
        np.testing.assert_allclose(entry['sim_time_range_s'], [.08, .12])
        # A later frame must not enter this chunk, but shifts its relative times.
        srv.ingest(observation(frames(40), step=4))
        for selector in ('last', first):
            result = sdk(srv).tactile(chunk=selector, pad='right_hand')
            self.assertEqual(result['chunk_id'], first)
            self.assertEqual(result['frame_seq_range'], [2, 3])
            self.assertEqual([w['frame_seq'] for w in result['history']], [2, 3])
            np.testing.assert_array_equal(np.concatenate([w['sample_steps'] for w in result['history']]),
                                          np.arange(11, 31))
            np.testing.assert_allclose(np.concatenate([w['t_rel_s'] for w in result['history']]),
                                       np.arange(11, 31) * .004 - .16, atol=2e-8)
            self.assertEqual(result['wrench_pad'].shape, (10, 2, 6))
            for w in result['history']:
                self.assertEqual(w['wrench_pad'].shape, (10, 2, 6))
                self.assertEqual(w['wrench_pad'].dtype, np.float32)
                self.assertEqual(w['valid']['wrench_pad'].dtype, np.bool_)
                self.assertNotIn('pressure', w)
            self.assertFalse(result['history'][1]['valid']['wrench_pad'].any())
            self.assertTrue(all(result['history'][1]['reason'].values()))
        second = begin(srv, 1)
        action(srv)
        srv.ingest(observation(frames(50), step=5))
        finish(srv)
        self.assertEqual(sdk(srv).tactile(chunk='last')['chunk_id'], second)
        self.assertEqual(sdk(srv).tactile(chunk=first)['chunk_id'], first)
        # Reading an old chunk still works when the latest frame has no tactile input.
        srv.ingest(observation(step=6))
        self.assertEqual(len(sdk(srv).tactile(chunk=first)['history']), 2)

    def test_stop_in_flight_and_empty_chunk(self):
        srv = executing_server()
        cid = begin(srv)
        action(srv)
        with srv.cond:
            entry = srv.executor.stop_chunk(rebase=False)
        self.assertEqual(entry['frame_seq_range'], [None, None])
        self.assertEqual(dispatch(srv, 'api/agent/tactile?chunk=last').status, 409)
        srv.ingest(observation(frames(20), step=2))
        self.assertEqual(entry['frame_seq_range'], [2, 2])
        np.testing.assert_allclose(entry['sim_time_range_s'], [.08, .08])
        self.assertEqual(sdk(srv).tactile(chunk=cid)['history'][0]['frame_seq'], 2)
        srv.ingest(observation(frames(30), step=3))
        self.assertEqual(entry['frame_seq_range'], [2, 2])
        begin(srv)
        finish(srv)
        result = sdk(srv).tactile(chunk='last')
        self.assertEqual(result['frame_seq_range'], [None, None])
        self.assertEqual(result['history'], [])

    def test_http_and_sdk_query_errors(self):
        srv = executing_server()
        self.assertEqual(dispatch(srv, 'api/agent/tactile?chunk=last').status, 404)
        cid = begin(srv)
        self.assertEqual(dispatch(srv, f'api/agent/tactile?chunk={cid}').status, 409)
        self.assertEqual(dispatch(srv, 'api/agent/tactile?chunk=999').status, 404)
        for query in ('chunk=last&history_s=0', 'chunk=last&history_s=',
                      'chunk=&history_s=0', 'chunk=', 'chunk=bad', 'chunk=1.5'):
            self.assertEqual(dispatch(srv, 'api/agent/tactile?' + query).status, 400, query)
        for selector in (True, 1.5, '1', [], {}):
            with self.assertRaises(ValueError):
                sdk(srv).tactile(chunk=selector)
        with self.assertRaises(ValueError):
            sdk(srv).tactile(history_s=1., chunk='last')
        finish(srv)
        self.assertEqual(sdk(srv).tactile(chunk=np.int64(cid))['chunk_id'], cid)

    def test_retention_partial_and_full_expiry(self):
        srv = executing_server()
        begin(srv)
        for i in (2, 3):
            action(srv)
            srv.ingest(observation(frames(i * 10), step=i))
        finish(srv)
        state = srv.obs.tactile
        sensor = state.latest
        state.ingest(sensor, frame_seq=4, step=4, sim_time=.08 + HISTORY_SECONDS)
        self.assertEqual(dispatch(srv, 'api/agent/tactile?chunk=last').status, 200)
        state.ingest(sensor, frame_seq=5, step=5, sim_time=.10 + HISTORY_SECONDS)
        self.assertEqual([w[0] for w in state.history], [3, 4, 5])
        reply = dispatch(srv, 'api/agent/tactile?chunk=last')
        self.assertEqual(reply.status, 410)
        self.assertIn('evicted', str(reply.body))
        state.ingest(sensor, frame_seq=6, step=6, sim_time=.13 + HISTORY_SECONDS)
        self.assertEqual(dispatch(srv, 'api/agent/tactile?chunk=last').status, 410)
        state.reset()
        self.assertEqual(state.evicted_through, 0)

    def test_buffer_covers_serial_chunk_plus_ten_seconds_at_faster_rate(self):
        self.assertGreaterEqual(HISTORY_SECONDS, 2 * 60 + .32 + 10)
        srv = executing_server()
        state, sensor = srv.obs.tactile, srv.obs.tactile.latest
        # Twice the usual control rate: retention must not rely on 25 Hz windows.
        for seq in range(2, 6602):
            state.ingest(sensor, frame_seq=seq, step=seq, sim_time=seq * .02)
        self.assertGreater(len(state.history), 6500)
        self.assertLessEqual(state.sim_time - state.history[0][1], HISTORY_SECONDS)

    def test_accounting_without_tactile(self):
        srv = executing_server(False)
        begin(srv, 1)
        action(srv)
        srv.ingest(observation(step=2))
        entry = finish(srv)
        self.assertEqual(entry['frame_seq_range'], [2, 2])
        self.assertEqual((entry['kind'], entry['status'], entry['n_steps']), ('plan', 'done', 1))
        self.assertEqual(dispatch(srv, 'api/agent/tactile?chunk=last').status, 404)
