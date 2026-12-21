"""Frame alignment, server switch, route semantics and the SDK's flat numpy view."""
import json
import threading
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch
import urllib.error

import numpy as np

from amp.contracts.server import ServerConfig
from amp.harnesses._sdk_amp1_basic.robolab_harness import client
from amp.robot_server.app import RobotHandler
from amp.robot_server.config import from_config
from amp.robot_server.core import Server
from amp.robot_server.observations import Observations
from amp.robot_server.tactile import TactileState
from .helpers import frames, observation


def server(enabled=True):
    srv = Server.__new__(Server)
    srv.settings = from_config(ServerConfig(port=0, state_dir='/tmp', extra={'tactile': enabled}))
    srv.cond = threading.Condition()
    srv.obs = Observations.__new__(Observations)
    srv.obs.tactile = TactileState()
    srv.obs.obs, srv.obs.frame_seq, srv.obs.cam_seq = None, 0, {}
    srv.obs.embodiment = NS(pose_groups=Mock())
    srv.obs.calibrate = Mock()
    srv.obs.table_pending = False
    srv.obs.observed_tcp = Mock(return_value=np.eye(4))
    srv.episode = NS(mode='awaiting_plan', episode=1, update_from=Mock())
    srv.executor, srv.world = Mock(), Mock()
    return srv


def dispatch(srv, path='api/agent/tactile', method='GET'):
    handler = RobotHandler.__new__(RobotHandler)
    handler.server, handler.path, handler.headers = NS(srv=srv), '/' + path, {}
    handler._send, handler._trace, handler._read_body = Mock(), Mock(), Mock(return_value=b'')
    handler._dispatch(method)
    return handler._send.call_args.args[0]


def sdk(srv):
    ep = client.Episode.__new__(client.Episode)
    def get(path, binary=False):
        reply = dispatch(srv, path)
        if reply.status != 200:
            raise AssertionError(reply)
        return (reply.body, reply.headers) if binary else reply.body
    ep._get = get
    return ep


class APITests(unittest.TestCase):
    def test_switch_drops_ingress_and_route_404(self):
        srv = server(False)
        srv.ingest(observation(frames()))
        self.assertFalse(srv.obs.obs.tactile)
        self.assertNotIn('tactile', srv.obs.obs.header)
        self.assertFalse(srv.obs.tactile.history)
        self.assertIsNotNone(srv.obs.obs.cameras['cam'].depth)
        self.assertEqual(dispatch(srv).status, 404)

    def test_live_errors_and_query_semantics(self):
        srv = server()
        self.assertEqual(dispatch(srv).status, 409)
        srv.ingest(observation())
        self.assertEqual(dispatch(srv).status, 404)
        srv.ingest(observation(frames()))
        for val in ('-1', 'nan', 'inf', 'bad'):
            self.assertEqual(dispatch(srv, 'api/agent/tactile?history_s=' + val).status, 400)
        self.assertEqual(dispatch(srv, 'api/agent/tactile?pad=unknown').status, 404)
        self.assertEqual(dispatch(srv, method='POST').status, 405)
        srv.episode.mode = 'episode_over'
        self.assertEqual(dispatch(srv).status, 409)

    def test_arrays_history_and_filter(self):
        srv = server()
        srv.ingest(observation(frames()))
        srv.ingest(observation(frames(20), step=2))
        result = sdk(srv).tactile(.045)
        self.assertEqual(result['frame_seq'], srv.obs.cam_seq['cam'])
        for key, shape in {'wrench_pad': (10, 4, 6), 'wrist_wrench_tcp': (10, 6),
                           'pressure': (4, 18, 12), 'pad_to_tcp': (4, 4, 4)}.items():
            self.assertEqual(result[key].shape, shape)
            self.assertEqual(result[key].dtype, np.float32)
            self.assertEqual(result['valid'][key].dtype, np.bool_)
        self.assertEqual(sum(len(w['t_rel_s']) for w in result['history']), 12)
        np.testing.assert_allclose(result['history'][0]['t_rel_s'], [-.044, -.04], atol=1e-8)
        self.assertNotIn('pressure', result['history'][0])
        self.assertEqual(sdk(srv).tactile(pad='right_hand')['pads'], ['right_hand.link7', 'right_hand.link8'])
        self.assertEqual(sdk(srv).tactile(pad='left_hand.link7')['wrench_pad'].shape, (10, 1, 6))
        self.assertEqual(srv.obs.tactile.arrays(100)['history_s'], 10.)
        srv.obs.tactile.reset()
        self.assertFalse(srv.obs.tactile.history)

    def test_no_stale_latest_or_duplicate_history(self):
        srv = server()
        srv.ingest(observation(frames()))
        srv.ingest(observation(frames()))
        self.assertEqual(len(srv.obs.tactile.history), 1)
        srv.ingest(observation())
        self.assertFalse(srv.obs.tactile.present)
        self.assertEqual(srv.obs.tactile.metadata(), {})

    def test_observe_metadata_and_baseline_omission(self):
        from amp.geometry.embodiment import Embodiment
        from dataclasses import replace
        from amp.contracts.embodiment import TactileSpec

        for enabled in (False, True):
            srv = server(enabled)
            srv.ingest(observation(frames()))
            emb = Embodiment.droid()
            ee = emb.spec.end_effectors[0].name
            emb.spec = replace(emb.spec, tactile=(TactileSpec('pad', ee, 'finger'),))
            srv.embodiment = srv.obs.embodiment = emb
            srv.obs.camera_json = lambda: {}
            srv.obs.table_z = 0.
            srv.world.scene = srv.world.held = None
            srv.executor = NS(chunk=None, history=[dict(chunk_id=1, kind='plan', status='done',
                n_steps=2, reason=None, frame_seq_range=[2, 3], sim_time_range_s=[.08, .12])],
                multi=False, gripper_cmd=0)
            srv.episode = NS(episode=1, agent_instruction=lambda: 'official', mode='awaiting_plan',
                publishing=None, step=1, max_steps=100, steps_left=lambda: 99, control_dt=.04)
            srv.planning = NS(executing=lambda: False)
            srv.perception = NS(observation_fields=lambda: (0, [], []))
            obs = sdk(srv).observe()
            expected_chunk = dict(chunk_id=1, kind='plan', status='done', n_steps=2, message=None)
            if enabled:
                expected_chunk.update(frame_seq_range=[2, 3], sim_time_range_s=[.08, .12])
                self.assertEqual(obs['embodiment']['tactile'][0]['name'], 'pad')
                self.assertEqual(set(obs['tactile']['left_hand.link7']), {'seq', 'available', 'reason', 'T_tcp_pad'})
            else:
                self.assertNotIn('tactile', obs)
                self.assertNotIn('tactile', obs['embodiment'])
            self.assertEqual(obs['last_chunk'], expected_chunk)

    def test_sdk_uses_get_retry_policy(self):
        srv = server()
        srv.ingest(observation(frames()))
        reply = dispatch(srv)
        response = Mock()
        response.__enter__ = Mock(return_value=response)
        response.__exit__ = Mock(return_value=False)
        response.read.return_value, response.headers, response.status = reply.body, {}, 200
        ep = client.Episode(worker_url='http://unused.invalid')
        with patch.object(client._OPENER, 'open', side_effect=[urllib.error.URLError('transient'), response]) as opener, \
                patch.object(client.time, 'sleep'):
            self.assertEqual(ep.tactile()['frame_seq'], 1)
        self.assertEqual(opener.call_count, 2)
