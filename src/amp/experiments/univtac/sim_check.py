"""Model-free native holds through the same Policy; real link packing, server storage and SDK decoding."""
import json
from pathlib import Path
import numpy as np
from amp.link import wire
from amp.link.obs import unpack_observation
from amp.robot_server.tactile import TactileState, pack_reading
from amp.harnesses._sdk_amp1_basic.robolab_harness.client import Episode


class HoldLink:
    finish = None
    def __init__(self):
        self.state = TactileState()
        self.reads = 0
        self.server = self.temp = None
    def hello(self):
        import tempfile
        from amp.contracts.server import ServerConfig
        from amp.geometry.embodiment import Embodiment
        from amp.robot_server.core import Server
        self.temp = tempfile.TemporaryDirectory(prefix='amp-univtac-check-')
        self.server = Server(ServerConfig(port=0, state_dir=self.temp.name,
            embodiments=('*',), extra={'tactile': True}), echo_log=False)
        self.server.set_embodiment(Embodiment(self.embodiment, self.robot[0], {}),
                                   (self.embodiment.sha256(), 'sim-check'))
        self.state = self.server.obs.tactile
        return {}
    def begin_episode(self, episode, **kwargs):
        with self.server.cond:
            self.server.begin_episode(episode, kwargs['task'], kwargs['instruction'],
                                       kwargs['max_steps'], kwargs['control_dt'])
        return {}
    def end_episode(self, *args, **kwargs):
        if self.server: self.server.close()
        if self.temp: self.temp.cleanup()
        self.server = self.temp = None
        return {}
    def close(self):
        self.end_episode()
    def step(self, header, blobs, encodings):
        header, blobs = wire.unpack_frame(wire.pack_frame(header, blobs, encodings))
        obs = unpack_observation(header, blobs, 7, tactile_specs=self.embodiment.tactile)
        with self.server.cond:
            self.server.ingest(obs)
        ep = Episode(worker_url='http://offline.invalid')
        from amp.robot_server.api import Request
        from amp.robot_server.api.agent import tactile, observation_json
        from urllib.parse import urlsplit, parse_qs
        def get(path, **kwargs):
            parts = urlsplit(path)
            reply = tactile(self.server, Request('GET', parts.path, {}, parse_qs(parts.query)))
            return reply.body, reply.headers
        ep._get = get
        reading = ep.tactile()
        with self.server.cond:
            served = observation_json(self.server)
        if served['frame_seq'] != reading['frame_seq']:
            raise ValueError('camera/SDK frame mismatch')
        if reading['frame_seq'] != obs.step + 1 or reading['rgb'].shape != (2, 240, 320, 3):
            raise ValueError('SDK tactile frame/shape mismatch')
        if not all(v.all() for k, v in reading['valid'].items() if k != 'pad_to_tcp'):
            raise ValueError('invalid tactile channel')
        self.reads += 1
        return np.r_[obs.q, obs.gripper]


def verify_archive(out):
    out = Path(out)
    result = json.loads((out / 'result.json').read_text())
    rows = [json.loads(line) for line in (out / 'physics-frames.jsonl').read_text().splitlines()]
    if not rows:
        raise ValueError('sim-check needs native physical holds')
    if [r['physics_step'] for r in rows] != list(range(1, result['physics_steps'] + 1)):
        raise ValueError('noncontiguous physical record')
    every = json.loads((out / 'episode.json').read_text())['timing'].get('image_every', 1)
    if [r['physics_step'] for r in rows if r.get('images', True)] != [
            r['physics_step'] for r in rows if r['physics_step'] % every == 0] or not any(r.get('images', True) for r in rows):
        raise ValueError('image frames off the image_every cadence')
    for row in rows:
        with np.load(out / row['arrays'], allow_pickle=False) as data:
            # Low-dimensional tactile every physics step; tactile images and cameras on image steps.
            if not any(k.startswith('tactile/') for k in data):
                raise ValueError('missing physical sensors')
            if row.get('images', True) and not (any(k.startswith('camera/') for k in data)
                                                and any(k.endswith('/rgb') for k in data if k.startswith('tactile/'))):
                raise ValueError('missing physical sensors')
    controls = [json.loads(line) for line in (out / 'control-steps.jsonl').read_text().splitlines()]
    if [r['control_step'] for r in controls] != list(range(result['steps'] + 1)):
        raise ValueError('missing control records')
    from PIL import Image
    for row in controls:
        if type(row.get('official_success')) is not bool or type(row.get('check_early_stop')) is not bool:
            raise ValueError('missing official predicates')
        if not row['cameras']:
            raise ValueError('missing observation cameras')
        for path in row['cameras'].values():
            with Image.open(out / path) as image:
                image.verify()
    return {'passed': True, 'model_calls': 0, 'physics_rows': len(rows), 'control_steps': result['steps'],
            'official_predicate_readable': True, 'blob_round_trip': True, 'sdk_round_trip': True}


def main(argv=None):
    import argparse
    from types import SimpleNamespace
    from amp.robots.univtac.client import run_official
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('request', type=Path)
    a = p.parse_args(argv)
    request = json.loads(a.request.read_text())
    run_official(SimpleNamespace(**request), request, a.request.parent / 'sim-check-overlay', timeout_s=1800.)
    result = json.loads((Path(request['archive']) / 'result.json').read_text())
    if not result.get('sdk_reads'):
        raise ValueError('sim-check completed no SDK sensor reads')
    report = verify_archive(request['archive'])
    (Path(request['archive']) / 'sim-check.json').write_text(json.dumps(report, indent=2) + '\n')
    return 0

if __name__ == '__main__': raise SystemExit(main())
