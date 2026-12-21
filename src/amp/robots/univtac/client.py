"""Job-serving launcher. Each job runs the original official eval script in UniVTAC Python."""
import argparse
from dataclasses import asdict
import json
import os
from pathlib import Path
import subprocess
import sys
import time
from amp.benchmarks.univtac import catalog_tasks
from amp.link.client import LinkClient
from amp.robots import jobs
from amp.robots.base import pythonpath
from amp.robots.robolab import records as R
from amp.robots.capgym.client import capgym_record
from .config import ControlConfig
from .description import load_description
from .embodiment import embodiment
from .overlay import build_overlay, eval_command, select_seed


def add_arguments(p):
    p.add_argument('--univtac-root', type=Path, default=os.environ.get('AMP_UNIVTAC_ROOT'))
    p.add_argument('--univtac-python', type=Path, default=os.environ.get('AMP_UNIVTAC_PYTHON'))
    p.add_argument('--seeds-file', type=Path)
    p.add_argument('--seed', type=int)
    p.add_argument('--task-config', default='demo')
    p.add_argument('--budget', type=int, default=ControlConfig().budget)
    p.add_argument('--physics-steps', type=int, default=ControlConfig().physics_steps)
    p.add_argument('--wall-s', type=float, default=ControlConfig().wall_s)
    p.add_argument('--action-type', choices=('qpos', 'ee'), default='qpos')
    p.add_argument('--image-every', type=int, default=ControlConfig().image_every,
                   help='archive image arrays every N frames (UniVTAC physics steps, Sharpa control steps; 1 = all)')


def control_from_args(a):
    return ControlConfig(budget=a.budget, physics_steps=a.physics_steps, wall_s=a.wall_s, action_type=a.action_type,
                         image_every=a.image_every)


def run_official(a, policy_args, overlay, *, timeout_s=None):
    out = build_overlay(a.univtac_root, overlay, policy_args, task_config=a.task_config)
    env = {**os.environ, 'PYTHONPATH': pythonpath(out), 'PYTHONDONTWRITEBYTECODE': '1',
           'PYTHONUNBUFFERED': '1'}
    # Runtime caches and outputs live in the run tree; upstream code is only read.
    env.update(XDG_CACHE_HOME=str(out / 'cache'), OMNI_CACHE_PATH=str(out / 'cache/omni'),
               CUDA_CACHE_PATH=str(out / 'cache/cuda'))
    command = eval_command(a.univtac_python, out, policy_args['task_name'], policy_args['seed'])
    proc = subprocess.Popen(command, cwd=out, env=env)
    try:
        rc = proc.wait(timeout=timeout_s or a.wall_s + 900.)
    finally:
        if proc.poll() is None:
            proc.terminate()
            try: proc.wait(timeout=10)
            except subprocess.TimeoutExpired: proc.kill(); proc.wait()
    if rc: raise RuntimeError(f'official UniVTAC runner exited {rc}')
    result = Path(policy_args['archive']) / 'result.json'
    if not result.exists(): raise RuntimeError('official runner produced no AMP result (reset/policy failed)')
    return json.loads(result.read_text())


class Worker:
    loaded = None
    def __init__(self, a, link): self.a, self.link = a, link
    def unload(self): self.loaded = None
    def run_job(self, job, task, k, run):
        self.loaded = task
        seed = select_seed(self.a.seeds_file, task, self.a.seed, k)
        root = Path(R.run_dir(str(self.a.output_dir), run)); root.mkdir(parents=True, exist_ok=True)
        task_dir = root / task; task_dir.mkdir(exist_ok=True)
        # A retry gets a fresh overlay and archive; prior physics is never replayed.
        import tempfile
        attempt = Path(tempfile.mkdtemp(prefix=f'episode-{k}-', dir=task_dir))
        archive = attempt / 'episode'
        policy_args = dict(univtac_root=str(self.a.univtac_root), task_name=task, seed=seed,
            episode=k, job_id=job.get('job_id'), server=self.a.server, client_id=self.link.client_id,
            archive=str(archive), control=asdict(control_from_args(self.a)))
        policy_args['request_id'] = self.link._request_id
        result = run_official(self.a, policy_args, attempt / 'overlay')
        self.link._request_id = result['link_request_id']
        record = capgym_record({'name': task, 'instruction': task.replace('_', ' ')}, k,
            {'success': result['official_success'], 'score': float(result['official_success']),
             'steps': result['steps'], 'reason': result['end_reason'],
             'truncated': result['end_reason'] in ('budget_exhausted', 'wall_timeout')},
            policy_label='amp', dt=self.link.embodiment.control_dt, wall_s=result['wall_s'])
        record.update(univtac={**result, 'seed': seed, 'archive': str(archive)})
        (task_dir / f'log_{k}_env0.json').write_text(json.dumps(record))
        with R.results_lock(str(self.a.output_dir)):
            with (root / R.RESULTS_FILE).open('a') as stream: stream.write(json.dumps(record) + '\n')
            R.keep_latest(str(root / R.RESULTS_FILE), task, k)
        return record


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    add_arguments(p)
    p.add_argument('--server', required=True)
    p.add_argument('--output-dir', required=True, type=Path)
    a = p.parse_args(argv)
    if not all((a.univtac_root, a.univtac_python, a.seeds_file)): p.error('root, Python and expert seeds file are required')
    desc, velocities = load_description(a.univtac_root)
    spec = embodiment(desc, velocities, config=control_from_args(a))
    link = LinkClient(a.server, client='univtac', embodiment=spec, robot=(desc, {}))
    link.hello()
    a.output_dir.mkdir(parents=True, exist_ok=True)
    jobs.serve(link, jobs.Catalog('amp', str(a.output_dir), 1, catalog_tasks()), Worker(a, link))
    return 0
