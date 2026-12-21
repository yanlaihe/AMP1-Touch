"""amp eval univtac: native eval Policy with the shared AMP gateway, agent and recovery."""
import argparse
from dataclasses import dataclass, replace
from pathlib import Path
from amp.benchmarks import univtac
from amp.contracts.eval import Arm, EvalProtocol
from amp.eval.study import Study
from amp.eval.capgym_official import Launcher
from amp.eval.robodojo_official import RoboDojoSlot
from amp.eval.robolab_official import make_profile, stop_on_signals
from amp.eval.vision import add_runtime_argument, runtime_profile_kwargs
from amp.eval import gpus
from amp.robots.univtac.backend import UniVTACBackend
from amp.robots.univtac.client import add_arguments, control_from_args
from amp.robots.univtac.overlay import checked_seeds


@dataclass
class UniVTACLauncher(Launcher):
    slot_factory: object = RoboDojoSlot
    prog = 'amp eval univtac'

    def write_plan(self):
        from amp.eval.store import write_json
        import hashlib
        write_json(self.node / 'plan.json', {'benchmark': 'univtac', 'job_id': self.study.job_id,
            'corpus': self.study.corpus, 'units': len(self.study.units),
            'control': self.backend.control.manifest(),
            'seeds_sha256': hashlib.sha256(Path(self.backend.seeds_file).read_bytes()).hexdigest(),
            'gpus': [g.uuid for g in self.gpu_list]})

    def gateway_argv(self, config):
        return (self.python, '-m', 'amp.gateway', '--config', str(config), '--poll-s', '1.0',
            '--concurrent-task-sets', 'univtac', '--slot-task-sets', str(self.slot_task_sets_path),
            '--load-timeouts', 'univtac=960')


def parser():
    p = argparse.ArgumentParser(description=__doc__)
    add_arguments(p)
    p.add_argument('--harness', default='amp1_basic_rgb_only_nocal_touch_image')
    p.add_argument('--model', required=True)
    p.add_argument('--reasoning', default='high')
    p.add_argument('--prompt', default='amp1')
    add_runtime_argument(p)
    p.add_argument('--task', action='append', choices=univtac.TASKS, default=[])
    p.add_argument('--corpus', default='univtac-expert', choices=univtac.corpus_names())
    p.add_argument('--episodes', type=int, default=1)
    p.add_argument('--gpus', default='auto')
    p.add_argument('--output', required=True, type=Path)
    p.add_argument('--max-retries', type=int, default=0)
    p.add_argument('--sandbox', default='auto', choices=('auto', 'bwrap'))
    return p


def make_backend(a):
    if not all((a.univtac_root, a.univtac_python, a.seeds_file)):
        raise ValueError('--univtac-root, --univtac-python and --seeds-file are required')
    return UniVTACBackend(str(a.univtac_root), str(a.univtac_python), str(a.seeds_file),
        a.seed, a.task_config, control_from_args(a))


def build_study(a):
    agent = replace(make_profile(a.model, a.reasoning, a.prompt, **runtime_profile_kwargs(a)), wall_s=a.wall_s)
    return Study(arms=(Arm(a.harness, agent),), corpus=a.corpus, tasks=tuple(a.task) or None,
        episodes=a.episodes, protocol=EvalProtocol(sandbox=a.sandbox, episode_timeout_s=a.wall_s,
        idle_timeout_s=a.wall_s, load_timeout_s=900.), job_id=a.output.name,
        code_ref='local', benchmark='univtac')


def check_backend(a):
    for key in ('univtac_root', 'univtac_python', 'seeds_file'):
        if getattr(a, key) is not None:
            setattr(a, key, Path(getattr(a, key)).expanduser().absolute())
    backend = make_backend(a)
    if not Path(backend.python).is_file(): raise ValueError('UniVTAC Python missing')
    if not (Path(backend.univtac_root) / 'scripts/eval_policy.py').is_file(): raise ValueError('UniVTAC runner missing')
    backend.declared  # Parse real TacEx description without loading Isaac.
    for task in a.task or univtac.TASKS:
        seeds = checked_seeds(a.seeds_file, task)
        if a.seed is not None and (a.seed not in seeds or a.episodes != 1):
            raise ValueError('--seed must be expert-checked and used with one episode')
        if a.seed is None and len(seeds) < a.episodes: raise ValueError('not enough expert-checked seeds')
    return backend


def main(argv=None):
    p = parser(); a = p.parse_args(argv)
    try:
        backend, study = check_backend(a), build_study(a)
        chosen, _ = gpus.select(a.gpus, gpus.query())
    except ValueError as e: p.error(str(e))
    stop_on_signals()
    launcher = UniVTACLauncher(study=study, backend=backend, output=a.output, gpu_list=chosen,
        slots_per_gpu=1, retries=a.max_retries)
    try: return launcher.run()
    except KeyboardInterrupt: return 130

if __name__ == '__main__': raise SystemExit(main())
