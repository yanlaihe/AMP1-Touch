"""Create a private runner tree. No output path is a symlink into the upstream checkout."""
import json
import shutil
from pathlib import Path
import yaml


def checked_seeds(path, task=None):
    data = json.loads(Path(path).read_text())
    if task is not None and task in data:
        data = data[task]
    if not isinstance(data, dict):
        raise ValueError('seeds.json must map seed strings to expert-check booleans (optionally by task)')
    seeds = sorted(int(k) for k, v in data.items() if str(k).isdigit() and v is True)
    if not seeds: raise ValueError('seeds.json contains no expert-checked passing seeds')
    return seeds


def select_seed(path, task, seed=None, episode=0):
    seeds = checked_seeds(path, task)
    selected = seeds[episode] if seed is None else seed
    if selected not in seeds:
        raise ValueError(f'seed {selected} has not passed the expert check for {task}')
    return selected


def build_overlay(root, out, policy_args, *, task_config='demo'):
    root, out = Path(root).resolve(), Path(out).resolve()
    if out == root or out.is_relative_to(root) or root.is_relative_to(out):
        raise ValueError('overlay and upstream checkout must be disjoint')
    out.mkdir(parents=True, exist_ok=False)
    for name in ('envs', 'assets', 'instructions', 'third_party'):
        if not (root / name).exists(): raise ValueError(f'UniVTAC missing {name}')
        (out / name).symlink_to(root / name, target_is_directory=True)
    (out / 'scripts').mkdir()
    shutil.copyfile(root / 'scripts/eval_policy.py', out / 'scripts/eval_policy.py')
    (out / 'policy/amp_bridge').mkdir(parents=True)
    (out / 'policy/__init__.py').write_text('')
    (out / 'policy/amp_bridge/__init__.py').write_text('from amp.robots.univtac.policy import Policy\n')
    deploy = {**policy_args, 'policy_name': 'amp_bridge'}
    (out / 'policy/amp_bridge/deploy.yml').write_text(yaml.safe_dump(deploy))
    source = Path(task_config)
    if source.suffix not in ('.yml', '.yaml'): source = root / 'task_config' / (task_config + '.yml')
    cfg = yaml.safe_load(source.read_text())
    cfg['replay_settings']['save_root_dir'] = str(out / 'eval_result')
    # One render per native physical step; no official video assumptions about camera names.
    cfg['env_settings']['frequencies'].update(physical=120, eval=120, render=120, video=0)
    cfg.setdefault('task_overrides', {}).update(decimation=1, video_frequency=0)
    cfg['observation_settings'] = {'camera': ['rgb', 'depth'],
        'tactile': ['rgb', 'rgb_marker', 'depth', 'press_depth', 'marker', 'pose'],
        'embodiment': ['joint', 'ee'], 'actor': True}
    (out / 'task.yml').write_text(yaml.safe_dump(cfg))
    return out


def eval_command(python, overlay, task, seed):
    out = Path(overlay)
    return [str(python), str(out / 'scripts/eval_policy.py'), task, str(out / 'task.yml'),
            str(out / 'policy/amp_bridge/deploy.yml'), '--start_seed', str(seed), '--max_seed', str(seed),
            '--total_num', '1', '--headless']
