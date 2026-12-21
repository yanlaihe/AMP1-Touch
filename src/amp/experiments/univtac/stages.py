"""Benchmark-specific inputs for the existing six-stage launcher and retry supervisor."""
from dataclasses import asdict
import hashlib
import json
import os
from pathlib import Path

from amp.robots.univtac.client import control_from_args
from amp.robots.univtac.overlay import select_seed


def eval_argv(a):
    argv = [str(a.python), '-m', 'amp', 'eval', 'univtac', '--agent-runtime', 'pi',
        '--harness', 'amp1_basic_rgb_only_nocal_touch_image', '--model', 'opus-5.5', '--reasoning', 'high',
        '--task', a.task, '--episodes', '1', '--gpus', str(a.gpu), '--max-retries', '0', '--output', str(a.output),
        '--univtac-root', str(a.univtac_root), '--univtac-python', str(a.univtac_python),
        '--seeds-file', str(a.seeds_file), '--task-config', a.task_config, '--budget', str(a.budget),
        '--physics-steps', str(a.physics_steps), '--wall-s', str(a.wall_s), '--action-type', a.action_type,
        '--image-every', str(a.image_every)]
    if a.seed is not None: argv += ['--seed', str(a.seed)]
    return argv


def environment(a, common):
    # AMP_GPU_MAX_USED_GIB lets deliberate GPU sharing (e.g. with a running dataset job) through, as for RoboDojo.
    keep = ('HOME', 'USER', 'LANG', 'LC_ALL', 'TMPDIR', 'TZ', 'DISPLAY', 'XDG_RUNTIME_DIR', 'AMP_GPU_MAX_USED_GIB')
    env = {k: os.environ[k] for k in keep if k in os.environ}
    env.update(PATH=str(a.node_bin) + os.pathsep + os.defpath, PYTHONPATH=str(common.REPO / 'src'),
        PYTHONDONTWRITEBYTECODE='1', PYTHONUNBUFFERED='1', OMNI_KIT_ACCEPT_EULA='YES',
        AMP_PI_WORKER=str(a.archive / 'pi-runtime/worker.mjs'), CUDA_VISIBLE_DEVICES=str(a.gpu))
    if a.command in ('probe', 'run'):
        if not a.model_env or not a.models_file: raise ValueError('probe/run require explicit model files')
        env.update(common.read_credentials(a.model_env), AMP_MODELS_FILE=str(a.models_file))
    return env


def identity(a, common):
    from amp.robots.univtac.description import URDF
    if not all((a.univtac_root, a.univtac_python, a.seeds_file)):
        raise ValueError('--univtac-root, --univtac-python and --seeds-file are required')
    selected = select_seed(a.seeds_file, a.task, a.seed)
    upstream = ('scripts/eval_policy.py', 'envs/_base_task.py', f'envs/{a.task}.py',
                'envs/robot/robot_cfg.py', 'envs/sensors/tactile.py', 'envs/sensors/camera.py', URDF)
    result = {'benchmark': 'univtac', 'task': a.task, 'seed': selected,
        'timing': control_from_args(a).manifest(), 'sources': common.source_hashes(),
        'upstream_files': {p: common.sha256(a.univtac_root / p) for p in upstream},
        'seeds_sha256': common.sha256(a.seeds_file), 'argv': eval_argv(a)}
    result['runtime'] = {'node_bin': str(a.node_bin), 'pi_runtime': str(a.pi_runtime),
        'pi_lock': common.sha256(a.pi_runtime / 'package-lock.json'),
        'pi_installed_lock': common.sha256(a.pi_runtime / 'node_modules/.package-lock.json')}
    config = Path(a.task_config)
    if config.suffix not in ('.yml', '.yaml'): config = a.univtac_root / 'task_config' / (a.task_config + '.yml')
    result['task_config_sha256'] = common.sha256(config)
    result['fingerprint'] = hashlib.sha256(json.dumps(result, sort_keys=True).encode()).hexdigest()
    return result


def preflight(a, env, current, common):
    from amp.eval.univtac_official import parser, check_backend, build_study
    args = parser().parse_args(eval_argv(a)[5:])
    backend = check_backend(args)
    study = build_study(args)
    node = common.subprocess.check_output([str(a.node_bin / 'node'), '--version'], text=True).strip()
    if int(node.lstrip('v').split('.')[0]) < 24:
        raise ValueError('Pi requires Node 24 or newer')
    common.stage_worker(a)
    result = {**current, 'passed': True, 'dry_run': a.dry_run, 'node': None,
        'pi_worker_initialized': False, 'network_calls': 0, 'simulation_started': False,
        'profile_limits': {'wall_s': a.wall_s}, 'embodiment_sha256': backend.declared.sha256(),
        'units': len(study.units)}
    result['node'] = node
    # Preflight deliberately needs neither credentials nor a model process.
    common.save(a.archive / 'preflight.json', result)
    return result


def sim_check(a, env, current, common):
    common.require(a, 'preflight', current)
    request = a.archive / 'sim-check-attempt.json'
    with request.open('x') as stream:
        json.dump({'univtac_root': str(a.univtac_root), 'univtac_python': str(a.univtac_python),
            'task_config': a.task_config, 'task_name': a.task, 'seed': current['seed'],
            'archive': str(a.archive / 'sim-check'), 'control': {**asdict(control_from_args(a)), 'budget': 5},
            'sim_check': True, 'wall_s': a.wall_s}, stream)
    result = common.supervise([str(a.python), '-m', 'amp.experiments.univtac.sim_check', str(request)],
        env, a.archive / 'sim-check.log', a.output, wall_s=1800.)
    evidence = a.archive / 'sim-check/sim-check.json'
    report = json.loads(evidence.read_text()) if evidence.exists() else {}
    result.update(passed=result['returncode'] == 0 and report.get('passed') is True,
                  fingerprint=current['fingerprint'], evidence=report)
    common.save(a.archive / 'sim-check.json', result)
    return result
