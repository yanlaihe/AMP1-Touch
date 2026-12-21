"""UniVTAC corpus. Episode indices select explicitly expert-checked seeds at launch."""
from .base import Benchmark, Unit, CorpusError

TASKS = ('beat_block', 'grasp_classify', 'insert_HDMI', 'insert_hole', 'insert_tube',
         'lift_bottle', 'lift_can', 'pull_out_key', 'put_bottle_in_shelf', 'stack_blocks')
BENCHMARK = Benchmark('univtac', ('univtac',), 'univtac-expert', {'univtac': 'univtac_franka_gsmini'})
LOAD_TIMEOUT_S = {'univtac': 900.}
ROW_WAIT_S = {'univtac': 600.}


def corpus_names(): return ['univtac-expert']

def task_set_of(task):
    if task not in TASKS: raise CorpusError(f'unknown UniVTAC task: {task}')
    return 'univtac'

def corpus_tasks(corpus):
    if corpus not in corpus_names(): raise CorpusError(f'unknown UniVTAC corpus: {corpus}')
    return list(TASKS)

def expand(corpus, episodes=None, tasks=None):
    available = corpus_tasks(corpus)
    selected = available if tasks is None else tasks
    n = 1 if episodes is None else episodes
    if n < 1 or set(selected) - set(available): raise CorpusError('invalid UniVTAC tasks or episodes')
    return [Unit(t, k, 'univtac', 21600.) for t in selected for k in range(n)]

def corpus_meta(corpus, episodes=None, tasks=None):
    units = expand(corpus, episodes, tasks)
    return {'name': corpus, 'task_set': 'univtac', 'tasks': len({u.task for u in units}),
            'episodes_per_task': episodes or 1, 'all_tasks': tasks is None, 'units': len(units),
            'seed_source': 'explicit expert-checked seeds.json'}

def catalog_tasks():
    return [{'name': task, 'instruction': task.replace('_', ' '), 'attributes': [],
             'episode_length_s': None} for task in TASKS]
