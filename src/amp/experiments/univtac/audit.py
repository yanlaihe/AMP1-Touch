"""Offline scoring from recorded predicates; never recompute truth from model observations."""
import json
from pathlib import Path
from amp.experiments.insert_tubes.audit import files, trace_metrics, archive as common_archive


def success_at(rows, limit):
    """Success at any nonnegative AMP control-step truncation L (step zero is post-reset)."""
    if type(limit) is not int or limit < 0: raise ValueError('L must be a nonnegative integer')
    return any(row['control_step'] <= limit and row['official_success'] for row in rows)


def score(directory):
    directory = Path(directory)
    # Formal archives only; sim-check and retries must never contribute official success.
    roots = [p for p in files(directory / 'amp-output') if p.name == 'result.json'
             and p.parent.name == 'episode' and 'retries' not in p.parts]
    if not roots and (directory / 'episode/result.json').is_file(): roots = [directory / 'episode/result.json']
    if len(roots) != 1: raise ValueError(f'expected one formal UniVTAC result, found {len(roots)}')
    result = json.loads(roots[0].read_text())
    rows = [json.loads(line) for line in (roots[0].parent / 'control-steps.jsonl').read_text().splitlines()]
    first = next((r for r in rows if r['official_success']), None)
    if bool(first) != result['official_success']: raise ValueError('result and predicate record disagree')
    reads = 0
    for path in files(directory / 'amp-output'):
        if path.suffix == '.jsonl' and 'trace' in path.parts:
            for line in path.read_text(errors='replace').splitlines():
                try: event = json.loads(line)
                except ValueError: continue
                data = event.get('data', {})
                if event.get('kind') == 'server.request' and 'api/agent/tactile' in str(data.get('route', '')):
                    reads += 1
    return {**trace_metrics(directory / 'amp-output'), **result, 'official_score': float(result['official_success']),
            'first_success_step': first['control_step'] if first else None,
            'first_success_time_s': first['time_s'] if first else None,
            'tactile_reads': reads, 'passed': result['end_reason'] != 'infrastructure_error'}


def archive(source, destination, *, excluded=()):
    manifest = common_archive(source, destination, excluded=excluded)
    records = [p for p in files(Path(destination) / 'amp-output') if p.name == 'control-steps.jsonl']
    manifest['missing'] = [] if records else ['formal control-steps.jsonl']
    manifest['benchmark'] = 'univtac'
    (Path(destination) / 'manifest.json').write_text(json.dumps(manifest, indent=2) + '\n')
    return manifest
