"""Validate finalized episodes and rebuild stale aggregate statistics only."""

import json
import os
from pathlib import Path
import shutil
from datetime import datetime


def repair_if_needed(root, report_dir, apply=False):
    import numpy as np
    import pyarrow.parquet as pq
    from stats_compat import install
    root, report_dir = Path(root), Path(report_dir)
    info_path, stats_path = root/'meta/info.json', root/'meta/stats.json'
    if not info_path.is_file():
        return {'needed': False}
    info = json.loads(info_path.read_text())
    stats = json.loads(stats_path.read_text()) if stats_path.is_file() else {}
    count = stats.get('action', {}).get('count', [0])[0]
    if count == info['total_frames']:
        return dict(needed=False, frames=int(count))
    # A live recorder may have unflushed Parquet metadata. Never repair it.
    for process in Path('/proc').iterdir():
        if not process.name.isdigit() or int(process.name) == os.getpid():
            continue
        try:
            args = (process/'cmdline').read_bytes().decode(errors='replace').split('\0')
            for argument in args[1:]:
                if argument.endswith('/lerobot_dataset_collector_node.py'):
                    import yaml
                    cfg_path = Path(argument).parents[1]/'config/lerobot_dataset_collector.yaml'
                    cfg = yaml.safe_load(cfg_path.read_text())['lerobot_dataset_collector']['ros__parameters']
                    if (Path(cfg['dataset_root'])/cfg['dataset_name']/'lerobot').resolve() == root.resolve():
                        raise RuntimeError('Collector still running. Exit the existing collection window normally and retry. Data unchanged.')
        except (OSError, KeyError, ValueError):
            continue
    rows = []
    for path in sorted((root/'meta/episodes').rglob('*.parquet')):
        rows.extend(pq.read_table(path).to_pylist())
    rows.sort(key=lambda row: row['episode_index'])
    if [r['episode_index'] for r in rows] != list(range(info['total_episodes'])):
        raise RuntimeError('Episode metadata is incomplete; no repair applied. Finish the old collector first.')
    data_counts = {}
    for path in sorted((root/'data').rglob('*.parquet')):
        for index in pq.read_table(path, columns=['episode_index']).column(0).to_pylist():
            data_counts[index] = data_counts.get(index, 0)+1
    if any(data_counts.get(r['episode_index']) != r['length'] for r in rows) or sum(data_counts.values()) != info['total_frames']:
        raise RuntimeError('Episode frame counts do not match metadata; no repair applied')
    episode_stats = []
    for row in rows:
        one = {}
        for name, value in row.items():
            if name.startswith('stats/'):
                _, feature, statistic = name.split('/', 2)
                one.setdefault(feature, {})[statistic] = np.asarray(value)
        if int(one['action']['count'][0]) != row['length']:
            raise RuntimeError('Episode statistics counts do not match data; no repair applied')
        episode_stats.append(one)
    install()
    from lerobot.datasets.compute_stats import aggregate_stats
    merged = aggregate_stats(episode_stats)
    result = dict(needed=True, applied=False, old_stats_frames=int(count),
                  frames=info['total_frames'], episodes=info['total_episodes'])
    if apply:
        report_dir.mkdir(parents=True, exist_ok=True)
        if stats_path.exists():
            shutil.copy2(stats_path, report_dir/'stats.before.json')
        temporary = stats_path.with_suffix('.repair.tmp')
        temporary.write_text(json.dumps({k: {s: v.tolist() for s, v in values.items()} for k, values in merged.items()}, indent=2)+'\n')
        os.replace(temporary, stats_path)
        result['applied'] = True
        (report_dir/'stats_repair.json').write_text(json.dumps(result, indent=2)+'\n')
    return result
