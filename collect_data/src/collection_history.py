"""Read saved outcome counts and durations from metadata, without videos."""
import json
from pathlib import Path


def dataset_totals(root):
    root=Path(root)
    info=root/'meta/info.json'
    totals=dict(total=0,success=0,failure=0,unknown=0,success_duration_s=0.)
    if not info.is_file():
        # Existing callers pass <task>/lerobot. New recordings are separate
        # complete datasets under <task>/{success,failure}/lerobot.
        base=root.parent if root.name=='lerobot' else root
        for outcome in ('success','failure'):
            child=base/outcome/'lerobot'
            if (child/'meta/info.json').is_file():
                one=dataset_totals(child)
                for key in totals:totals[key]+=one[key]
        return totals
    metadata=json.loads(info.read_text())
    totals['total']=int(metadata['total_episodes'])
    fps=float(metadata['fps'])
    import pyarrow.parquet as pq
    outcomes={}
    for path in sorted((root/'meta/episodes').rglob('*.parquet')):
        columns=pq.read_schema(path).names
        keys=[key for key in ['episode_index','length','stats/success/min','stats/success/max'] if key in columns]
        for row in pq.read_table(path,columns=keys,use_threads=False).to_pylist():
            index=int(row['episode_index'])
            if not 0<=index<totals['total']:continue
            low=row.get('stats/success/min');high=row.get('stats/success/max')
            outcome='success' if low==[1.] and high==[1.] else (
                'failure' if low==[0.] and high==[0.] else 'unknown')
            outcomes[index]=(outcome,int(row.get('length',0)))
    for outcome,length in outcomes.values():
        totals[outcome]+=1
        if outcome=='success':totals['success_duration_s']+=length/fps
    totals['unknown']+=totals['total']-len(outcomes)
    return totals
