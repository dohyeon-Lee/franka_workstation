"""One-time migration of mixed recordings into success/failure datasets."""
import fcntl
import json
from pathlib import Path
import shutil
import sys
import tempfile
import multiprocessing
from concurrent.futures import ProcessPoolExecutor,as_completed

SRC=Path(__file__).resolve().parent
ROOT=SRC.parents[1]
sys.path.insert(0,str(SRC.parent/'viewer/src'))
from export_dataset import episode_rows,export_selected
from progress import OverallProgress


def migrate(directory):
    directory=Path(directory).resolve();original=directory/'lerobot'
    if not (original/'meta/info.json').is_file():return None
    if any((directory/name).exists() for name in ('success','failure')):
        raise ValueError('Split directory already exists. Source unchanged: '+directory.name)
    rows=episode_rows(original)
    groups={key:[row['episode_index'] for row in rows if
        row.get('stats/success/min')==[value] and row.get('stats/success/max')==[value]]
        for key,value in [('success',1.),('failure',0.)]}
    if sum(map(len,groups.values()))!=len(rows):raise ValueError('Some episodes lack a clear success or failure label.')
    print('SPLIT '+directory.name+' '+json.dumps({key:len(value) for key,value in groups.items()}),flush=True)
    with tempfile.TemporaryDirectory(prefix='split_recordings_',dir=ROOT/'.cache/tmp') as folder:
        temporary=Path(folder)
        with OverallProgress(sum(bool(v) for v in groups.values())) as progress,\
                ProcessPoolExecutor(max_workers=2,mp_context=multiprocessing.get_context('spawn')) as pool:
            jobs={}
            for outcome,selected in groups.items():
                if not selected:continue
                future=pool.submit(export_selected,directory,temporary/outcome,selected,
                                   success_only=outcome=='success',video_cache=ROOT/'.cache/split_recordings_videos')
                jobs[future]=outcome
            progress.begin(directory.name+' / Processing success and failure videos in parallel')
            for future in as_completed(jobs):
                future.result()
                progress.begin(directory.name+' / '+jobs[future]+' verified')
                progress.finish()
        # Both outputs have been validated before touching the mixed source.
        # Keep a temporary rollback copy until both directory moves succeed.
        backup=temporary/'original';original.rename(backup)
        moved=[]
        try:
            for outcome,selected in groups.items():
                if selected:
                    (temporary/outcome).rename(directory/outcome);moved.append(outcome)
        except BaseException:
            for outcome in moved:(directory/outcome).rename(temporary/outcome)
            backup.rename(original)
            raise
        report=dict(layout='outcome-separated-v1',original_episodes=len(rows),
                    original_frames=sum(row['length'] for row in rows),
                    outcomes={key:dict(episodes=len(value),frames=sum(rows[i]['length'] for i in value))
                              for key,value in groups.items()})
        (directory/'storage.json').write_text(json.dumps(report,indent=2)+'\n')
        shutil.rmtree(backup)
    print('SPLIT_COMPLETE '+directory.name+' '+json.dumps(report),flush=True)
    return report


if __name__=='__main__':
    with (ROOT/'.cache/collect_data.lock').open('a') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        for name in sys.argv[1:]:
            path=ROOT/'datasets'/name
            if path.parent!=ROOT/'datasets' or path.is_symlink():raise ValueError('Invalid dataset folder')
            migrate(path)
        shutil.rmtree(ROOT/'.cache/split_recordings_videos',ignore_errors=True)
