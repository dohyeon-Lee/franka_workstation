"""Remove runtime logs only; never delete demos, calibration, or pending saves."""
from pathlib import Path


def remove_logs(root, keep=None):
    root=Path(root).resolve();keep=Path(keep).resolve() if keep is not None else None
    count=size=0
    if not root.is_dir():return dict(files=0,bytes=0)
    for path in root.rglob('*'):
        if not path.is_file() or path.is_symlink():continue
        if keep is not None and path.is_relative_to(keep):continue
        if not (path.suffix=='.log' or (path.suffix=='.jsonl' and 'diagnostics' in path.relative_to(root).parts)):
            continue
        size+=path.stat().st_size;path.unlink();count+=1
    return dict(files=count,bytes=size)
