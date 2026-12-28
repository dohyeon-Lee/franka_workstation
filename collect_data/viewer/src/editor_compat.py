"""Process-local Arrow/Pandas compatibility and resumable video conversion."""
from contextlib import contextmanager
import hashlib
import json
from pathlib import Path
import shutil
from unittest.mock import patch


@contextmanager
def compatible_editor(editor,cache=None):
    import numpy as np
    import pyarrow.parquet as pq
    original_pd=editor.pd;original_video=editor._keep_episodes_from_video_with_av
    class Pandas:
        def __getattr__(self,key):return getattr(original_pd,key)
        def read_parquet(self,path,**kwargs):
            # HF Array2D Pandas extension dtypes are incompatible with this
            # Pandas boolean indexing. Plain objects preserve all matrix data.
            table=pq.read_table(path,columns=kwargs.get('columns'),use_threads=False)
            rows=table.to_pylist()
            for row in rows:
                for key,value in row.items():
                    if key.startswith('stats/'):row[key]=np.asarray(value)
            return original_pd.DataFrame.from_records(rows,columns=table.column_names)
    def video(input_path,output_path,ranges,fps,*args,**kwargs):
        if cache is None:return original_video(input_path,output_path,ranges,fps,*args,**kwargs)
        source=Path(input_path);stat=source.stat()
        key=hashlib.sha256(json.dumps([str(source.resolve()),stat.st_size,stat.st_mtime_ns,ranges,fps,args,kwargs],sort_keys=True).encode()).hexdigest()
        cached=Path(cache)/(key+'.mp4');cached.parent.mkdir(parents=True,exist_ok=True)
        if cached.is_file():
            shutil.copy2(cached,output_path);return
        original_video(input_path,output_path,ranges,fps,*args,**kwargs)
        temporary=cached.with_suffix('.tmp');shutil.copy2(output_path,temporary);temporary.replace(cached)
    with patch.object(editor,'pd',Pandas()),patch.object(editor,'_keep_episodes_from_video_with_av',video):
        yield
