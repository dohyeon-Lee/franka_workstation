"""Observed preparation/upload progress; no elapsed-time percentage guesses."""
from contextlib import contextmanager
from pathlib import Path
import threading
import time
from unittest.mock import patch


class OverallProgress:
    """Each dataset has preparation + upload stages (upload only for --full)."""
    def __init__(self, stages):
        from tqdm.auto import tqdm
        self.stages=stages;self.stage=0;self.done=0;self.total=1;self.detail='';self.title=''
        self.lock=threading.RLock();self.stopped=threading.Event()
        self.last_render=0.
        self.bar=tqdm(total=100,desc='Overall progress',unit='%',position=0,
            bar_format='{desc}: {percentage:5.1f}%|{bar:20}| {postfix} [{elapsed}]')
        self.thread=threading.Thread(target=self._heartbeat)
        self.thread.start()

    def _heartbeat(self):
        while not self.stopped.wait(1):
            with self.lock:self.bar.refresh()

    def _show(self, partial=0):
        fraction=min(.999,(self.done+partial)/max(1,self.total))
        value=100*(self.stage+fraction)/self.stages
        self.bar.n=min(99.9,value)
        self.bar.set_postfix_str(self.title+' · '+self.detail,refresh=False)
        now=time.monotonic()
        if now-self.last_render>=.2:
            self.bar.refresh();self.last_render=now

    def begin(self,title,total=1):
        with self.lock:
            self.title=title;self.done=0;self.total=max(1,total);self.detail='Preparing';self._show()

    def set_total(self,total):
        with self.lock:self.total=max(1,total);self._show()

    def advance(self,amount=1,detail=''):
        with self.lock:
            self.done=min(self.total,self.done+amount)
            if detail:self.detail=detail
            self._show()

    def partial(self,fraction,detail):
        with self.lock:self.detail=detail;self._show(min(.999,max(0,fraction)))

    def note(self,detail):
        with self.lock:self.detail=detail;self._show()

    def finish(self):
        with self.lock:
            self.stage+=1;self.done=0;self.detail='Done'
            self.bar.n=100*self.stage/self.stages
            self.bar.set_postfix_str(self.title+' - Done',refresh=True)

    def __enter__(self):return self

    def __exit__(self,*_):
        self.stopped.set();self.thread.join(timeout=2);self.bar.close()


@contextmanager
def observe_editor(progress):
    """Observe the official editor's jobs and video decoding without changing frames."""
    import av
    from lerobot.datasets import dataset_tools as editor
    original_tqdm=editor.tqdm;original_video=editor._keep_episodes_from_video_with_av

    def jobs(iterable,*args,**kwargs):
        for item in original_tqdm(iterable,*args,**kwargs):
            yield item
            progress.advance(detail=kwargs.get('desc','File processed'))

    def video(input_path,output_path,ranges,fps,*args,**kwargs):
        original_open=av.open
        def observed_open(path,*open_args,**open_kwargs):
            container=original_open(path,*open_args,**open_kwargs)
            if str(path)!=str(input_path) or open_kwargs.get('mode')=='w':return container
            total=int(container.streams.video[0].frames) or max(end for _,end in ranges)
            seen=[0]
            class Packet:
                def __init__(self,packet):self.packet=packet
                def decode(self,*a,**kw):
                    frames=self.packet.decode(*a,**kw);seen[0]+=len(frames)
                    progress.partial(seen[0]/total,'%s - video frame %d/%d'%(Path(input_path).name,seen[0],total))
                    return frames
                def __getattr__(self,key):return getattr(self.packet,key)
            class Input:
                def demux(self,*a,**kw):
                    for packet in container.demux(*a,**kw):yield Packet(packet)
                def __getattr__(self,key):return getattr(container,key)
            return Input()
        with patch.object(av,'open',observed_open):
            return original_video(input_path,output_path,ranges,fps,*args,**kwargs)

    with patch.object(editor,'tqdm',jobs),patch.object(editor,'_keep_episodes_from_video_with_av',video):
        yield


@contextmanager
def observe_upload(api,source,progress):
    """Track streamed bytes and server-confirmed LFS skips; complete on commit ACK."""
    from huggingface_hub import _commit_api as commit
    sizes={str(p.resolve()):p.stat().st_size for p in Path(source).rglob('*')
           if p.is_file() and '.cache' not in p.relative_to(source).parts
           and '__pycache__' not in p.parts and p.suffix!='.tmp'}
    offsets={path:0 for path in sizes};oid_paths={};lock=threading.RLock()
    progress.set_total(sum(sizes.values()))
    progress.note('Comparing file hashes')
    original_prepare=api._prepare_upload_folder_additions
    original_stream=commit.tqdm_stream_file
    original_batch=commit.post_lfs_batch_info
    original_lfs=commit.lfs_upload

    def mark(path,end):
        path=str(Path(path).resolve())
        with lock:
            if path not in sizes:return
            value=min(sizes[path],max(offsets[path],end));delta=value-offsets[path];offsets[path]=value
            processed=sum(offsets.values());total=sum(sizes.values())
            progress.advance(delta,'Processed %.1f/%.1f MiB'%(processed/2**20,total/2**20))

    def prepare(*args,**kwargs):
        operations=original_prepare(*args,**kwargs)
        for operation in operations:
            oid_paths.setdefault(operation.upload_info.sha256.hex(),[]).append(str(Path(operation.path_or_fileobj).resolve()))
        return operations

    @contextmanager
    def stream(path):
        with original_stream(path) as handle:
            original_read=handle.read
            def read(*args,**kwargs):
                data=original_read(*args,**kwargs);mark(path,handle.tell());return data
            handle.read=read
            try:yield handle
            finally:handle.read=original_read

    def batch(*args,**kwargs):
        result=original_batch(*args,**kwargs)
        for action in result[0]:
            if action.get('actions') is None:
                for path in oid_paths.get(action['oid'],[]):mark(path,sizes.get(path,0))
        return result

    def lfs(*args,**kwargs):
        result=original_lfs(*args,**kwargs)
        operation=kwargs.get('operation') or args[0]
        for path in oid_paths.get(operation.upload_info.sha256.hex(),[]):mark(path,sizes.get(path,0))
        return result

    with patch.object(api,'_prepare_upload_folder_additions',prepare),patch.object(commit,'tqdm_stream_file',stream),\
            patch.object(commit,'post_lfs_batch_info',batch),patch.object(commit,'lfs_upload',lfs):
        yield
    # Small regular files and commit confirmation finish only after the API
    # returns successfully. Retries cannot double-count streamed file bytes.
    for path,size in sizes.items():mark(path,size)
