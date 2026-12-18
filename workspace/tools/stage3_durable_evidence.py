"""Task-local append journals and atomic checkpoints; no robot interfaces."""
import json,os,threading,time
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
def atomic_json(path,data):
    path=Path(path).resolve()
    if not path.is_relative_to(ROOT):raise ValueError('Evidence outside dev')
    tmp=path.with_name('.'+path.name+'.'+str(os.getpid())+'.tmp')
    with tmp.open('w') as stream:
        json.dump(data,stream,ensure_ascii=False);stream.write('\n');stream.flush();os.fsync(stream.fileno())
    os.replace(tmp,path)
class Journal:
    def __init__(self,folder):
        self.folder=Path(folder).resolve();assert self.folder.is_relative_to(ROOT)
        self.folder.mkdir(exist_ok=True);self.files={};self.lock=threading.RLock();self.closed=False
    def append(self,name,value,critical=False):
        with self.lock:
            if self.closed:return
            if name not in self.files:self.files[name]=(self.folder/(name+'.jsonl')).open('a',buffering=1)
            stream=self.files[name];stream.write(json.dumps(value,separators=(',',':'))+'\n')
            if critical:stream.flush();os.fsync(stream.fileno())
    def sync(self):
        with self.lock:
            for stream in self.files.values():stream.flush();os.fsync(stream.fileno())
class RecordedList(list):
    def __init__(self,journal,name,max_retained=None):
        super().__init__()
        if max_retained is not None and max_retained < 1:
            raise ValueError('Retention must preserve at least the latest record')
        self.journal=journal
        self.name=name
        self.phase=None
        self.max_retained=max_retained
        self.records_appended=0

    def append(self,value):
        phase=value.get('msg',{}).get('current_step') if isinstance(value,dict) else None
        critical=self.name in ['target_requests','accepted_targets'] or (self.name=='feedback' and phase!=self.phase)
        self.journal.append(self.name,value,critical)
        self.phase=phase
        self.records_appended+=1
        super().append(value)
        if self.max_retained is not None and len(self)>self.max_retained:
            del self[:-self.max_retained]
