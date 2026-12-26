"""Bounded evidence queue. The writer never manufactures watchdog state."""
import json
from queue import Full, Queue
from threading import Thread
from time import monotonic_ns, sleep


class Evidence:
    def __init__(self, folder, serialize, stress=False):
        self.folder=folder
        self.serialize=serialize
        self.stress=stress
        self.queue=Queue(maxsize=2048)
        self.error=None
        self.peak=0
        self.max_sink_ns=0
        self.pulses=0
        self.worker=Thread(target=self._run,daemon=True,name='evidence-writer')
        self.worker.start()

    def submit(self, file, row, message=None):
        if self.error:
            raise RuntimeError('Evidence worker failed') from self.error
        try:
            self.queue.put_nowait((file,row,message))
        except Full as exc:
            raise RuntimeError('Evidence queue exhausted') from exc
        self.peak=max(self.peak,self.queue.qsize())

    def _run(self):
        from contextlib import ExitStack
        try:
            with ExitStack() as files:
                binary=files.enter_context((self.folder/'ros-messages.cdr').open('wb',buffering=1048576))
                streams={name:files.enter_context((self.folder/name).open('w',buffering=131072))
                         for name in ('ros-index.jsonl','adapter-events.jsonl','native-snapshots.jsonl',
                                      'frame-validation.jsonl')}
                while True:
                    item=self.queue.get()
                    if item is None:
                        break
                    file,row,message=item
                    began=monotonic_ns()
                    tick=row.get('receipt_ros_sim_s',row.get('sim_s',0))
                    if self.stress and self.pulses<3 and tick>=4.+self.pulses*2:
                        self.pulses+=1
                        sleep(.31)
                    if message is not None:
                        payload=self.serialize(message)
                        row.update(offset=binary.tell(),length=len(payload))
                        binary.write(payload)
                    streams[file].write(json.dumps(row)+'\n')
                    self.max_sink_ns=max(self.max_sink_ns,monotonic_ns()-began)
        except BaseException as exc:
            self.error=exc

    def close(self):
        self.queue.put(None,timeout=3)
        self.worker.join(timeout=6)
        if self.worker.is_alive() or self.error:
            raise RuntimeError('Evidence worker did not drain') from self.error
        (self.folder/'evidence-worker.json').write_text(json.dumps(dict(
            capacity=2048,peak=self.peak,stress_pulses=self.pulses,max_sink_wall_ns=self.max_sink_ns))+'\n')
