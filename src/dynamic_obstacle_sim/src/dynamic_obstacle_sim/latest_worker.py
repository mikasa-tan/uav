"""One active task and one replaceable pending task; explicit shutdown and drops."""
import threading


class LatestWorker:
    def __init__(self, callback, on_error, name):
        self.callback, self.on_error = callback, on_error
        self.condition = threading.Condition()
        self.pending = None
        self.stopped = False
        self.dropped = 0
        self.thread = threading.Thread(target=self.run, name=name, daemon=True)
        self.thread.start()

    def submit(self, item):
        with self.condition:
            if self.stopped:return
            if self.pending is not None:self.dropped += 1
            self.pending = item
            self.condition.notify()

    def run(self):
        while True:
            with self.condition:
                self.condition.wait_for(lambda:self.stopped or self.pending is not None)
                if self.stopped:return
                item,self.pending=self.pending,None
            try:self.callback(item)
            except Exception as error:self.on_error(error)

    def shutdown(self):
        with self.condition:
            self.stopped=True
            self.pending=None
            self.condition.notify_all()
        self.thread.join(timeout=2.)
