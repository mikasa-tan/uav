"""One planner worker; skip missed wall releases instead of accumulating work."""
import threading
import time
from types import SimpleNamespace


class WallTimer:
    def __init__(self, period, callback):
        self.stop=threading.Event()
        self.thread=threading.Thread(target=self.run,args=(period,callback),daemon=True)
        self.thread.start()

    def run(self,period,callback):
        release=time.perf_counter()+period;sequence=0
        while not self.stop.wait(max(0.,release-time.perf_counter())):
            now=time.perf_counter();missed=max(0,int((now-release)//period))
            release+=missed*period;sequence+=missed+1
            callback(SimpleNamespace(wall_expected=release,release_sequence=sequence,missed_releases=missed))
            release+=period

    def shutdown(self):
        self.stop.set()
