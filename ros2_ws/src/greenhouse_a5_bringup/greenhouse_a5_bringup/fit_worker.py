"""The geometry fits of the camera gateway in their own process. Inside the node they share one Python interpreter with the joint, odometry and
image callbacks and ran about 8 times slower than alone (live run cam_smoke6: 30-40 s for one scan view)."""
import multiprocessing
import signal
from concurrent.futures import ProcessPoolExecutor
from concurrent.futures.process import BrokenProcessPool

from . import cam_gateway_core as C


def scan_job(dets, depth, intr, T, cfg, stems, memory):
    cands, _ = (C.analyse_scan_follow if cfg.scan_method == "follow" else C.analyse_scan)(dets, depth, intr, T, cfg, stems=stems, memory=memory)
    return cands, memory                                 # the memory changes in the worker: hand it back


def _init():
    signal.signal(signal.SIGINT, signal.SIG_IGN)         # the node ends the worker


class FitWorker:
    def __init__(self, log=print):
        self.log = log
        self.pool = self._new()
        self.pool.submit(int, 0)                         # start the process now, not at the first leaf

    @staticmethod
    def _new():
        return ProcessPoolExecutor(1, mp_context=multiprocessing.get_context("spawn"), initializer=_init)

    def call(self, fn, *args):
        """fn(*args) in the worker; if the worker died, once in this process (slower, same result) and the worker is started again."""
        try:
            return self.pool.submit(fn, *args).result()
        except BrokenProcessPool:
            self.log("fit worker died: computing in the node and starting a new one")
            self.pool = self._new()
            return fn(*args)

    def close(self):
        self.pool.shutdown(wait=False, cancel_futures=True)
