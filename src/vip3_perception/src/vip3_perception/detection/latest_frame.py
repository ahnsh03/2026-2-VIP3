"""One pending frame; freshness uses local monotonic receipt time only."""
import threading
import time


class LatestFrameBuffer:
    def __init__(self):
        self.condition = threading.Condition()
        self.pending = None
        self.closed = False

    def put(self, message):
        with self.condition:
            if not self.closed:
                self.pending = (message, time.monotonic())
                self.condition.notify()

    def take(self, timeout=.1):
        with self.condition:
            self.condition.wait_for(lambda: self.pending is not None or self.closed, timeout)
            pending, self.pending = self.pending, None
            return pending

    def close(self):
        with self.condition:
            self.closed = True
            self.pending = None
            self.condition.notify_all()
