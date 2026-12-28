"""回放时间由客户端单调时钟驱动，不接触在线服务。"""

from ..core.monitor import Monitor
from ..storage.reader import Capture


class ReplaySource:
    def open(self, path):
        self.capture = Capture(path)
        self.profile = self.capture.profile
        self.duration = (self.capture.last_ns - self.capture.first_ns) / 1e9
        self.seek(0)

    def receive(self, seconds):
        self.now = self.capture.first_ns + round(seconds * 1e9)
        while self.next_frame and self.next_frame.ns <= self.now:
            batch = []
            while len(batch) < 512 and self.next_frame and self.next_frame.ns <= self.now:
                batch.append(self.next_frame)
                self.next_frame = next(self.frames, None)
            self.monitor.update(batch)

    def seek(self, seconds):
        self.monitor = Monitor(self.profile, self.capture.info.get("tick_ns"))
        self.frames = self.capture.read_frames()
        self.next_frame = next(self.frames, None)
        self.receive(seconds)

    def close(self):
        self.capture.close()
