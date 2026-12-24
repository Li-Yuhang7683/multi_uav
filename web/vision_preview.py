"""Operator-started, display-only camera stream, separate from the flight worker."""
import asyncio
from urllib.parse import urlsplit
from uuid import uuid4

from vision.target_stream import TARGET_STREAM_URL, LatestVisionTarget
from web.flight_tuning import FlightTuning


class VisionPreview:
    """One reader shared by live workbench tabs. Called on the ASGI loop."""

    IDLE_SECONDS = 10

    def __init__(self, receiver_factory):
        self._factory = receiver_factory
        self._tuning = FlightTuning()
        self._receiver = self._monitor = self._expiry = None
        self._id = uuid4().hex
        self._stopping = False

    @property
    def active(self):
        # Do not allow another SSE reader until the previous thread has exited.
        if self._receiver is not None and not self._receiver.running:
            self._clear()
        return self._receiver is not None

    def _clear(self):
        if self._expiry is not None:
            self._expiry.cancel()
        self._receiver = self._monitor = self._expiry = None
        self._stopping = False
        self._id = uuid4().hex

    def _stop(self):
        if self._expiry is not None:
            self._expiry.cancel()
            self._expiry = None
        if self.active and not self._stopping:
            self._stopping = True
            self._receiver.request_stop()

    def command(self, action, body, *, tuning=None):
        active = self.active
        if set(body) != {"id"} or body["id"] != self._id or self._stopping:
            raise ValueError("视觉预览状态已变化，请核对当前连接")
        if action == "vision-start" and not active:
            self._tuning = tuning or FlightTuning()
            monitor = LatestVisionTarget(**self._tuning.frame_limits())
            receiver = self._factory(monitor, timeout_s=self._tuning.sse_timeout_s,
                                     reconnect_s=self._tuning.sse_reconnect_s)
            receiver.start()
            self._monitor, self._receiver = monitor, receiver
            self._id = uuid4().hex
        elif action == "vision-stop" and active:
            self._stop()
        else:
            raise ValueError("请核对视觉板卡是否已连接")

    def snapshot(self):
        active = self.active
        data = None
        if active and not self._stopping:
            # A closed browser must not keep retrying the camera indefinitely.
            if self._expiry is not None:
                self._expiry.cancel()
            self._expiry = asyncio.get_running_loop().call_later(self.IDLE_SECONDS, self._stop)
            data = self._monitor.snapshot()
        return dict(id=self._id, active=active, stopping=self._stopping,
                    address=urlsplit(TARGET_STREAM_URL).netloc, **self._tuning.frame_limits(),
                    idle_s=self.IDLE_SECONDS, data=data)

    async def close(self):
        self._stop()
        if self._receiver is not None:
            await asyncio.to_thread(self._receiver.stop)
        self._clear()
