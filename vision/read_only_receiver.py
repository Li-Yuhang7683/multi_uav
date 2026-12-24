"""Opt-in independent SSE reader for a local operator's ground computer."""
from threading import Event, Thread
import time
from urllib.request import Request, build_opener, ProxyHandler
from vision.frame_timing import CaptureClock
from vision.target_stream import TARGET_STREAM_URL, MAX_EVENT_BYTES, iter_target_payloads


class ReadOnlyVisionReceiver:
    def __init__(self, monitor, *, timeout_s=1., reconnect_s=.5):
        self.monitor = monitor
        self.timeout_s = timeout_s
        self.reconnect_s = reconnect_s
        self.stop_event = Event()
        self.thread = None

    def start(self):
        if self.thread is not None:
            raise RuntimeError("Vision receiver already started")
        self.thread = Thread(target=self._run, daemon=True, name="read-only-vision")
        self.thread.start()

    @property
    def running(self):
        return self.thread is not None and self.thread.is_alive()

    def request_stop(self):
        """Signal shutdown without blocking the WebUI while an SSE read finishes."""
        self.stop_event.set()
        self.monitor.end_connection()

    def stop(self):
        self.request_stop()
        if self.thread is not None:
            self.thread.join(timeout=2)

    def _run(self):
        # Do not proxy a private LAN data source or accept browser-supplied URLs.
        opener = build_opener(ProxyHandler({}))
        while not self.stop_event.is_set():
            try:
                request = Request(TARGET_STREAM_URL, headers={"Accept":"text/event-stream",
                                  "Cache-Control":"no-cache"},
                                  method="GET")
                before = time.monotonic_ns()
                with opener.open(request, timeout=self.timeout_s) as response:
                    after = time.monotonic_ns()
                    if response.headers.get_content_type() != "text/event-stream":
                        raise ValueError("Unexpected SSE content type")
                    clock = CaptureClock.from_headers(response.headers, before, after)
                    self.monitor.begin_connection(clock=clock)
                    def lines():
                        while not self.stop_event.is_set():
                            line = response.readline(MAX_EVENT_BYTES + 1)
                            if not line:
                                break
                            if len(line) > MAX_EVENT_BYTES:
                                raise ValueError("SSE line too long")
                            yield line
                    for payload in iter_target_payloads(lines()):
                        if self.stop_event.is_set():
                            break
                        self.monitor.accept(payload)
            except (OSError, ValueError, UnicodeError):
                pass
            finally:
                self.monitor.end_connection()
            self.stop_event.wait(self.reconnect_s)
