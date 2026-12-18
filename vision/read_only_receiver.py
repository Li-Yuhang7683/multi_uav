"""Opt-in independent SSE reader for a local operator's ground computer."""
from threading import Event, Thread
from urllib.request import Request, build_opener, ProxyHandler
from vision.target_stream import TARGET_STREAM_URL, MAX_EVENT_BYTES, iter_target_payloads


class ReadOnlyVisionReceiver:
    def __init__(self, monitor):
        self.monitor = monitor
        self.stop_event = Event()
        self.thread = None

    def start(self):
        if self.thread is not None:
            raise RuntimeError("Vision receiver already started")
        self.thread = Thread(target=self._run, daemon=True, name="read-only-vision")
        self.thread.start()

    def stop(self):
        self.stop_event.set()
        self.monitor.end_connection()
        if self.thread is not None:
            self.thread.join(timeout=2)

    def _run(self):
        # Do not proxy a private LAN data source or accept browser-supplied URLs.
        opener = build_opener(ProxyHandler({}))
        while not self.stop_event.is_set():
            try:
                request = Request(TARGET_STREAM_URL, headers={"Accept":"text/event-stream"},
                                  method="GET")
                with opener.open(request, timeout=1) as response:
                    if response.headers.get_content_type() != "text/event-stream":
                        raise ValueError("Unexpected SSE content type")
                    self.monitor.begin_connection()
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
            self.stop_event.wait(.5)
