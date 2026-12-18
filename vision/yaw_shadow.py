"""Live SSE shadow calculation only. Never imports or constructs a flight transport.

The server-side worker consumes latest-only observations, on the same local
monotonic clock as the receiver. It never writes a mission or a setpoint.
"""
from collections import Counter, deque
import csv
import logging
from io import StringIO
from threading import Event, Lock, Thread
import time

from vision.yaw_alignment_preview import VisualYawParameters, VisualYawPreview, wrap_deg

TICK_NS=50_000_000
TRACE_LIMIT=2400


class YawShadow:
    def __init__(self, monitor, *, enabled):
        self.monitor=monitor
        self.enabled=enabled
        self._lock=Lock()
        self._stop=Event()
        self._thread=None
        self._preview=None
        self._active=False
        self._revision=0
        self._tag_id=None
        self._started_ns=None
        self._continuity=None
        self._last_tick=None
        self._stats=Counter()
        self._trace=deque(maxlen=TRACE_LIMIT)
        self._latest=None
        self._max_gap_ms=0.0

    def start_worker(self):
        if self._thread is not None:
            raise RuntimeError("Shadow worker already started")
        self._thread=Thread(target=self._run,daemon=True,name="vision-yaw-shadow")
        self._thread.start()

    def close(self):
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=2)
        with self._lock:
            if self._preview is not None:
                self._preview.pause("STOPPED")
            self._active=False

    def _run(self):
        deadline=time.monotonic_ns()
        while not self._stop.is_set():
            now=time.monotonic_ns()
            if now<deadline:
                self._stop.wait((deadline-now)/1e9)
                continue
            try:
                self.tick()
            except Exception:
                # A preview failure must not silently leave a stale running UI.
                logging.exception("Visual yaw shadow worker failed")
                with self._lock:
                    if self._preview is not None:
                        self._preview.pause("SHADOW_WORKER_ERROR")
                    self._active=False
                    self._revision+=1
            deadline+=TICK_NS
            now=time.monotonic_ns()
            if deadline<=now:
                # Do not replay missed control ticks.
                deadline=now+TICK_NS

    def _check_revision(self, revision):
        if type(revision) is not int or revision!=self._revision:
            raise ValueError("STALE_SHADOW_REVISION")

    def start(self, revision, parameters, nominal_yaw_deg, tag_id, *, now_ns=None):
        with self._lock:
            self._check_revision(revision)
            if not self.enabled:
                raise ValueError("READ_ONLY_VISION_NOT_ENABLED")
            if self._active:
                raise ValueError("SHADOW_ALREADY_RUNNING")
            params=VisualYawParameters(**parameters)
            if type(tag_id) is not int or tag_id<0:
                raise ValueError("Expected nonnegative Tag ID")
            self._preview=VisualYawPreview(nominal_yaw_deg,params)
            self._active=True
            self._tag_id=tag_id
            self._started_ns=time.monotonic_ns() if now_ns is None else now_ns
            self._continuity=self._last_tick=self._latest=None
            self._stats.clear()
            self._trace.clear()
            self._max_gap_ms=0.0
            self._revision+=1
            return self._snapshot()

    def stop(self, revision):
        with self._lock:
            self._check_revision(revision)
            if not self._active:
                raise ValueError("SHADOW_NOT_RUNNING")
            self._active=False
            self._preview.pause("STOPPED")
            self._revision+=1
            return self._snapshot()

    def tick(self, *, now_ns=None):
        """One observation pass, callable with deterministic local time in tests."""
        with self._lock:
            if not self._active:
                return
            obs=self.monitor.observation(now_ns=now_ns)
            now=obs.now_ns
            if self._last_tick is not None:
                self._max_gap_ms=max(self._max_gap_ms,(now-self._last_tick)/1e6)
            self._last_tick=now
            p=self._preview
            if self._continuity is not None and obs.continuity!=self._continuity:
                p.pause("SOURCE_DISCONTINUITY")
                self._stats["discontinuities"]+=1
            self._continuity=obs.continuity
            target=obs.sample
            if target is None:
                result=p.pause(obs.reason or "NO_VALID_TARGET")
            elif target.tag_id!=self._tag_id:
                result=p.pause("UNEXPECTED_TAG_ID")
            elif obs.receipt_ns<self._started_ns:
                result=p.pause("WAITING_POST_START_SAMPLE")
            else:
                result=p.update(valid=True,error_deg=target.yaw_error_deg,
                                receipt_ns=obs.receipt_ns,now_ns=now)
            reason=result["reason"]
            self._stats["ticks"]+=1
            if reason in ("PRIMED_NO_INTEGRATION","UPDATING","DEADBAND","OFFSET_LIMIT"):
                self._stats["fresh_samples"]+=1
            if reason=="DUPLICATE_SAMPLE":
                self._stats["duplicate_ticks"]+=1
            elif reason not in ("PRIMED_NO_INTEGRATION","UPDATING","DEADBAND","OFFSET_LIMIT"):
                self._stats["unusable_ticks"]+=1
            row=dict(elapsed_s=round((now-self._started_ns)/1e9,6),
                     connected=obs.connected,continuity=obs.continuity,
                     frame_id=None if target is None else target.frame_id,
                     stamp_ns=None if target is None else target.stamp_ns,
                     tag_id=None if target is None else target.tag_id,
                     age_ms=None if obs.age_ms is None else round(obs.age_ms,3),
                     raw_sse_yaw_error_deg=None if target is None else target.yaw_error_deg,
                     signed_error_deg=None if result["raw_error_deg"] is None else
                         wrap_deg(p.params.sign*result["raw_error_deg"]),
                     filtered_error_deg=result["filtered_error_deg"],
                     nominal_relative_yaw_deg=result["nominal_relative_yaw_deg"],
                     offset_deg=result["offset_deg"],
                     relative_target_yaw_deg=result["relative_target_yaw_deg"],
                     saturated=result["saturated"],reason=reason)
            self._latest=row
            self._trace.append(row)

    def _snapshot(self):
        return dict(mode="READ_ONLY_SHADOW", enabled=self.enabled, active=self._active,
                    revision=self._revision,expected_tag_id=self._tag_id,
                    calculation=None if self._preview is None else self._preview.snapshot(),
                    latest=self._latest,max_tick_gap_ms=round(self._max_gap_ms,3),
                    stats={k:self._stats[k] for k in ("ticks","fresh_samples","duplicate_ticks",
                                                    "unusable_ticks","discontinuities")},
                    trace_rows=len(self._trace), trace_limit=TRACE_LIMIT,
                    flight_commands_enabled=False)

    def snapshot(self):
        with self._lock:
            return self._snapshot()

    def export_csv(self):
        with self._lock:
            rows=list(self._trace)
        if not rows:
            raise ValueError("NO_SHADOW_TRACE")
        output=StringIO()
        writer=csv.DictWriter(output,fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
        return output.getvalue()
