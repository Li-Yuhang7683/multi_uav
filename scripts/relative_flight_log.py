"""Bounded, single-producer CSV diagnostics for the relative visual trial."""
import csv
import math
from queue import Full, Queue
from threading import Event, Thread
import time

from state.yaw_state import world_to_local_yaw, yaw_error


# Keep the original 25 columns in order for existing flight analysis.
COLUMNS = (
    "elapsed_s", "stage", "vision_phase", "vision_reason",
    "leader_x", "leader_y", "leader_z", "leader_yaw_world_deg",
    "follower_x", "follower_y", "follower_z", "follower_yaw_world_deg",
    "follower_yaw_relative_deg", "target_x", "target_y", "target_z",
    "reference_x", "reference_y", "reference_z", "target_yaw_world_deg",
    "reference_yaw_world_deg", "vision_error_deg", "vision_age_ms",
    "visual_offset_deg", "tx_count",
    "within", "sequence_status", "offboard_phase",
    "error_x_m", "error_y_m", "error_z_m", "error_xy_m", "target_error_m",
    "tracking_error_m", "reference_lag_m", "prior_tracking_error_m",
    "tracking_z_m", "reference_lag_z_m", "yaw_error_deg",
    "leader_position_age_ms", "leader_yaw_age_ms",
    "follower_position_age_ms", "follower_yaw_age_ms",
    "frame_id", "stamp_ns", "tag_id", "expected_tag_id", "vision_connected",
    "vision_receipt_ns", "vision_rx_age_ms", "vision_rx_reason",
    "vision_continuity", "active_continuity", "last_break_reason",
    "raw_yaw_error_deg", "filtered_error_deg", "filter_status", "takeover_detail",
    "tick_ns", "tx_ns", "tx_gap_ms", "log_dropped",
    "final_arrival_reason", "final_stable_s", "final_required_s", "final_sample_pairs",
    "final_relative_speed_mps", "final_relative_yaw_rate_deg_s", "final_qualified_ns",
    "position_skew_ms", "vision_source_stamp_ns", "vision_capture_earliest_ns",
    "vision_capture_latest_ns", "vision_sent_ns", "vision_processing_ms",
    "vision_network_upper_ms", "vision_delivery_upper_ms", "vision_age_upper_ms",
    "vision_timing_reason",
    "vision_sign", "signed_error_deg", "target_yaw_px4_deg", "reference_yaw_px4_deg",
    "yaw_limit_no_progress_s", "yaw_limit_required_s", "yaw_limit_samples",
    "yaw_limit_best_abs_error_deg", "yaw_limit_raw_error_deg", "yaw_limit_filtered_error_deg",
    "yaw_limit_tripped", "vision_timing_mode", "vision_backlog_ms",
    "trim_count", "trim_x_m", "trim_y_m", "trim_z_m", "trim_yaw_deg",
    "point_xy_m", "point_z_m", "point_yaw_deg", "point_dwell_s", "point_gap_ms",
    "point_age_ms", "point_speed_mps", "point_yaw_rate_deg_s", "point_reason", "point_stable_s",
    "tag_camera_x_mm", "tag_camera_y_mm", "tag_camera_z_mm", "tag_xyz_reason",
    "xyz_status", "xyz_error_norm_mm", "xyz_stable_s", "xyz_saturated",
    "xyz_target_camera_x_mm", "xyz_target_camera_y_mm", "xyz_target_camera_z_mm",
    "xyz_error_f_mm", "xyz_error_l_mm", "xyz_error_u_mm",
    "xyz_offset_f_mm", "xyz_offset_l_mm", "xyz_offset_u_mm",
    "vision_yaw_enabled", "vision_yaw_target_deg",
    "camera_x_sign", "camera_y_sign", "camera_z_sign",
    "camera_x_enabled", "camera_y_enabled", "camera_z_enabled",
    "leader_vehicle_id", "leader_sys_id", "follower_vehicle_id", "follower_sys_id",
    "xyz_max_offset_mm", "xyz_max_error_mm",
    "leader_reset_counter", "follower_reset_counter",
    "leader_reset_event_id", "leader_reset_jump_m", "leader_reset_yaw_deg", "leader_reset_reason",
    "follower_reset_event_id", "follower_reset_jump_m", "follower_reset_yaw_deg", "follower_reset_reason",
    "setpoint_kind", "unload_phase", "unload_confirmed_ns", "unload_sample_ns", "unload_start_ns",
    "unload_duration_s", "unload_elapsed_s", "unload_remaining_pct",
    "unload_initial", "unload_target", "unload_command", "unload_displacement_m",
    "vision_receipt_gap_ms", "vision_rx_plus_backlog_ms",
    "unload_frame",
    "recovery_issue", "recovery_frames", "recovery_stable_s", "recovery_elapsed_s",
    "final_yaw_max_age_ms", "final_yaw_max_gap_ms", "final_leader_yaw_gap_ms", "final_follower_yaw_gap_ms",
    "child_power_off", "child_power_off_ms", "child_power_off_low_ns", "unload_source",
    "auto_unload_state",
)


def _age(now, receipt):
    return None if receipt is None else (now - receipt) / 1e6


def _format_row(snapshot):
    # Only immutable poses, vectors, observations and scalars cross threads.
    (now, origin, leader, follower, target, reference, prior, target_yaw, reference_yaw,
     ages, obs, max_age_ms, cutoff_ns, transform, yaw_limit, values) = snapshot
    if yaw_limit is not None:
        values.update(("yaw_limit_" + key, value) for key, value in yaw_limit.snapshot().items())
    actual = follower.position_m
    dx, dy, dz = actual.x - target.x, actual.y - target.y, actual.z - target.z
    sample = obs.sample
    power = obs.power_at(now)
    if power is not None:
        values.update(child_power_off=power.value, child_power_off_ms=power.high_ns/1e6,
                      child_power_off_low_ns=power.low_ns)
    source = obs.raw_sample or sample
    # Camera measurements for calibration and replay, independent of Yaw activation.
    # Evaluate against the original control tick, never the writer's wall clock.
    issue = obs.position_rejection(now, max_age_ms, values["expected_tag_id"])
    values["tag_xyz_reason"] = issue
    if not issue:
        values["tag_camera_x_mm"], values["tag_camera_y_mm"], values["tag_camera_z_mm"] = sample.tag_xyz_mm
    timing = obs.capture_timing
    if timing is not None and obs.receipt_ns is not None:
        values.update(
            vision_capture_earliest_ns=timing.earliest_ns,
            vision_capture_latest_ns=timing.latest_ns,
            vision_sent_ns=timing.source_sent_ns,
            vision_processing_ms=None if timing.processing_ns is None else timing.processing_ns / 1e6,
            vision_network_upper_ms=timing.network_upper_ms(obs.receipt_ns),
            vision_delivery_upper_ms=timing.age_ms(obs.receipt_ns),
            vision_age_upper_ms=timing.age_ms(now),
        )
    values.update(
        elapsed_s=(now - origin) / 1e9, tick_ns=now,
        leader_x=leader.position_m.x, leader_y=leader.position_m.y, leader_z=leader.position_m.z,
        follower_x=actual.x, follower_y=actual.y, follower_z=actual.z,
        target_x=target.x, target_y=target.y, target_z=target.z,
        reference_x=reference.x, reference_y=reference.y, reference_z=reference.z,
        leader_yaw_world_deg=math.degrees(leader.yaw_rad),
        follower_yaw_world_deg=math.degrees(follower.yaw_rad),
        follower_yaw_relative_deg=math.degrees(yaw_error(follower.yaw_rad, leader.yaw_rad)),
        target_yaw_world_deg=math.degrees(target_yaw),
        reference_yaw_world_deg=math.degrees(reference_yaw),
        target_yaw_px4_deg=math.degrees(world_to_local_yaw(transform, target_yaw)),
        reference_yaw_px4_deg=math.degrees(world_to_local_yaw(transform, reference_yaw)),
        yaw_error_deg=math.degrees(yaw_error(follower.yaw_rad, target_yaw)),
        error_x_m=dx, error_y_m=dy, error_z_m=dz, error_xy_m=math.hypot(dx, dy),
        target_error_m=math.hypot(dx, dy, dz),
        tracking_error_m=math.dist(actual.as_tuple(), reference.as_tuple()),
        reference_lag_m=math.dist(target.as_tuple(), reference.as_tuple()),
        prior_tracking_error_m=math.dist(actual.as_tuple(), prior.as_tuple()),
        tracking_z_m=actual.z - reference.z, reference_lag_z_m=target.z - reference.z,
        leader_position_age_ms=_age(now, ages[0]), leader_yaw_age_ms=_age(now, ages[1]),
        follower_position_age_ms=_age(now, ages[2]), follower_yaw_age_ms=_age(now, ages[3]),
        position_skew_ms=_age(ages[2], ages[0]) if ages[2] is not None else None,
        vision_source_stamp_ns=source.stamp_ns if source else None,
        vision_timing_mode=obs.timing_mode, vision_backlog_ms=obs.backlog_ms,
        vision_receipt_gap_ms=obs.receipt_gap_ms,
        vision_rx_plus_backlog_ms=(obs.rx_age_at_ms(now) + obs.backlog_ms
                                  if obs.backlog_ms is not None and obs.receipt_ns is not None else None),
        vision_timing_reason=obs.rejection(now, max_age_ms, not_before_ns=cutoff_ns),
        frame_id=sample.frame_id if sample else None, stamp_ns=sample.stamp_ns if sample else None,
        tag_id=sample.tag_id if sample else None, vision_connected=obs.connected,
        vision_receipt_ns=obs.receipt_ns, vision_rx_age_ms=_age(now, obs.receipt_ns),
        vision_rx_reason=obs.reason, vision_continuity=obs.continuity,
        last_break_reason=obs.last_break_reason,
        raw_yaw_error_deg=sample.yaw_error_deg if sample else None,
    )
    if values.get("unload_phase"):
        # The last navigation pose is not a position command during unload.
        for key in ("target_x", "target_y", "target_z", "reference_x", "reference_y", "reference_z",
                    "target_yaw_world_deg", "reference_yaw_world_deg", "target_yaw_px4_deg",
                    "reference_yaw_px4_deg", "yaw_error_deg", "error_x_m", "error_y_m", "error_z_m",
                    "error_xy_m", "target_error_m", "tracking_error_m", "reference_lag_m",
                    "prior_tracking_error_m", "tracking_z_m", "reference_lag_z_m", "within"):
            values[key] = None
    return values


class RelativeFlightLog:
    """Create the header before flight. Never wait for disk or queue space on TX."""

    def __init__(self, path, *, capacity=512):
        if capacity <= 0:
            raise ValueError("Bounded CSV queue required")
        self._queue = Queue(maxsize=capacity)
        self._closing = Event()
        self._thread = Thread(target=self._run, name="relative-flight-csv", daemon=True)
        self._last_tx_ns = None
        self._submitted = 0
        self.dropped = 0
        self.written = 0
        self.error = None
        self._file = path.open("x", newline="", encoding="utf-8")
        try:
            self._writer = csv.DictWriter(self._file, fieldnames=COLUMNS)
            self._writer.writeheader()
            self._file.flush()
            self._thread.start()
        except BaseException:
            self._file.close()
            raise

    def record(self, **fields):
        """A diagnostic failure must never interrupt the position stream."""
        self._submitted += 1
        if self.error is not None:
            self.dropped += 1
            return
        try:
            self._queue.put_nowait(self._snapshot(**fields))
        except Full:
            self.dropped += 1
        except Exception as exc:
            self.dropped += 1
            self.error = repr(exc)

    def _snapshot(self, *, now, origin, tx_ns, nav, prior, leader, follower, ls, fs, obs,
                  reset_review=None, auto_unload_state=None):
        gap = _age(tx_ns, self._last_tx_ns)
        self._last_tx_ns = tx_ns
        trial = nav.visual
        values = dict(
            leader_vehicle_id=leader.vehicle_id, leader_sys_id=getattr(ls, "sys_id", None),
            follower_vehicle_id=follower.vehicle_id, follower_sys_id=getattr(fs, "sys_id", None),
            stage=nav.sequence.active_stage, vision_phase=trial.phase, vision_reason=trial.reason,
            vision_error_deg=trial.error_deg, vision_age_ms=trial.age_ms,
            visual_offset_deg=trial.offset_deg, tx_count=nav.streamer.sent_count,
            within=nav.within, sequence_status=nav.sequence.status.value,
            offboard_phase=nav.fsm.phase.value, expected_tag_id=trial.tag_id,
            active_continuity=trial.continuity, filtered_error_deg=trial.preview.filtered_error_deg,
            vision_sign=trial.params.sign, signed_error_deg=trial.preview.signed_error_deg,
            vision_yaw_enabled=trial.yaw_enabled, vision_yaw_target_deg=trial.yaw_target_deg,
            filter_status=trial.preview.reason, takeover_detail=trial.takeover_detail,
            tx_ns=tx_ns, tx_gap_ms=gap, log_dropped=self.dropped,
            setpoint_kind="POSITION_YAW", auto_unload_state=auto_unload_state,
        )
        if getattr(trial, "recovery", None) is not None:
            info = trial.recovery.snapshot(now)
            values.update(("recovery_"+key, info[key]) for key in ("issue", "frames", "stable_s", "elapsed_s"))
        ramp = getattr(nav, "unload", None)
        if ramp is not None:
            values.update(setpoint_kind="BODY_RATES_THRUST", unload_duration_s=ramp.request.settings.duration_s,
                          unload_remaining_pct=ramp.request.settings.remaining_pct)
            values.update(("unload_"+key, value) for key, value in ramp.snapshot().items())
        if reset_review is not None:
            # Snapshot scalars only. Several resets between sends are recorded
            # separately in the archive, including a stop before the next TX.
            for role, state in (("leader", ls), ("follower", fs)):
                values[role+"_reset_counter"] = state.reset.odometry_reset_counter
                event = reset_review.latest.get(state.name)
                if event is not None:
                    values[role+"_reset_event_id"] = event.event_id
                    values[role+"_reset_jump_m"] = event.jump_m
                    values[role+"_reset_yaw_deg"] = event.yaw_jump_deg
                    values[role+"_reset_reason"] = event.reason
        gate = getattr(nav, "final_arrival", None)
        xyz = trial.position
        if xyz is not None:
            values["camera_x_sign"], values["camera_y_sign"], values["camera_z_sign"] = xyz.polarity
            values["camera_x_enabled"], values["camera_y_enabled"], values["camera_z_enabled"] = xyz.camera_axes
            # Tuples are replaced, never mutated, by the control loop.
            values.update(xyz_status=xyz.status, xyz_error_norm_mm=xyz.error_norm_mm,
                          xyz_max_offset_mm=xyz.config["max_offset_mm"], xyz_max_error_mm=xyz.max_error_mm,
                          xyz_stable_s=xyz.stable_s, xyz_saturated=xyz.saturated)
            values["xyz_target_camera_x_mm"], values["xyz_target_camera_y_mm"], values["xyz_target_camera_z_mm"] = xyz.config["target_mm"]
            values["xyz_offset_f_mm"], values["xyz_offset_l_mm"], values["xyz_offset_u_mm"] = xyz.offset_mm
            if xyz.error_mm is not None:
                values["xyz_error_f_mm"], values["xyz_error_l_mm"], values["xyz_error_u_mm"] = xyz.error_mm
        mission = getattr(nav, "mission", None)
        if mission and mission.point_arrivals and nav.sequence.active_index >= 0:
            rule = mission.point_arrivals[nav.sequence.active_index]
            active = gate if nav.checking_final_arrival else mission.intermediate_gate
            x, y, z, yaw = mission.trim
            values.update(trim_count=nav.trim_count, trim_x_m=x, trim_y_m=y, trim_z_m=z, trim_yaw_deg=yaw,
                          point_xy_m=rule.xy_tolerance_m, point_z_m=rule.z_tolerance_m,
                          point_yaw_deg=rule.yaw_tolerance_deg, point_dwell_s=rule.dwell_s,
                          point_gap_ms=rule.max_gap_ms, point_age_ms=rule.max_age_ms,
                          point_speed_mps=rule.max_relative_speed_mps,
                          point_yaw_rate_deg_s=rule.max_relative_yaw_rate_deg_s,
                          point_reason=active.reason if active else None, point_stable_s=mission.arrival_s)
        if gate and (nav.checking_final_arrival or trial.active_ns == now):
            # Copy scalars before queueing. The next poll can reset the gate.
            values.update(final_arrival_reason=gate.reason, final_stable_s=gate.stable_s,
                          final_required_s=gate.limits.dwell_s, final_sample_pairs=gate.samples,
                          final_relative_speed_mps=gate.speed_mps,
                          final_relative_yaw_rate_deg_s=gate.yaw_rate_deg_s,
                          final_qualified_ns=gate.qualified_ns)
            if gate.yaw_limits:
                gaps = gate.yaw_gap_ms
                values.update(final_yaw_max_age_ms=gate.yaw_limits.max_age_ms,
                              final_yaw_max_gap_ms=gate.yaw_limits.max_gap_ms,
                              final_leader_yaw_gap_ms=gaps["leader"], final_follower_yaw_gap_ms=gaps["follower"])
        ages = (ls.world.timestamp.receive_time_ns, ls.attitude.euler_timestamp.receive_time_ns,
                fs.world.timestamp.receive_time_ns, fs.attitude.euler_timestamp.receive_time_ns)
        return (now, origin, leader, follower, nav.target, nav.reference,
                prior, nav.target_yaw, nav.reference_yaw, ages, obs, trial.params.max_age_ms,
                trial.capture_not_before_ns, nav.transform, trial.preview.limit, values)

    def _run(self):
        try:
            with self._file:
                next_flush = time.monotonic() + 1
                while not self._closing.is_set() or not self._queue.empty():
                    snapshot = self._queue.get()
                    if snapshot is None:
                        break
                    self._writer.writerow(_format_row(snapshot))
                    self.written += 1
                    if time.monotonic() >= next_flush:
                        self._file.flush()
                        next_flush = time.monotonic() + 1
        except Exception as exc:
            self.error = repr(exc)

    def close(self):
        # Called only after transmission stops. A stalled filesystem must not
        # prevent terminal restoration indefinitely.
        self._closing.set()
        # Wake an idle writer directly. A full queue already guarantees a
        # wake-up, and the closing flag lets it exit after the last row.
        try:
            self._queue.put_nowait(None)
        except Full:
            pass
        self._thread.join(timeout=2)
        if self._thread.is_alive():
            self.error = "CSV drain timeout"
        if self.dropped or self.error:
            print("[WARN] Incomplete relative CSV:", self.error or "queue full",
                  "written:", self.written, "dropped:", self.dropped,
                  "unconfirmed:", self._submitted - self.written - self.dropped)
