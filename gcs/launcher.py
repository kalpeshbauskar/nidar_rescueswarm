"""Safe simulator-only launch sequencer for START MISSION.

Strictly refuses to run unless --simulator is set AND both drones are on 127.0.0.1 AND both proved
themselves that they are simulators. Stops without a command when a drone reports a mode we did not set.
Sequence per drone:
  GUIDED -> ARM -> TAKEOFF 10 m -> confirm height -> AUTO -> confirm 'search started'
Drone 2 launches 30 s after Drone 1. If Drone 1 fails, Drone 2 is NOT launched.
Cancels immediately if ABORT is pressed or link is lost.
"""
import threading
import time

import control_centre as cc
from gcs.drone_hub import SharedDroneHub

MAV_CMD_DO_SET_MODE = 176
MAV_CMD_NAV_TAKEOFF = 22
MAV_CMD_COMPONENT_ARM_DISARM = 400
MAV_MODE_FLAG_CUSTOM_MODE_ENABLED = 1
MODE_AUTO = 3
MODE_GUIDED = 4

TAKEOFF_ALT_M = 10.0
TAKEOFF_CONFIRM_ALT_M = 8.5
LAUNCH_DELAY_D2_S = 30.0
D2_LAUNCH_MAX_WAIT_S = 90.0
D1_MIN_DIST_FOR_D2_M = 60.0
D1_ALT_TOL_M = 2.0


class MissionLauncher:
    """Runs the staggered dual-drone simulator launch sequence over SharedDroneHub."""

    def __init__(self, hub: SharedDroneHub, simulator_flag: bool,
                 status_cb=None, finished_cb=None,
                 d2_delay_s: float = LAUNCH_DELAY_D2_S,
                 d2_max_wait_s: float = D2_LAUNCH_MAX_WAIT_S,
                 d1_search_alt_m: float = 25.0,
                 d1_min_dist_m: float = D1_MIN_DIST_FOR_D2_M):
        self.hub = hub
        self.simulator_flag = simulator_flag
        self.status_cb = status_cb
        self.finished_cb = finished_cb
        self.d2_delay_s = float(d2_delay_s)
        self.d2_max_wait_s = float(d2_max_wait_s)
        self.d1_search_alt_m = float(d1_search_alt_m)
        self.d1_min_dist_m = float(d1_min_dist_m)
        self.pads = {1: None, 2: None}

        self.cancel_event = threading.Event()
        self.running = False
        self._thread = None
        self._run_obj = None

    def is_allowed(self) -> bool:
        return (
            bool(self.simulator_flag)
            and self.hub.is_proven_sim(1)
            and self.hub.is_proven_sim(2)
        )

    def cancel(self):
        self.cancel_event.set()

    def _emit(self, text: str, level: str = "INFO"):
        self.hub.event_cb("LAUNCH" if level != "ERR" else "LAUNCH_ERR", text)
        self.hub.logger.log_command("START_MISSION", 0, level, text)
        if self.status_cb:
            self.status_cb(text, level)

    def start(self) -> bool:
        if not self.is_allowed():
            self._emit("Refused: Pilot launch only (requires --simulator and 127.0.0.1)", "ERR")
            return False
        if self.running:
            return False
        self.cancel_event.clear()
        self.running = True
        self._thread = threading.Thread(target=self._run, daemon=True, name="MissionLauncher")
        self._thread.start()
        return True

    def _wait_cond(self, did: int, pred, timeout: float, step_name: str):
        """Polls pred() until True, timeout, cancel_event, or link loss."""
        end = time.monotonic() + timeout
        drone = self.hub.drones[did]
        while time.monotonic() < end:
            if self.cancel_event.is_set():
                return False, "CANCELLED by ABORT"
            if not drone.is_link_ok():
                return False, f"link lost during {step_name}"
            if self.hub.ctrl[did].lost_to_other():
                return False, f"{self.hub.ctrl[did].label()} during {step_name}"
            if pred():
                return True, "OK"
            time.sleep(0.05)
        return False, f"timed out waiting for {step_name}"

    def _send_and_ack(self, did: int, cmd_id: int, step_name: str, ack_timeout: float = 4.0, **kwargs):
        drone = self.hub.drones[did]
        if self.cancel_event.is_set():
            return False, "CANCELLED by ABORT"
        if not drone.is_link_ok():
            return False, f"link lost before {step_name}"
        run = self._run_obj
        if cmd_id == MAV_CMD_DO_SET_MODE and step_name == "GUIDED":
            self.hub.ctrl[did].command("GUIDED")
        else:
            ok, why = self.hub.confirm_control(did, "GUIDED", run=run)
            if not ok:
                return False, f"control not confirmed before {step_name} ({why})"
            if cmd_id == MAV_CMD_DO_SET_MODE:
                self.hub.ctrl[did].command(step_name)
        self.hub.clear_acks(did, cmd_id)
        t0 = time.monotonic()
        with self.hub.run_locks[did]:
            if run is not None and run.cancelled.is_set():
                return False, "CANCELLED"
            if not self.hub.send_command_long(did, cmd_id, **kwargs):
                return False, f"failed to send {step_name}"
        res = self.hub.wait_ack(did, cmd_id, ack_timeout, self.cancel_event)
        if res == "CANCELLED":
            return False, "CANCELLED by ABORT"
        if res is None:
            self._refused = (cmd_id, "NO REPLY", t0, step_name)
            return False, f"no ACK for {step_name}"
        if res != 0:
            rname = cc.MAV_RESULT_NAMES.get(res, f"CODE_{res}")
            self._refused = (cmd_id, rname, t0, step_name)
            if cmd_id == MAV_CMD_DO_SET_MODE:
                self.hub.ctrl[did].command_failed()
            return False, f"{step_name} refused ({rname})"
        return True, "OK"

    def _launch_one(self, did: int):
        """Run the steps; a step that fails before AUTO must not leave the drone hovering."""
        run = self._run_obj = self.hub.begin_run(did, "START MISSION")
        self._refused = None
        try:
            ok, msg = self._launch_steps(did)
            ctrl = self.hub.ctrl[did]
            if not ok and not run.cancelled.is_set() and ctrl.armed and ctrl.expected == "GUIDED":
                self.hub.auto_land_or_disarm(did, msg, lambda t, _c: self._emit(t, "ERR"), run)
            if not ok and self._refused and not self.cancel_event.is_set():     # only after the drone was made safe
                self._emit(self.hub.explain_failure(did, *self._refused, wait_s=0.0), "ERR")
            return ok, msg
        finally:
            self.hub.end_run(did, run)
            self._run_obj = None

    def _launch_steps(self, did: int):
        drone = self.hub.drones[did]
        self.hub.search_started[did].clear()

        # 1. Mode GUIDED
        self._emit(f"D{did}: Setting mode GUIDED...")
        ok, err = self._send_and_ack(
            did, MAV_CMD_DO_SET_MODE, "GUIDED",
            p1=MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, p2=MODE_GUIDED,
        )
        if not ok:
            return False, f"D{did} FAILED at GUIDED: {err}"
        ok, err = self._wait_cond(did, lambda: drone.mode == "GUIDED", 4.0, "mode GUIDED")
        if not ok:
            return False, f"D{did} FAILED at GUIDED: {err}"
        self._emit(f"D{did}: GUIDED OK")

        # 2. ARM
        self._emit(f"D{did}: Arming...")
        ok, err = self._send_and_ack(did, MAV_CMD_COMPONENT_ARM_DISARM, "ARM", p1=1)
        if not ok:
            return False, f"D{did} FAILED at ARM: {err}"
        ok, err = self._wait_cond(did, lambda: bool(drone.armed), 5.0, "ARM confirm")
        if not ok:
            return False, f"D{did} FAILED at ARM: {err}"
        self._emit(f"D{did}: ARMED OK")

        # 3. TAKEOFF to 10 m
        self._emit(f"D{did}: Taking off to {TAKEOFF_ALT_M:.0f} m...")
        ok, err = self._send_and_ack(did, MAV_CMD_NAV_TAKEOFF, "TAKEOFF 10m", p7=TAKEOFF_ALT_M)
        if not ok:
            return False, f"D{did} FAILED at TAKEOFF: {err}"

        # 4. Confirm height reached (~10 m)
        ok, err = self._wait_cond(
            did,
            lambda: (drone.rel_alt_m or 0.0) >= TAKEOFF_CONFIRM_ALT_M,
            30.0,
            f"height {TAKEOFF_ALT_M:.0f} m",
        )
        if not ok:
            return False, f"D{did} FAILED climbing to {TAKEOFF_ALT_M:.0f} m: {err}"
        self._emit(f"D{did}: Reached {drone.rel_alt_m:.1f} m OK")

        # 5. Switch to AUTO
        self._emit(f"D{did}: Switching to AUTO...")
        ok, err = self._send_and_ack(
            did, MAV_CMD_DO_SET_MODE, "AUTO",
            p1=MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, p2=MODE_AUTO,
        )
        if not ok:
            return False, f"D{did} FAILED at AUTO: {err}"
        ok, err = self._wait_cond(did, lambda: drone.mode == "AUTO", 4.0, "mode AUTO")
        if not ok:
            return False, f"D{did} FAILED at AUTO: {err}"
        self._emit(f"D{did}: AUTO OK — waiting for 'search started'...")

        # 6. Confirm 'NIDAR search started'
        ok, err = self._wait_cond(
            did,
            lambda: self.hub.search_started[did].is_set() or drone.raw_state == "SEARCH",
            15.0,
            "'search started'",
        )
        if not ok:
            return False, f"D{did} FAILED confirming 'search started': {err}"
        self._emit(f"D{did}: SEARCH STARTED OK")
        return True, "OK"

    def _d2_launch_gate(self, d1_start: float):
        """Round 3 Item 2: Returns (ready: bool, reason: str)."""
        elapsed = time.monotonic() - d1_start
        d1 = self.hub.drones[1]
        d2 = self.hub.drones[2]
        if not d2.is_link_ok():
            return False, "D2 link lost"
        if not d1.is_link_ok():
            return False, "D1 link lost"
        if elapsed < self.d2_delay_s:
            return False, f"waiting {max(0, int(round(self.d2_delay_s - elapsed)))} s minimum gap"
        if d1.mode != "AUTO":
            return False, f"D1 mode is {d1.mode} (need AUTO)"
        alt1 = d1.rel_alt_m
        if alt1 is None or abs(alt1 - self.d1_search_alt_m) > D1_ALT_TOL_M:
            return False, f"D1 alt {alt1 if alt1 is not None else '--'} m (need {self.d1_search_alt_m:.0f}±{D1_ALT_TOL_M:.0f} m)"
        if d1.lat is None or d1.lon is None:
            return False, "D1 position unknown"
        p1 = self.pads.get(1) or ((d1.home_lat, d1.home_lon) if d1.home_lat is not None else None)
        p2 = self.pads.get(2) or ((d2.home_lat, d2.home_lon) if d2.home_lat is not None else p1)
        if p1 is None or p2 is None:
            return False, "pad coordinates unknown"
        d_p1 = cc.geo_dist_m((d1.lat, d1.lon), p1)
        d_p2 = cc.geo_dist_m((d1.lat, d1.lon), p2)
        d_min = min(d_p1, d_p2)
        if d_min < self.d1_min_dist_m:
            return False, f"D1 only {d_min:.0f} m from pads (need >= {self.d1_min_dist_m:.0f} m)"
        return True, f"OK (D1 {d_min:.0f} m from pads, alt {alt1:.1f} m, AUTO, {elapsed:.0f} s)"

    def _run(self):
        ok_all = False
        summary = ""
        try:
            d1_start = time.monotonic()
            ok1, msg1 = self._launch_one(1)
            if not ok1:
                summary = f"{msg1} — Drone 2 NOT launched."
                self._emit(summary, "ERR")
                return

            # Wait for ALL D2 launch gate conditions (max 90 s from D1 launch start)
            deadline = d1_start + self.d2_max_wait_s
            last_reason = ""
            while True:
                if self.cancel_event.is_set():
                    summary = "Launch cancelled by ABORT before Drone 2."
                    self._emit(summary, "ERR")
                    return
                if not self.hub.drones[2].is_link_ok():
                    summary = "D2 link lost during countdown — Drone 2 NOT launched."
                    self._emit(summary, "ERR")
                    return
                ready, reason = self._d2_launch_gate(d1_start)
                if ready:
                    self._emit(f"D2 launch gate {reason}")
                    break
                last_reason = reason
                if time.monotonic() >= deadline:
                    summary = f"D2 NOT launched after {self.d2_max_wait_s:.0f} s: {last_reason}."
                    self._emit(summary, "ERR")
                    return
                if self.status_cb:
                    self.status_cb(f"D1 searching. Holding D2 ({last_reason})...", "INFO")
                time.sleep(0.1)

            ok2, msg2 = self._launch_one(2)
            if not ok2:
                summary = msg2
                self._emit(summary, "ERR")
                return

            ok_all = True
            summary = "BOTH DRONES LAUNCHED AND SEARCHING"
            self._emit(summary, "OK")
        finally:
            self.running = False
            if self.finished_cb:
                self.finished_cb(ok_all, summary)
