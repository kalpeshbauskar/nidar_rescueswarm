"""Safe simulator-only launch sequencer for START MISSION.

Strictly refuses to run unless --simulator is set AND both drone ports are on 127.0.0.1.
Sequence per drone:
  GUIDED -> ARM -> TAKEOFF 10 m -> confirm height -> AUTO -> confirm 'search started'
Drone 2 launches 30 s after Drone 1. If Drone 1 fails, Drone 2 is NOT launched.
Cancels immediately if ABORT is pressed or link is lost.
"""
import threading
import time

import control_centre as cc
from gcs.drone_hub import SharedDroneHub, is_local_127_endpoint

MAV_CMD_DO_SET_MODE = 176
MAV_CMD_NAV_TAKEOFF = 22
MAV_CMD_COMPONENT_ARM_DISARM = 400
MAV_MODE_FLAG_CUSTOM_MODE_ENABLED = 1
MODE_AUTO = 3
MODE_GUIDED = 4

TAKEOFF_ALT_M = 10.0
TAKEOFF_CONFIRM_ALT_M = 8.5
LAUNCH_DELAY_D2_S = 30.0


class MissionLauncher:
    """Runs the staggered dual-drone simulator launch sequence over SharedDroneHub."""

    def __init__(self, hub: SharedDroneHub, simulator_flag: bool,
                 status_cb=None, finished_cb=None, d2_delay_s: float = LAUNCH_DELAY_D2_S):
        self.hub = hub
        self.simulator_flag = simulator_flag
        self.status_cb = status_cb
        self.finished_cb = finished_cb
        self.d2_delay_s = float(d2_delay_s)

        self.cancel_event = threading.Event()
        self.running = False
        self._thread = None

    def is_allowed(self) -> bool:
        return (
            bool(self.simulator_flag)
            and is_local_127_endpoint(self.hub.ports[1])
            and is_local_127_endpoint(self.hub.ports[2])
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
        self.hub.clear_acks(did, cmd_id)
        if not self.hub.send_command_long(did, cmd_id, **kwargs):
            return False, f"failed to send {step_name}"
        res = self.hub.wait_ack(did, cmd_id, ack_timeout, self.cancel_event)
        if res == "CANCELLED":
            return False, "CANCELLED by ABORT"
        if res is None:
            return False, f"no ACK for {step_name}"
        if res != 0:
            rname = cc.MAV_RESULT_NAMES.get(res, f"CODE_{res}")
            return False, f"{step_name} refused ({rname})"
        return True, "OK"

    def _launch_one(self, did: int):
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

            # Wait until 30 s after Drone 1 launch start (checking cancel & link every 0.1 s)
            target_d2 = d1_start + self.d2_delay_s
            while time.monotonic() < target_d2:
                if self.cancel_event.is_set():
                    summary = "Launch cancelled by ABORT before Drone 2."
                    self._emit(summary, "ERR")
                    return
                if not self.hub.drones[2].is_link_ok():
                    summary = "D2 link lost during countdown — Drone 2 NOT launched."
                    self._emit(summary, "ERR")
                    return
                rem = max(0, int(round(target_d2 - time.monotonic())))
                if self.status_cb:
                    self.status_cb(f"D1 searching. Launching D2 in {rem} s...", "INFO")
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
