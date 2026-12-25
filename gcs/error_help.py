#!/usr/bin/env python3
"""Plain-English help for errors: what happened, why, and what to do (no Qt, no link access).

The short codes (NO REPLY, FAILED, ...) stay the return values everywhere else in the GCS. This module
only explains them. A cause is stated as fact only when the drone itself named it; otherwise it says
"possible causes"."""
import re

from gcs.logic import is_hm30_network_port

RESULT_MEANING = {
    "TEMP_REJECTED": "The drone understood the command but refuses it for now, because of its present state.",
    "DENIED": "The drone refused the command: not allowed in its present state, or a value is not valid.",
    "UNSUPPORTED": "This firmware does not know the command.",
    "FAILED": "The drone understood the command, but one of its own checks stopped it.",
    "IN_PROGRESS": "The drone is still working on the command and has not finished it.",
    "CANCELLED": "The command was cancelled before it finished.",
    "NO REPLY": "The command was sent, but no answer came back. It is NOT known whether the drone received it.",
    "NO LINK": "Nothing was sent: no heartbeat from this drone in the last 2 s.",
    "SEND ERR": "Nothing was sent: this computer could not write to the connection.",
}
COMMAND_NAME = {22: "TAKE OFF", 176: "MODE CHANGE", 183: "SERVO / KIT BAY", 209: "MOTOR TEST", 241: "CALIBRATION",
                246: "REBOOT", 400: "ARM", 401: "PRE-ARM CHECK"}
NO_REASON_HINT = {
    22: "Possible causes: not armed, not in GUIDED, or already in the air.",
    176: "Possible causes: the mode needs a GPS position that is not ready, or the mode is not available.",
    209: "Possible causes: drone is armed, not on the ground, safety switch not released, or RC not ready.",
    241: "Possible causes: drone is armed, or it is moving.",
    400: "Press RE-CHECK PRE-ARM on the CHECK page to make the drone list its reasons.",
}
LINK_FIX = "Check drone power, both HM30 units and the CONNECT page. Look at the drone before you try again."

# (pattern, cause, what to do). First match wins, so special texts come before general ones.
_DRONE_TEXTS = [(re.compile(p, re.I), c, f) for p, c, f in (
    (r"\(RC\d+\) is not neutral",
     "A stick was not in its centre position when the drone checked it.",
     "Let go of the stick so that it centres. Keep throttle fully down without pushing it sideways "
     "(sideways is yaw on a Mode 2 transmitter). If it is refused with the sticks centred, redo the RC "
     "calibration on SERVICE > 3. Calibration."),
    (r"throttle.*too high", "The throttle stick is up.", "Move the throttle stick fully down, then try again."),
    (r"throttle below failsafe|radio failsafe|rc failsafe|rc not found|no rc",
     "The drone gets no valid signal from the pilot's transmitter.",
     "Switch the transmitter on, check its link to the receiver, and check the RC values on SERVICE > 1. Sensors."),
    (r"rc.*(not calibrated|calibrat)|RC\d*_(MIN|MAX|TRIM)|rc\d* (min|max|trim)",
     "The transmitter calibration is missing or not valid.", "Do the RC calibration on SERVICE > 3. Calibration."),
    (r"safety switch", "The hardware safety switch is still on.",
     "Press and hold the safety switch (usually on the GPS unit) until its light is steady."),
    (r"mode change.*failed|requires position|mode not armable|mode is not armable",
     "The drone cannot use this flight mode now. Modes such as GUIDED and LOITER need a good GPS position.",
     "Wait for a 3D GPS fix and for the position estimate to settle, then try again."),
    (r"vehicle outside fence|outside.*fence|fence breach", "The drone is outside its fence.",
     "Move the drone inside the fence, or upload the right fence for this place."),
    (r"\bfence\b", "The fence settings are not complete, or the fence needs a GPS position.",
     "Check that the fence is uploaded and that FENCE_ALT_MAX and FENCE_RADIUS are right."),
    (r"compass.*inconsistent|check mag field|mag field",
     "The compasses disagree or the magnetic field looks wrong. Metal, magnets or power cables are often the reason.",
     "Move away from metal and vehicles. If it stays, calibrate the compass on SERVICE > 3. Calibration."),
    (r"compass|\bmag\b", "The compass is not healthy or not calibrated.",
     "Move away from metal, then calibrate the compass on SERVICE > 3. Calibration. Reboot if the drone asks."),
    (r"gyro", "The gyros are not calibrated, disagree or are not healthy.",
     "Keep the drone completely still and reboot it. If it stays, do the gyro calibration on SERVICE."),
    (r"accel|\bins\b|\bimu\b", "The accelerometers are not calibrated, disagree or are not healthy.",
     "Keep the drone still. If it stays, do the accelerometer calibration on SERVICE, then reboot."),
    (r"\bbaro", "The barometer (height sensor) is not healthy.",
     "Keep wind and sunlight off the flight controller, then reboot it."),
    (r"board voltage|\bvcc\b|servo voltage", "The flight controller's own supply voltage is out of range.",
     "Check the power module and its cable. USB power alone is often too weak."),
    (r"batt", "The battery is too low, or the battery monitor is not set up right.",
     "Fit a full battery and compare the shown voltage with a multimeter."),
    (r"\bgps\b|hdop|3d fix|position estimate|need position",
     "The GPS position is not good enough yet.",
     "Put the drone outdoors with a clear view of the sky and wait for a 3D fix and 10 or more satellites."),
    (r"\bekf|\bahrs\b", "The drone's position and attitude estimate is not settled.",
     "Keep the drone level and still for 30 s outdoors. If it stays, check compass and GPS."),
    (r"logging|sd card|no.*card", "The flight controller cannot write its log.",
     "Check that a working microSD card is in the flight controller, then reboot."),
    (r"\bleaning\b", "The drone is not level.", "Put the drone on level ground."),
    (r"motor.*(emergency|interlock)|interlock", "A transmitter switch is holding the motors stopped.",
     "Move the motor stop / interlock switch to its normal position."),
    (r"frame class|motors:", "The motor or frame settings are not valid.",
     "Check FRAME_CLASS, FRAME_TYPE and the motor outputs."),
    (r"check fs_thr_value", "The radio failsafe throttle value is not valid.",
     "Check FS_THR_VALUE: it must be below RC3_MIN and above the receiver's failsafe value."),
    (r"internal error", "The flight controller found an internal software error.",
     "Do not fly. Reboot it. If it comes back, save the log and ask for help."),
    (r"reboot", "The drone needs a restart before it can continue.", "Reboot the flight controller."),
)]


def explain_drone_text(raw: str):
    """(cause, what_to_do) for a message sent by ArduCopter, or None if we do not know it."""
    txt = re.sub(r"^\s*(pre-?arm|arm)\s*:\s*", "", raw or "", flags=re.I).strip()
    for pat, cause, fix in _DRONE_TEXTS:
        if txt and pat.search(txt):
            return cause, fix
    return None


def _base_code(why: str) -> str:
    w = (why or "").strip()
    return next((k for k in RESULT_MEANING if w == k or w.startswith(k)), w)


def is_reason_text(cmd_id: int, text: str) -> bool:
    """Could this drone message be the reason why cmd_id was refused?"""
    t = (text or "").lower().strip()
    if t.startswith(("arm:", "prearm:")):
        return cmd_id in (22, 209, 400, 401)
    if cmd_id == 176:
        return "mode" in t or "requires" in t
    return any(k in t for k in ("fail", "refus", "denied", "not ", "requires", "disarm", "safety"))


def explain_failure(cmd_id: int, why: str, drone_texts=(), label: str = "", rc=None) -> str:
    """Several lines: what happened, what the drone said, cause, and what to do."""
    code = _base_code(why)
    lines = [f"WHAT: {label or COMMAND_NAME.get(cmd_id, f'Command {cmd_id}')} did not work ({why}). "
             + RESULT_MEANING.get(code, "")]
    texts = list(dict.fromkeys(t for t in drone_texts if t))
    for t in texts[-4:]:
        lines.append(f"DRONE SAYS: {t}")
        known = explain_drone_text(t)
        m = re.search(r"\(RC(\d+)\)", t)
        if known:
            now = ""
            if m and rc and 0 < int(m.group(1)) <= len(rc) and rc[int(m.group(1)) - 1]:
                now = f" (RC{m.group(1)} is {rc[int(m.group(1)) - 1]} now; it may have moved since)"
            lines += [f"  CAUSE: {known[0]}{now}", f"  FIX: {known[1]}"]
        else:
            lines.append("  FIX: This message is not in our list. Correct what the drone names, then try again.")
    if texts:
        return "\n".join(lines).rstrip()
    if code in ("NO REPLY", "NO LINK", "SEND ERR"):
        lines.append(f"FIX: {LINK_FIX}")
    elif code not in ("CANCELLED", "IN_PROGRESS"):
        lines.append("DRONE SAYS: no reason was received.")
        if "DISARM" in label.upper():
            lines.append("The drone refuses DISARM while it thinks it is flying. Land first. "
                         "In an emergency the pilot uses the transmitter.")
        elif cmd_id in NO_REASON_HINT:
            lines.append(NO_REASON_HINT[cmd_id])
    return "\n".join(lines).rstrip()


CONTROL_WHY = {
    "NOT OURS": "the drone is in a mode this GCS did not command: the pilot or a failsafe has control",
    "NO LINK": "no fresh heartbeat came from the drone",
    "NO REPLY": "the drone did not answer",
    "CANCELLED": "another button or action cancelled it",
}


def control_why(why: str) -> str:
    return f"{why}: {CONTROL_WHY[why]}" if why in CONTROL_WHY else why


# ---------------------------------------------------------------- Parameters and mission upload
def explain_param_failure(msg: str) -> str:
    if msg.startswith("MISMATCH"):
        return ("The drone kept another value. Possible causes: the value is outside the allowed range, "
                "or it was rounded. The value read back is the one in use.")
    code = _base_code(msg)
    if code == "NO REPLY":
        return ("The drone did not confirm the write, so the value may or may not have changed. "
                "Read the parameters again before you rely on it. The parameter may also not exist in this firmware.")
    return f"{RESULT_MEANING[code]} FIX: {LINK_FIX}" if code in RESULT_MEANING else ""


_MISSION_RESULT = {
    1: ("ERROR", "general error"),
    2: ("UNSUPPORTED_FRAME", "the height reference (frame) is not supported"),
    3: ("UNSUPPORTED", "a command in the list is not supported by this firmware"),
    4: ("NO_SPACE", "too many items for the drone's memory"),
    5: ("INVALID", "an item has a value that is not valid"),
    13: ("INVALID_SEQUENCE", "items arrived in the wrong order, often because of a poor link: try again"),
    14: ("DENIED", "the drone does not accept uploads now, or not from this ground station"),
    15: ("OPERATION_CANCELLED", "the transfer was cancelled"),
}


def mission_result_text(code: int) -> str:
    if 6 <= int(code) <= 12:
        return f"code {code} INVALID_PARAM: value {int(code) - 5} of an item is not valid (5 = latitude, 6 = longitude, 7 = height)"
    name, meaning = _MISSION_RESULT.get(int(code), ("UNKNOWN", "not a known answer"))
    return f"code {code} {name}: {meaning}"


# ---------------------------------------------------------------- Connection
def explain_link(snap: dict) -> str:
    """Why a requested connection has no link. snap = SharedDroneHub.get_conn_snapshot()."""
    port = str(snap.get("port") or "")
    ident = snap.get("identity_error")
    if ident:
        low = ident.lower()
        if "duplicate" in low:
            fix = "Both connections reach a drone with the same ID. Give each drone its own SYSID_THISMAV (1 and 2)."
        elif "sysid" in low:
            fix = "Set SYSID_THISMAV to 1 or 2 on this drone, then reboot it."
        else:
            fix = "This GCS only works with ArduCopter. Check which device is on this port."
        return f"Data arrives, but the drone is not accepted: {ident}. FIX: {fix}"
    err = str(snap.get("last_open_error") or "")
    if err:
        low = err.lower()
        if "permission" in low:
            fix = "Your user may not open this port. Add it to the 'dialout' group, then log in again."
        elif "no such file" in low or "could not open port" in low and "busy" not in low:
            fix = "This port does not exist now. Check the USB cable, then press FIND DRONES."
        elif "busy" in low or "in use" in low or "lock" in low:
            fix = "Another program uses this port. Close Mission Planner, QGroundControl or a second GCS."
        elif "refused" in low:
            fix = "The other side is reachable but nothing listens on this port number."
        elif "unreachable" in low or "no route" in low or "timed out" in low:
            fix = "This address cannot be reached. Check the network cable, HM30 power and the IP address."
        else:
            fix = "Check the port name and the cable."
        return f"Cannot open {port}: {err}. FIX: {fix}"
    age = snap.get("last_rx_age_s")
    if age is None:
        if port.lower().startswith(("udpin", "udp:")):
            fix = "Nothing has been sent to this port. Check that the simulator or the forwarding program is running."
        elif port.lower().startswith(("udpout", "tcp")):
            fix = ("Check that the drone has power, and that the device at this address passes on flight data. "
                   "A device that answers a ping does not prove that flight data is on.")
        else:
            fix = "Check drone power, the cable and the baud rate (it must match the radio)."
        return f"{port} is open, but no data has ever arrived. FIX: {fix}"
    if age > 2.0:
        return (f"The link worked, but nothing has arrived for {age:.0f} s. FIX: Check drone power, distance, "
                "antennas and the forwarding program, if you use one.")
    return "Data arrives, but no heartbeat from a flight controller yet. Wait a few seconds."


# ---------------------------------------------------------------- Single Flight lock list
_PARAM_PAGE = "SERVICE > 2. Parameters & Backup"
_LOCK_HELP = (
    ("Identity error", "The drone's ID or firmware is not what this GCS expects.", "See the CONNECT page."),
    ("OLD or missing live data", "The GCS decides only from fresh values.",
     "Wait 10 s. If it stays, check the link quality on the CONNECT page."),
    ("Radio link stable", "A link without a break for 60 s is safer.", "Wait. Each short loss starts the count again."),
    ("Live RC channels", "The drone reports no valid transmitter signal.", "Switch on the pilot's transmitter."),
    ("Radio failsafe is active", "The drone has lost the pilot's transmitter.", "Switch on the transmitter and check its link."),
    ("Pilot stick test", "The pilot should prove today that all sticks work.",
     "While disarmed, move both sticks fully in all directions. The page sees it by itself."),
    ("Loiter switch test", "The pilot must be able to take control back.",
     "While disarmed, move the mode switch away from LOITER, wait 2 s, and back to LOITER. The page sees it by itself."),
    ("GPS fix", "GUIDED flight needs a good position.", "Wait outdoors with a clear view of the sky."),
    ("Satellites", "Too few satellites for a safe position.", "Wait outdoors with a clear view of the sky."),
    ("HDOP", "The GPS position can be wrong by several metres.", "Wait outdoors with a clear view of the sky."),
    ("Pre-arm result not reported", "The drone does not say whether its checks pass.",
     "Set ARMING_CHECK = 1 and wait for fresh data."),
    ("Battery", "The battery is not full enough for a flight.", "Fit a full battery."),
    ("BATTERY NOT FULL", "The voltage per cell is too low for a full battery.", "Fit a full battery."),
    ("BATTERY", "The battery voltage and the cell count do not fit together, or are missing.",
     "Check the cell count setting and the power module."),
    ("Fence is not enabled", "Without a fence the drone can fly away.", f"{_PARAM_PAGE}: FENCE_ENABLE = 1."),
    ("Radio failsafe is OFF", "The drone would not react if the transmitter is lost.", f"{_PARAM_PAGE}: FS_THR_ENABLE = 1."),
    ("Low battery failsafe is OFF", "The drone would not react to a low battery.", f"{_PARAM_PAGE}: BATT_FS_LOW_ACT = 2 (return home)."),
    ("All arming checks must be on", "Some of the drone's own safety checks are switched off.",
     f"{_PARAM_PAGE}: ARMING_CHECK = 1. New pre-arm messages may then appear: they are real."),
    ("Ground station failsafe is OFF", "If this GCS or its link stops, the drone would do nothing.",
     f"{_PARAM_PAGE}: FS_GCS_ENABLE = 1 (return home)."),
    ("SYSID_MYGCS", "The drone watches another ground station's heartbeat, so its failsafe would not protect this link.",
     f"{_PARAM_PAGE}: SYSID_MYGCS = 254. 255 is the usual ID of Mission Planner."),
    ("No full parameter backup", "A backup lets you undo changes and shows unexpected ones.",
     f"{_PARAM_PAGE}: press BACKUP NOW. Do this AFTER all parameter changes."),
    ("Parameters not compared", "The GCS is comparing the drone with the backup.", "Wait."),
    ("Parameters changed since", "These values are different from today's backup.",
     f"Check them on {_PARAM_PAGE}. If they are right, press BACKUP NOW there."),
)


def explain_lock_item(item: str, medium: str = "", port: str = "") -> tuple:
    """(why, what_to_do) for one line of evaluate_single_flight_lock()."""
    if item.startswith("Laptop is connected directly"):
        return ("USB to the flight controller is for the bench only: the cable would be pulled out at take-off.",
                "Unplug it. Connect through the HM30, or through the Jetson network bridge, on the CONNECT page.")
    if item.startswith("USB device is not known"):
        return ("The GCS cannot tell what is on this port, so it treats it as the flight controller.",
                "If it is the HM30 ground unit, press FIND DRONES and tick 'Confirm HM30' on the CONNECT page.")
    if item.startswith("HM30 radio not confirmed"):
        if medium == "network" and is_hm30_network_port(port):
            return (f"{port} is on the HM30 network, but nobody has confirmed that it goes through the HM30 radio.",
                    "If this address reaches the drone by HM30 radio, tick 'Confirm HM30' on the CONNECT page.")
        if medium == "network":
            return (f"{port} is not a fixed address on the HM30 network, so the GCS cannot tell how it reaches the drone.",
                    "Check the address. For the HM30 use udpout:192.168.144.x:PORT and tick 'Confirm HM30' on the CONNECT page.")
        return ("This connection is not confirmed as an HM30 radio.",
                "Connect through the HM30 ground unit and tick 'Confirm HM30' on the CONNECT page.")
    if item.startswith(("Pre-arm active", "Pre-arm message")):
        known = explain_drone_text(item.split(":", 1)[-1])
        return known or ("The drone's own check fails.", "Correct what the drone names. See the CHECK page.")
    if item.endswith("link not active"):
        return "No heartbeat from this drone.", "See the reason on the CONNECT page."
    if item.endswith("must be disconnected or disarmed"):
        return "Only one drone may be armed on this page.", "Select the other drone, then land or disarm it."
    if "is already IN THE AIR" in item:
        return "It is flying now.", "Use HOLD, LAND or RETURN HOME. ARM and TAKE OFF work again after it has landed."
    if item.startswith("Drone has not confirmed"):
        return ("The drone does not report that it has landed.",
                "Put it on level ground and wait 5 s. If it stays, check the live data and reboot the drone.")
    for start, why, fix in _LOCK_HELP:
        if item.startswith(start):
            return why, fix
    return "", ""


def format_lock_item(item: str, medium: str = "", port: str = "") -> str:
    why, fix = explain_lock_item(item, medium, port)
    return f"BLOCKED: {item}" + (f"\n   WHY: {why}" if why else "") + (f"\n   FIX: {fix}" if fix else "")


_ITEM_PAGE = (
    (("Identity", "OLD or missing", "Laptop is connected", "USB device is not known"), "CONNECT"),
    (("Live RC", "Radio failsafe is active"), "SERVICE > 1. Sensors"),
    (("Fence is not", "Radio failsafe is OFF", "Low battery failsafe", "All arming checks", "Ground station failsafe",
      "SYSID_MYGCS"), "SERVICE > 2. Parameters"),
    (("GPS fix", "Pre-arm"), "CHECK"),
    (("Drone has not confirmed",), "FLY"),
)


def lock_item_page(item: str) -> str:
    """Name of the page where a blocking line can be fixed."""
    if item.endswith("link not active"):
        return "CONNECT"
    if item.endswith("must be disconnected or disarmed"):
        return "THE OTHER DRONE"
    if "is already IN THE AIR" in item:
        return "FLY"
    return next((page for starts, page in _ITEM_PAGE if item.startswith(starts)), "CHECK")
