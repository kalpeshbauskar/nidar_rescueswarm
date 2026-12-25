"""Reads the motor tables out of the ArduCopter source, so that a test can compare them with gcs/motor_frames.py."""
import math
import os
import re

SRC = os.path.join(os.environ.get("ARDUPILOT_DIR") or os.path.expanduser("~/ardupilot"),
                   "libraries", "AP_Motors")
FUNC = {"quad": 1, "hexa": 2, "octa": 3, "octaquad": 4, "y6": 5, "dodecahexa": 12, "deca": 14}


def parse() -> dict:
    """{(frame class, frame type or None = any other type): [(angle, direction, test order), ... in motor number order]}"""
    with open(os.path.join(SRC, "AP_Motors_Class.h"), encoding="utf-8") as f:
        types = {n: int(v) for n, v in re.findall(r"(MOTOR_FRAME_TYPE_\w+) = (\d+)", f.read())}
    with open(os.path.join(SRC, "AP_MotorsMatrix.cpp"), encoding="utf-8") as f:
        src = re.sub(r"//[^\n]*", "", re.sub(r"/\*.*?\*/", "", f.read(), flags=re.S))
    src = re.sub(r"#if APM_BUILD_TYPE\(APM_BUILD_ArduPlane\).*?#endif", "", src, flags=re.S)

    def turn(txt):
        if "FACTOR" in txt:
            return "CCW" if "CCW" in txt else "CW"
        v = float(txt.strip().rstrip("f"))
        return "CCW" if v > 0 else "CW" if v < 0 else ""
    out = {}
    for name, cls in FUNC.items():
        body = re.search(r"bool AP_MotorsMatrix::setup_%s_matrix\(.*?\n}" % name, src, re.S).group(0)
        for labels, block in re.findall(r"((?:(?:case \w+|default):\s*)+)(.*?)break;", body, re.S):
            rows = []
            raw = "MotorDefRaw" in block
            for ent in re.findall(r"\{([^{}]*,[^{}]*)\}", block):
                c = [x.strip() for x in ent.split(",") if x.strip()]
                if raw:
                    roll, pitch = float(c[0].rstrip("f")), float(c[1].rstrip("f"))
                    rows.append((abs(a) if abs(a := round(math.degrees(math.atan2(-roll, pitch)), 1)) == 180 else a, turn(c[2]), int(c[3])))
                else:
                    rows.append((float(c[0].rstrip("f")), turn(c[1]), int(c[2])))
            for _n, _roll, pitch, yaw, order in re.findall(
                    r"add_motor\(AP_MOTORS_MOT_(\d), ([-\d]+), ([-\d]+), (\w+), (\d)\)", block):
                rows.append((float(pitch), turn(yaw), int(order)))
            if rows:
                for lab in re.findall(r"case (\w+)|(default)", labels):
                    out[(cls, types[lab[0]] if lab[0] else None)] = rows
    return out
