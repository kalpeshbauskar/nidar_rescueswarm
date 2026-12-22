"""Validate px4_params/phase1_safe.params against simulation/px4-runtime/etc/extras/parameters.json.xz."""

import json
import lzma
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent
PARAMS_FILE = REPO_ROOT / "px4_params" / "phase1_safe.params"
SCHEMA_FILE = REPO_ROOT / "simulation" / "px4-runtime" / "etc" / "extras" / "parameters.json.xz"


def _load_schema():
    with lzma.open(SCHEMA_FILE, "rt", encoding="utf-8") as f:
        data = json.load(f)
    return {p["name"]: p for p in data["parameters"]}


def _load_phase1_params():
    rows = []
    for lineno, raw in enumerate(PARAMS_FILE.read_text(encoding="utf-8").splitlines(), start=1):
        line = raw.strip()
        if not line or line.startswith("#"):
            continue
        parts = raw.split("\t")
        assert len(parts) == 5, f"Line {lineno} is not 5 tab-separated fields: {raw!r}"
        vid, cid, name, val_str, ptype = parts
        rows.append((lineno, int(vid), int(cid), name, val_str, int(ptype)))
    return rows


def test_phase1_params_all_valid_against_px4_schema():
    schema = _load_schema()
    rows = _load_phase1_params()
    assert len(rows) > 30, f"Expected >30 active params, got {len(rows)}"

    # Hardware-only parameters verified in PX4 hardware source (absent from SITL parameters.json.xz)
    hw_only_int32 = {
        "SER_TEL1_BAUD": {9600, 19200, 38400, 57600, 115200, 230400, 460800, 921600, 1000000, 1500000, 2000000, 3000000},
        "UXRCE_DDS_CFG": {0},
    }

    seen = set()
    forbidden_prefixes = ("MC_ROLL", "MC_PITCH", "MC_YAW", "CA_ROTOR")
    for lineno, vid, cid, name, val_str, ptype in rows:
        assert name not in seen, f"Duplicate param {name} at line {lineno}"
        seen.add(name)
        assert vid == 1 and cid == 1, f"Unexpected IDs on {name}: {vid}, {cid}"
        assert name != "MPC_THR_HOVER", "MPC_THR_HOVER must NOT be finalized in phase1_safe.params"
        assert not name.startswith(forbidden_prefixes), f"{name} must be tuned on aircraft, not finalized"

        if name in hw_only_int32:
            assert ptype == 6, f"{name}: expected Int32 (6), got {ptype}"
            assert int(val_str) in hw_only_int32[name], f"{name}={val_str} not in {sorted(hw_only_int32[name])}"
            continue

        assert name in schema, f"Parameter {name} not found in parameters.json.xz!"
        meta = schema[name]
        expected_type = meta["type"]
        if expected_type == "Int32":
            assert ptype == 6, f"{name}: expected Int32 (6), got {ptype}"
            val = int(val_str)
        elif expected_type == "Float":
            assert ptype == 9, f"{name}: expected Float (9), got {ptype}"
            val = float(val_str)
        else:
            raise AssertionError(f"Unhandled schema type {expected_type} for {name}")

        if meta.get("min") is not None:
            assert val >= meta["min"], f"{name}={val} < min {meta['min']}"
        if meta.get("max") is not None:
            assert val <= meta["max"], f"{name}={val} > max {meta['max']}"
        if meta.get("values") and name not in ("BAT1_N_CELLS",):
            allowed = {v["value"] for v in meta["values"]}
            assert val in allowed, f"{name}={val} not in allowed enum {sorted(allowed)}"
        elif meta.get("values") and name == "BAT1_N_CELLS":
            allowed = {v["value"] for v in meta["values"]}
            assert val in allowed, f"{name}={val} not in allowed enum {sorted(allowed)}"

    # Battery threshold ordering
    vals = {name: float(v) for _, _, _, name, v, _ in rows}
    assert vals["BAT_LOW_THR"] > vals["BAT_CRIT_THR"] > vals["BAT_EMERGEN_THR"]
    assert vals["RTL_RETURN_ALT"] >= 25.0
    assert vals["GF_MAX_VER_DIST"] > vals["RTL_RETURN_ALT"]
