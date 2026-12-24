#!/usr/bin/env python3
"""Realistic full-mission Monte Carlo simulator (Stage 1 Round 2).

Uses:
  - Real route planner (gcs.logic.make_dual_plans) on random fields
  - Real measured ArduCopter 4.4.4 SITL speeds (from irregular/drone{1,2}/mav.tlog):
      climb = 2.4 m/s, travel = 5.0 m/s, descend = 1.46 m/s, land = 0.50 m/s
  - 30 s launch gap, real drop order (nidar_core.order_targets)
  - Position error +-2.0 m, height error +-1.5 m per drone, speed diff up to 3.0 m/s
  - Identical random numbers for OLD vs NEW design comparison

Measures:
  (a) < 10 m horiz AND < 4.0 m vert (reported by cause)
  (b) <  5 m horiz AND < 2.5 m vert (MUST BE ZERO — stops & explains if non-zero!)
"""
import math
import os
import random
import sys

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, REPO_ROOT)
sys.path.insert(0, os.path.join(REPO_ROOT, "nidar_ardupilot"))

from gcs import logic
import nidar_core as nc

LAT0, LON0 = -35.3625433, 149.1652370

# Exact measured speeds from irregular/drone{1,2}/mav.tlog (ArduCopter 4.4.4 SITL)
CLIMB_MPS = 2.40
TRAVEL_MPS = 5.00
DESCEND_MPS = 1.46
LAND_MPS = 0.50
DT = 0.5


def build_mission_pool(num_fields=12, seed=101):
    """Build a pool of real planner-generated two-drone missions over random shapes."""
    rng = random.Random(seed)
    pool = []
    settings = logic.PlanSettings(alt1=25.0, alt2=30.0, speed=5.0, overlap=20.0, hfov=53.0, margin=5.0)
    for idx in range(num_fields):
        fr = nc.LocalFrame(LAT0, LON0)
        w = rng.uniform(160.0, 260.0)
        h = rng.uniform(160.0, 240.0)
        shape = rng.choice(["rect", "l_shape"])
        if shape == "rect":
            b_ne = [(0, 0), (0, w), (h, w), (h, 0)]
        else:
            b_ne = [(0, 0), (0, w), (h * 0.55, w), (h * 0.55, w * 0.52), (h, w * 0.52), (h, 0)]
        boundary = [fr.ll(*p) for p in b_ne]
        h1_ne = (rng.uniform(18.0, min(40.0, h * 0.3)), rng.uniform(18.0, min(45.0, w * 0.3)))
        h1 = fr.ll(*h1_ne)
        h2 = logic.second_launch_point(h1, 3.0, 90.0)
        try:
            res = logic.make_dual_plans(boundary, h1, settings, out_dir=None, home2=h2)
        except Exception:
            continue
        if res.get("blocked"):
            continue
        d1_wps = [fr.ne(*p) for p in res["infos"][1]["waypoints"]]
        d2_wps = [fr.ne(*p) for p in res["infos"][2]["waypoints"]]
        d1_ll = res["infos"][1]["waypoints"]
        d2_ll = res["infos"][2]["waypoints"]
        r2_ll = logic.suggest_d2_rally_point(
            boundary, h1, h2, alt_m=logic.D2_RALLY_ALT_M, margin_m=5.0,
            d1_waypoints=d1_ll, d2_waypoints=d2_ll,
        )
        if r2_ll is None:
            continue
        # Wait points >= 28 m from pad inside field
        def pick_wait(wps_ne, pad_ne):
            dx, dy = wps_ne[-1][0] - pad_ne[0], wps_ne[-1][1] - pad_ne[1]
            d = math.hypot(dx, dy) or 1.0
            cand = (pad_ne[0] + dx / d * 28.0, pad_ne[1] + dy / d * 28.0)
            if nc.inside(cand, b_ne) and nc.edge_dist(cand, b_ne) >= 5.0:
                return cand
            for deg in range(0, 360, 15):
                a = math.radians(deg)
                c = (pad_ne[0] + math.cos(a) * 28.0, pad_ne[1] + math.sin(a) * 28.0)
                if nc.inside(c, b_ne) and nc.edge_dist(c, b_ne) >= 5.0:
                    return c
            return pad_ne

        h2_ne = fr.ne(*h2)
        r2_ne = fr.ne(r2_ll[0], r2_ll[1])
        pool.append({
            "b_ne": b_ne,
            "h1": h1_ne,
            "h2": h2_ne,
            "r2": r2_ne,
            "d1_wps": d1_wps,
            "d2_wps": d2_wps,
            "w1": pick_wait(d1_wps, h1_ne),
            "w2": pick_wait(d2_wps, h2_ne),
        })
    assert len(pool) >= 4, f"Only {len(pool)} valid planned fields built"
    return pool


def _build_drone_legs(start_delay, pad, wps, drops, wait_pt, cruise_alt, spd, hold_s):
    """Build deterministic sequence of (kind, target_ne, target_alt, wait_s, phase_label)."""
    legs = [("ground", pad, 0.0, start_delay, "ground")]
    legs.append(("climb", pad, 10.0, 0.0, "takeoff"))
    for wp in wps:
        legs.append(("move", wp, cruise_alt, 0.0, "search"))
    for dp in drops:
        legs.append(("move", dp, cruise_alt, 0.0, "to_drop"))
        legs.append(("desc", dp, 8.0, 5.0, "drop"))
        legs.append(("climb", dp, cruise_alt, 0.0, "climb_after_drop"))
    legs.append(("move", wait_pt, cruise_alt, 0.0, "to_wait"))
    legs.append(("hold", wait_pt, cruise_alt, hold_s, "pad_wait"))
    legs.append(("move", pad, cruise_alt, 0.0, "to_pad"))
    legs.append(("land", pad, 0.0, 0.0, "landing"))
    return legs


def _advance_drone(st, dt, spd_mult=1.0, pad_clear_fn=None, is_d2=False, timeout_to_rally=False, rally_pt=None):
    if st["done"]:
        return
    if st["mode"] == "RTL":
        dest = st["rtl_dest"]
        rtl_alt = st["rtl_target_alt"]
        if st["phase"] == "rtl_climb":
            if st["z"] < rtl_alt - 0.05:
                st["z"] = min(rtl_alt, st["z"] + CLIMB_MPS * dt)
                return
            st["phase"] = "rtl_cruise"
        if st["phase"] == "rtl_cruise":
            dn, de = dest[0] - st["n"], dest[1] - st["e"]
            d = math.hypot(dn, de)
            step = TRAVEL_MPS * spd_mult * dt
            if d <= step:
                st["n"], st["e"] = dest
                st["phase"] = "rtl_loit"
            else:
                st["n"] += dn / d * step
                st["e"] += de / d * step
            return
        if st["phase"] == "rtl_loit":
            st["loit_rem"] -= dt
            if st["loit_rem"] <= 0:
                st["phase"] = "rtl_land"
            return
        # rtl_land
        v_dn = DESCEND_MPS if st["z"] > 10.0 else LAND_MPS
        st["z"] = max(0.0, st["z"] - v_dn * dt)
        if st["z"] <= 0.0:
            st["done"] = True
            st["phase"] = "landed"
        return

    if st["mode"] == "LAND":
        v_dn = DESCEND_MPS if st["z"] > 10.0 else LAND_MPS
        st["z"] = max(0.0, st["z"] - v_dn * dt)
        if st["z"] <= 0.0:
            st["done"] = True
            st["phase"] = "landed"
        return

    # Normal AUTO mission legs
    if st["leg_i"] >= len(st["legs"]):
        st["done"] = True
        st["phase"] = "landed"
        return
    kind, tgt, talt, wait_s, label = st["legs"][st["leg_i"]]
    st["phase"] = label
    if kind == "ground":
        st["wait_rem"] -= dt
        if st["wait_rem"] <= 0:
            st["leg_i"] += 1
            if st["leg_i"] < len(st["legs"]):
                st["wait_rem"] = st["legs"][st["leg_i"]][3]
    elif kind == "climb":
        st["z"] = min(talt, st["z"] + CLIMB_MPS * dt)
        if st["z"] >= talt - 0.05:
            st["leg_i"] += 1
            if st["leg_i"] < len(st["legs"]):
                st["wait_rem"] = st["legs"][st["leg_i"]][3]
    elif kind == "move":
        dn, de = tgt[0] - st["n"], tgt[1] - st["e"]
        d = math.hypot(dn, de)
        step = TRAVEL_MPS * spd_mult * dt
        if st["z"] < talt:
            st["z"] = min(talt, st["z"] + CLIMB_MPS * dt)
        if d <= step:
            st["n"], st["e"] = tgt
            st["leg_i"] += 1
            if st["leg_i"] < len(st["legs"]):
                st["wait_rem"] = st["legs"][st["leg_i"]][3]
        else:
            st["n"] += dn / d * step
            st["e"] += de / d * step
    elif kind == "desc":
        if st["z"] > talt + 0.05:
            st["z"] = max(talt, st["z"] - DESCEND_MPS * dt)
        else:
            st["wait_rem"] -= dt
            if st["wait_rem"] <= 0:
                st["leg_i"] += 1
                if st["leg_i"] < len(st["legs"]):
                    st["wait_rem"] = st["legs"][st["leg_i"]][3]
    elif kind == "hold":
        if pad_clear_fn is not None and pad_clear_fn():
            st["leg_i"] += 1
            if st["leg_i"] < len(st["legs"]):
                st["wait_rem"] = st["legs"][st["leg_i"]][3]
            return
        st["wait_rem"] -= dt
        if st["wait_rem"] <= 0:
            if is_d2 and timeout_to_rally and rally_pt is not None:
                # D2 timeout -> RTL to rally!
                st["mode"] = "RTL"
                st["rtl_dest"] = rally_pt
                st["rtl_target_alt"] = max(st["z"], 20.0)
                st["loit_rem"] = 60.0
                st["phase"] = "rtl_climb"
            else:
                st["leg_i"] += 1
                if st["leg_i"] < len(st["legs"]):
                    st["wait_rem"] = st["legs"][st["leg_i"]][3]
    elif kind == "land":
        v_dn = DESCEND_MPS if st["z"] > 10.0 else LAND_MPS
        st["z"] = max(0.0, st["z"] - v_dn * dt)
        if st["z"] <= 0.0:
            st["done"] = True
            st["phase"] = "landed"


def run_one_mission(field, rng, design, abort_at=None, link_loss_at=None):
    """design: 'OLD' or 'NEW'. Uses identical RNG draws supplied by caller."""
    # Random survivors in each drone's half (near its search waypoints)
    k1 = rng.randint(0, 5)
    k2 = rng.randint(0, 5)
    d1_raw = [dict(n=p[0], e=p[1]) for p in rng.choices(field["d1_wps"], k=k1)]
    d2_raw = [dict(n=p[0], e=p[1]) for p in rng.choices(field["d2_wps"], k=k2)]
    d1_drops = [(q["n"], q["e"]) for q in nc.order_targets(field["d1_wps"][-1], d1_raw)] if d1_raw else []
    d2_drops = [(q["n"], q["e"]) for q in nc.order_targets(field["d2_wps"][-1], d2_raw)] if d2_raw else []

    # Speed diff up to 3.0 m/s around 5.0 m/s
    dv = rng.uniform(0.0, 3.0)
    if rng.random() < 0.5:
        s1_mult, s2_mult = 1.0, max(0.4, (5.0 + rng.choice([-1, 1]) * dv) / 5.0)
    else:
        s2_mult, s1_mult = 1.0, max(0.4, (5.0 + rng.choice([-1, 1]) * dv) / 5.0)

    pe1 = (rng.uniform(-2.0, 2.0), rng.uniform(-2.0, 2.0))
    pe2 = (rng.uniform(-2.0, 2.0), rng.uniform(-2.0, 2.0))
    ze1 = rng.uniform(-1.5, 1.5)
    ze2 = rng.uniform(-1.5, 1.5)

    hold_s = 0.0 if design == "OLD" else 120.0
    st1 = {
        "n": field["h1"][0], "e": field["h1"][1], "z": 0.0, "mode": "AUTO", "leg_i": 0,
        "legs": _build_drone_legs(0.0, field["h1"], field["d1_wps"], d1_drops, field["w1"], 25.0, 5.0, hold_s),
        "wait_rem": 0.0, "done": False, "phase": "ground",
        "rtl_dest": field["h1"], "rtl_target_alt": 25.0 if design == "OLD" else 15.0,
        "loit_rem": 5.0,
    }
    st2 = {
        "n": field["h2"][0], "e": field["h2"][1], "z": 0.0, "mode": "AUTO", "leg_i": 0,
        "legs": _build_drone_legs(30.0, field["h2"], field["d2_wps"], d2_drops, field["w2"], 30.0, 5.0, hold_s),
        "wait_rem": 30.0, "done": False, "phase": "ground",
        "rtl_dest": field["h2"] if design == "OLD" else field["r2"],
        "rtl_target_alt": 30.0 if design == "OLD" else 20.0,
        "loit_rem": 5.0 if design == "OLD" else 60.0,
    }

    aborted = False
    hit_a = False
    hit_b = False
    min_3d = float("inf")
    worst_rec = None
    cause_a = None

    for step_i in range(int(1400 / DT)):
        t = step_i * DT
        link1_ok = not (link_loss_at is not None and link_loss_at[0] is not None and t >= link_loss_at[0])
        link2_ok = not (link_loss_at is not None and link_loss_at[1] is not None and t >= link_loss_at[1])

        if abort_at is not None and (not aborted) and t >= abort_at:
            aborted = True
            if st1["z"] > 0.2 and not st1["done"]:
                st1["mode"] = "RTL"
                st1["rtl_target_alt"] = max(st1["z"], 25.0 if design == "OLD" else 15.0)
                st1["phase"] = "rtl_climb"
            if st2["z"] > 0.2 and not st2["done"]:
                d2_dist_pad = math.hypot(st2["n"] - field["h2"][0], st2["e"] - field["h2"][1])
                if design == "NEW" and link2_ok and st2["z"] <= 15.0 and d2_dist_pad <= 10.0:
                    # Decision 2: send LAND to D2 when <=15 m & <=10 m from pad!
                    st2["mode"] = "LAND"
                    st2["phase"] = "land_abort"
                else:
                    st2["mode"] = "RTL"
                    st2["rtl_target_alt"] = max(st2["z"], 30.0 if design == "OLD" else 20.0)
                    st2["phase"] = "rtl_climb"

        def d1_clear():
            if design == "OLD":
                return True
            if not link1_ok or not link2_ok:
                return False
            return st2["done"] or (st2["mode"] == "AUTO" and st2["phase"] in (
                "ground", "takeoff", "search", "to_drop", "drop", "climb_after_drop", "to_wait", "pad_wait"
            )) or (st2["mode"] == "RTL" and st2["z"] >= 18.0)

        def d2_clear():
            if design == "OLD":
                return True
            if not link1_ok or not link2_ok:
                return False
            # Decision 1: D2 gets PAD_CLEAR ONLY after D1 is DISARMED!
            return st1["done"]

        _advance_drone(st1, DT, s1_mult, pad_clear_fn=d1_clear, is_d2=False)
        _advance_drone(st2, DT, s2_mult, pad_clear_fn=d2_clear, is_d2=True,
                       timeout_to_rally=(design == "NEW"), rally_pt=field["r2"])

        if st1["z"] > 0.5 and st2["z"] > 0.5 and (not st1["done"]) and (not st2["done"]):
            dh = math.hypot((st1["n"] + pe1[0]) - (st2["n"] + pe2[0]),
                            (st1["e"] + pe1[1]) - (st2["e"] + pe2[1]))
            dv_z = abs((st1["z"] + ze1) - (st2["z"] + ze2))
            d3 = math.hypot(dh, dv_z)
            if d3 < min_3d:
                min_3d = d3
                worst_rec = (d3, dh, dv_z, t, st1["phase"], st2["phase"],
                             (round(st1["n"], 1), round(st1["e"], 1), round(st1["z"], 1)),
                             (round(st2["n"], 1), round(st2["e"], 1), round(st2["z"], 1)),
                             f"{st1['phase']}+{st2['phase']}")
            if dh < 10.0 and dv_z < 4.0:
                hit_a = True
                if cause_a is None:
                    cause_a = f"{st1['phase']}+{st2['phase']}"
            if dh < 5.0 and dv_z < 2.5:
                hit_b = True
        if st1["done"] and st2["done"]:
            break

    return {"hit_a": hit_a, "hit_b": hit_b, "cause_a": cause_a, "worst": worst_rec}


def run_suite(label, pool, count, mode, seed=777):
    print(f"\n==================== {label} ({count} missions) ====================", flush=True)
    for design in ("OLD", "NEW"):
        rng = random.Random(seed)
        cnt_a = cnt_b = 0
        causes = {}
        worsts = []
        for _ in range(count):
            field = rng.choice(pool)
            abort_at = rng.uniform(5.0, 420.0) if mode == "abort" else None
            ll = (rng.uniform(20.0, 380.0), rng.uniform(20.0, 380.0)) if mode == "link_loss" else None
            res = run_one_mission(field, rng, design, abort_at=abort_at, link_loss_at=ll)
            if res["hit_a"]:
                cnt_a += 1
                causes[res["cause_a"]] = causes.get(res["cause_a"], 0) + 1
            if res["hit_b"]:
                cnt_b += 1
            if res["worst"] is not None:
                worsts.append(res["worst"])
        worsts.sort(key=lambda r: r[0])
        top_causes = sorted(causes.items(), key=lambda kv: -kv[1])[:6]
        print(f"  [{design}] (a) <10mH & <4mV = {cnt_a}/{count} | (b) <5mH & <2.5mV = {cnt_b}/{count} "
              f"-> {'PASS' if cnt_b == 0 else 'FAIL'}", flush=True)
        if top_causes:
            print("        causes (a):", ", ".join(f"{k}:{v}" for k, v in top_causes), flush=True)
        for i, w in enumerate(worsts[:5], 1):
            print(f"        #{i} min3D={w[0]:.2f}m (H={w[1]:.2f}m, V={w[2]:.2f}m) "
                  f"t={w[3]:.1f}s D1={w[6]}[{w[4]}] D2={w[7]}[{w[5]}]", flush=True)


def main():
    pool = build_mission_pool(num_fields=12, seed=101)
    print(f"Built {len(pool)} real-planner fields (measured SITL speeds: "
          f"climb={CLIMB_MPS}, travel={TRAVEL_MPS}, desc={DESCEND_MPS}, land={LAND_MPS} m/s)")
    run_suite("ABORT AT RANDOM MOMENT", pool, 2000, "abort", seed=2026)
    run_suite("NORMAL MISSION (NO ABORT)", pool, 2000, "normal", seed=2027)
    run_suite("LINK LOST AT RANDOM MOMENT", pool, 500, "link_loss", seed=2028)


if __name__ == "__main__":
    main()
