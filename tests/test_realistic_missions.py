#!/usr/bin/env python3
"""Realistic full-mission Monte Carlo simulator (Stage 1 Round 3).

Uses exact settings from tools/field_test_setup.sh:
  D1: search=25 m, RTL_ALT=15 m, RTL_LOIT_TIME=35 s
  D2: search=32 m, RTL_ALT=20 m, RTL_LOIT_TIME=5 s (also tested vs 60 s!)
  Launch gap: D2 launches ONLY when >=30 s elapsed, D1 in AUTO, alt 25+-2 m, >=60 m from BOTH pads
  Pad wait points: pre-planned W1/W2 >=25 m from pads, >=25 m apart, W2 >=20 m from D1's way home
  ABORT: cancels D2 ground wait; D2 <=15 m & <=10 m from pad gets LAND; D1 gets RTL; D1 always lands first

Groups:
  - 2,000 ABORT at random moment
  - 2,000 normal (no ABORT)
  -   500 lost link at random moment
  - 5,000 ABORT only in first 120 s after first take-off
  - 5,000 ABORT only from first drone's last kit until last landing
  - 3 x 1,500 with KIT SHARING (--share-kits): normal, ABORT and lost link at a random moment while helping
"""
import math
import os
import random
import sys

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, REPO_ROOT)
sys.path.insert(0, os.path.join(REPO_ROOT, "nidar_ardupilot"))

from gcs import kit_share, logic
import nidar_core as nc

LAT0, LON0 = -35.3625433, 149.1652370

# Exact measured speeds from irregular/drone{1,2}/mav.tlog (ArduCopter 4.4.4 SITL)
CLIMB_MPS = 2.40
TRAVEL_MPS = 5.00
DESCEND_MPS = 1.46
LAND_MPS = 0.50
DT = 0.5


def build_mission_pool(num_fields=12, seed=101, d2_alt=32.0):
    rng = random.Random(seed)
    pool = []
    settings = logic.PlanSettings(alt1=25.0, alt2=d2_alt, speed=5.0, overlap=20.0, hfov=53.0, margin=5.0)
    for _ in range(num_fields):
        fr = nc.LocalFrame(LAT0, LON0)
        w = rng.uniform(160.0, 260.0)
        h = rng.uniform(160.0, 240.0)
        shape = rng.choice(["rect", "l_shape"])
        b_ne = ([(0, 0), (0, w), (h, w), (h, 0)] if shape == "rect"
                else [(0, 0), (0, w), (h * 0.55, w), (h * 0.55, w * 0.52), (h, w * 0.52), (h, 0)])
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
        d1_ll = res["infos"][1]["waypoints"]
        d2_ll = res["infos"][2]["waypoints"]
        d1_area = res.get("d1_area_ll")
        d2_area = res.get("d2_area_ll")
        r2_ll = logic.suggest_d2_rally_point(
            boundary, h1, h2, alt_m=logic.D2_RALLY_ALT_M, margin_m=5.0,
            d1_waypoints=d1_ll, d2_waypoints=d2_ll, d2_area=d2_area,
        )
        wp_pair, wp_ok, _ = logic.suggest_pad_wait_points(
            boundary, h1, h2, d1_waypoints=d1_ll, d2_waypoints=d2_ll, margin_m=5.0,
            d1_area=d1_area, d2_area=d2_area,
        )
        if r2_ll is None or not wp_ok:
            continue
        pool.append({
            "b_ne": b_ne,
            "h1": h1_ne,
            "h2": fr.ne(*h2),
            "r2": fr.ne(r2_ll[0], r2_ll[1]),
            "d1_wps": [fr.ne(*p) for p in d1_ll],
            "d2_wps": [fr.ne(*p) for p in d2_ll],
            "w1": fr.ne(*wp_pair[1]),
            "w2": fr.ne(*wp_pair[2]),
            "swapped": bool(res.get("swapped_halves")),
            "swap_cost_min": float(res.get("swap_time_cost_min", 0.0)),
        })
    swapped = [f["swap_cost_min"] for f in pool if f["swapped"]]
    print(f"Pool built: {len(pool)}/{num_fields} valid whole-area fields "
          f"(swapped={len(swapped)}, mean swap cost={sum(swapped)/len(swapped):+.2f} min)"
          if swapped else f"Pool built: {len(pool)}/{num_fields} valid whole-area fields (swapped=0)",
          flush=True)
    assert len(pool) >= 4, f"Only {len(pool)} valid planned fields built"
    return pool


def _build_drone_legs(start_delay, pad, wps, drops, wait_pt, cruise_alt, hold_s):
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


def _advance(st, dt, spd_mult, pad_clear_fn, is_d2=False, timeout_to_rally=False, rally_pt=None,
             d2_loit_s=5.0, hold_until_gate_fn=None):
    if st["done"]:
        return
    if st["mode"] == "RTL":
        dest, rtl_alt = st["rtl_dest"], st["rtl_target_alt"]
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
        v_dn = DESCEND_MPS if st["z"] > 10.0 else LAND_MPS
        st["z"] = max(0.0, st["z"] - v_dn * dt)
        if st["z"] <= 0.0:
            st["done"] = True; st["phase"] = "landed"
        return

    if st["mode"] == "LAND":
        v_dn = DESCEND_MPS if st["z"] > 10.0 else LAND_MPS
        st["z"] = max(0.0, st["z"] - v_dn * dt)
        if st["z"] <= 0.0:
            st["done"] = True; st["phase"] = "landed"
        return

    if st["leg_i"] >= len(st["legs"]):
        st["done"] = True; st["phase"] = "landed"
        return
    kind, tgt, talt, wait_s, label = st["legs"][st["leg_i"]]
    st["phase"] = label
    if kind == "ground":
        st["wait_rem"] -= dt
        if st["wait_rem"] <= 0:
            if hold_until_gate_fn is not None:
                ok, give_up = hold_until_gate_fn()
                if give_up:
                    st["done"] = True; st["phase"] = "cancelled"
                    return
                if not ok:
                    return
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
            st["n"] += dn / d * step; st["e"] += de / d * step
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
        if pad_clear_fn():
            st["leg_i"] += 1
            if st["leg_i"] < len(st["legs"]):
                st["wait_rem"] = st["legs"][st["leg_i"]][3]
            return
        st["wait_rem"] -= dt
        if st["wait_rem"] <= 0:
            if is_d2 and timeout_to_rally and rally_pt is not None:
                st["mode"] = "RTL"; st["rtl_dest"] = rally_pt
                st["rtl_target_alt"] = max(st["z"], 20.0)
                st["loit_rem"] = d2_loit_s; st["phase"] = "rtl_climb"
            else:
                st["leg_i"] += 1
                if st["leg_i"] < len(st["legs"]):
                    st["wait_rem"] = st["legs"][st["leg_i"]][3]
    elif kind == "land":
        v_dn = DESCEND_MPS if st["z"] > 10.0 else LAND_MPS
        st["z"] = max(0.0, st["z"] - v_dn * dt)
        if st["z"] <= 0.0:
            st["done"] = True; st["phase"] = "landed"


def run_mission(field, rng, abort_at=None, link_loss_at=None, d2_loit_s=5.0, d1_loit_s=35.0):
    k1, k2 = rng.randint(0, 5), rng.randint(0, 5)
    d1_raw = [dict(n=p[0], e=p[1]) for p in rng.choices(field["d1_wps"], k=k1)]
    d2_raw = [dict(n=p[0], e=p[1]) for p in rng.choices(field["d2_wps"], k=k2)]
    d1_drops = [(q["n"], q["e"]) for q in nc.order_targets(field["d1_wps"][-1], d1_raw)] if d1_raw else []
    d2_drops = [(q["n"], q["e"]) for q in nc.order_targets(field["d2_wps"][-1], d2_raw)] if d2_raw else []

    dv = rng.uniform(0.0, 3.0)
    if rng.random() < 0.5:
        s1_mult, s2_mult = 1.0, max(0.4, (5.0 + rng.choice([-1, 1]) * dv) / 5.0)
    else:
        s2_mult, s1_mult = 1.0, max(0.4, (5.0 + rng.choice([-1, 1]) * dv) / 5.0)

    pe1 = (rng.uniform(-2.0, 2.0), rng.uniform(-2.0, 2.0))
    pe2 = (rng.uniform(-2.0, 2.0), rng.uniform(-2.0, 2.0))
    ze1, ze2 = rng.uniform(-1.5, 1.5), rng.uniform(-1.5, 1.5)

    st1 = {
        "n": field["h1"][0], "e": field["h1"][1], "z": 0.0, "mode": "AUTO", "leg_i": 0,
        "legs": _build_drone_legs(0.0, field["h1"], field["d1_wps"], d1_drops, field["w1"], 25.0, 120.0),
        "wait_rem": 0.0, "done": False, "phase": "ground",
        "rtl_dest": field["h1"], "rtl_target_alt": 15.0, "loit_rem": d1_loit_s,
    }
    st2 = {
        "n": field["h2"][0], "e": field["h2"][1], "z": 0.0, "mode": "AUTO", "leg_i": 0,
        "legs": _build_drone_legs(30.0, field["h2"], field["d2_wps"], d2_drops, field["w2"], 32.0, 120.0),
        "wait_rem": 30.0, "done": False, "phase": "ground",
        "rtl_dest": field["r2"], "rtl_target_alt": 20.0, "loit_rem": d2_loit_s,
    }

    aborted = hit_a = hit_b = False
    cause_a = cause_b = None
    min_3d = float("inf")
    worst = None
    # Track first drone's last kit time for targeted endgame test
    last_kit_t = None

    for step_i in range(int(1400 / DT)):
        t = step_i * DT
        link1_ok = not (link_loss_at and link_loss_at[0] is not None and t >= link_loss_at[0])
        link2_ok = not (link_loss_at and link_loss_at[1] is not None and t >= link_loss_at[1])

        if abort_at is not None and (not aborted) and t >= abort_at:
            aborted = True
            if st1["z"] > 0.2 and not st1["done"]:
                st1["mode"] = "RTL"; st1["rtl_target_alt"] = max(st1["z"], 15.0); st1["phase"] = "rtl_climb"
            if st2["phase"] == "ground":
                # Item 1: ABORT cancels D2 ground wait (disarms if armed on ground)
                st2["done"] = True; st2["phase"] = "cancelled"
            elif st2["z"] > 0.2 and not st2["done"]:
                d2_dp = math.hypot(st2["n"] - field["h2"][0], st2["e"] - field["h2"][1])
                if link2_ok and st2["z"] <= 15.0 and d2_dp <= 10.0:
                    st2["mode"] = "LAND"; st2["phase"] = "land_abort"
                else:
                    st2["mode"] = "RTL"; st2["rtl_target_alt"] = max(st2["z"], 20.0); st2["phase"] = "rtl_climb"

        def d2_gate():
            if aborted:
                return False, True
            if t >= 90.0:
                return False, True
            if not (link1_ok and link2_ok):
                return False, False
            d_p1 = math.hypot(st1["n"] - field["h1"][0], st1["e"] - field["h1"][1])
            d_p2 = math.hypot(st1["n"] - field["h2"][0], st1["e"] - field["h2"][1])
            ok = (st1["mode"] == "AUTO" and abs(st1["z"] - 25.0) <= 2.0 and min(d_p1, d_p2) >= 60.0)
            return ok, False

        def d1_clear():
            if not (link1_ok and link2_ok):
                return False
            if st2["done"]:
                return True
            # Round 4 Item 2: D1 gets PAD_CLEAR for W1 -> H1 ONLY when D2 is not
            # descending, dropping, or climbing within 20 m of the W1 -> H1 line.
            if st2["mode"] == "AUTO":
                if st2["phase"] in ("ground", "takeoff", "search", "to_wait", "pad_wait"):
                    return True
                if st2["phase"] in ("to_drop", "drop", "climb_after_drop"):
                    if st2["phase"] == "to_drop" and st2["z"] >= 30.0:
                        return True
                    d_line = nc.seg_dist((st2["n"], st2["e"]), field["w1"], field["h1"])
                    return d_line >= logic.MIN_RALLY_PAD_DIST_M
                return False
            if st2["mode"] == "RTL" and st2["z"] >= 18.0:
                if st2["z"] < 30.0:
                    d_line = nc.seg_dist((st2["n"], st2["e"]), field["w1"], field["h1"])
                    return d_line >= logic.MIN_RALLY_PAD_DIST_M
                return True
            return False

        def d2_clear():
            if not (link1_ok and link2_ok):
                return False
            return st1["done"]

        _advance(st1, DT, s1_mult, d1_clear, is_d2=False)
        _advance(st2, DT, s2_mult, d2_clear, is_d2=True, timeout_to_rally=True,
                 rally_pt=field["r2"], d2_loit_s=d2_loit_s, hold_until_gate_fn=d2_gate)

        if last_kit_t is None and (st1["phase"] in ("to_wait", "pad_wait") or st2["phase"] in ("to_wait", "pad_wait")):
            last_kit_t = t

        if st1["z"] > 0.5 and st2["z"] > 0.5 and (not st1["done"]) and (not st2["done"]):
            dh = math.hypot((st1["n"] + pe1[0]) - (st2["n"] + pe2[0]),
                            (st1["e"] + pe1[1]) - (st2["e"] + pe2[1]))
            dz = abs((st1["z"] + ze1) - (st2["z"] + ze2))
            d3 = math.hypot(dh, dz)
            if d3 < min_3d:
                min_3d = d3
                worst = (d3, dh, dz, t, st1["phase"], st2["phase"],
                         (round(st1["n"], 1), round(st1["e"], 1), round(st1["z"], 1)),
                         (round(st2["n"], 1), round(st2["e"], 1), round(st2["z"], 1)))
            if dh < 10.0 and dz < 4.0:
                hit_a = True
                if cause_a is None:
                    cause_a = f"{st1['phase']}+{st2['phase']}"
            if dh < 5.0 and dz < 2.5:
                hit_b = True
                if cause_b is None:
                    cause_b = f"{st1['phase']}+{st2['phase']}"
        if st1["done"] and st2["done"]:
            break

    return {"hit_a": hit_a, "hit_b": hit_b, "cause_a": cause_a, "cause_b": cause_b,
            "worst": worst, "last_kit_t": last_kit_t}


def run_group(label, pool, count, mode, seed, d2_loit_s=5.0):
    rng = random.Random(seed)
    ca = cb = 0
    causes_a, causes_b = {}, {}
    worsts = []
    for _ in range(count):
        field = rng.choice(pool)
        if mode == "abort_all":
            abort_at = rng.uniform(5.0, 420.0); ll = None
        elif mode == "abort_first120":
            abort_at = rng.uniform(1.0, 120.0); ll = None
        elif mode == "abort_endgame":
            # Measure nominal first drone's last-kit time using identical seed slice
            probe = run_mission(field, random.Random(rng.randint(0, 10**9)), d2_loit_s=d2_loit_s)
            t0 = probe["last_kit_t"] or 250.0
            abort_at = rng.uniform(t0, t0 + 240.0); ll = None
        elif mode == "link_loss":
            abort_at = None; ll = (rng.uniform(20.0, 380.0), rng.uniform(20.0, 380.0))
        else:
            abort_at = None; ll = None
        res = run_mission(field, rng, abort_at=abort_at, link_loss_at=ll, d2_loit_s=d2_loit_s)
        if res["hit_a"]:
            ca += 1; causes_a[res["cause_a"]] = causes_a.get(res["cause_a"], 0) + 1
        if res["hit_b"]:
            cb += 1; causes_b[res["cause_b"]] = causes_b.get(res["cause_b"], 0) + 1
        if res["worst"]:
            worsts.append(res["worst"])
    worsts.sort(key=lambda r: r[0])
    print(f"\n=== {label} ({count} missions, D2 loit={d2_loit_s:.0f}s) ===", flush=True)
    print(f"  (a) <10mH & <4mV = {ca}/{count} | (b) <5mH & <2.5mV = {cb}/{count} -> {'PASS' if cb == 0 else 'FAIL'}", flush=True)
    if causes_a:
        print("  causes (a):", ", ".join(f"{k}:{v}" for k, v in sorted(causes_a.items(), key=lambda kv: -kv[1])[:6]), flush=True)
    if causes_b:
        print("  causes (b):", ", ".join(f"{k}:{v}" for k, v in sorted(causes_b.items(), key=lambda kv: -kv[1])[:6]), flush=True)
    for i, w in enumerate(worsts[:5], 1):
        print(f"  #{i} min3D={w[0]:.2f}m (H={w[1]:.2f}m, V={w[2]:.2f}m) t={w[3]:.1f}s "
              f"D1={w[6]}[{w[4]}] D2={w[7]}[{w[5]}]", flush=True)
    return cb


def run_shared(field, rng, mode):
    """One mission with kit sharing: 6-9 people on one side, 0-4 on the other. The people that may be served come
    from gcs.kit_share itself. mode: normal, abort or link_loss at a random moment after "go"."""
    helper = rng.choice([1, 2])
    wps = {1: field["d1_wps"], 2: field["d2_wps"]}

    def spot(d):
        a, b = rng.choice(list(zip(wps[d], wps[d][1:])))
        u = rng.random()
        return (a[0] + u * (b[0] - a[0]), a[1] + u * (b[1] - a[1]))

    finder, own = 3 - helper, rng.randint(0, 4)
    home, wait = field[f"h{helper}"], field[f"w{helper}"]
    extras = []
    for p in [spot(finder) for _ in range(rng.randint(1, 4))][:5 - own]:
        if kit_share.way_ok(wait, home, extras + [p], rally=field["r2"], d1_helps=helper == 1,
                            waiting=field["w2"] if helper == 1 else None):
            extras.append(p)
    if not extras:
        return None
    drops = {helper: [spot(helper) for _ in range(own)], finder: [spot(finder) for _ in range(5)]}
    pe = {d: (rng.uniform(-2, 2), rng.uniform(-2, 2), rng.uniform(-1.5, 1.5)) for d in (1, 2)}
    alt = {1: 25.0, 2: 32.0}
    st = {d: {"n": field[f"h{d}"][0], "e": field[f"h{d}"][1], "z": 0.0, "mode": "AUTO", "leg_i": 0,
              "legs": _build_drone_legs(0.0 if d == 1 else 45.0, field[f"h{d}"], wps[d], drops[d], field[f"w{d}"], alt[d], 120.0),
              "wait_rem": 0.0 if d == 1 else 45.0, "done": False, "phase": "ground",
              "rtl_dest": field["h1"] if d == 1 else field["r2"], "rtl_target_alt": 15.0 if d == 1 else 20.0,
              "loit_rem": 35.0 if d == 1 else 5.0} for d in (1, 2)}
    go = back = event_at = None
    event_after = rng.uniform(0.0, 330.0)
    lost = {1: False, 2: False}
    hit_b = False
    both_low = kits = 0
    for i in range(int(2600 / DT)):
        t = i * DT
        a, b = st[1], st[2]
        h = st[helper]
        ready = {d: st[d]["phase"] == "pad_wait" and st[d]["mode"] == "AUTO" for d in (1, 2)}
        link = not (lost[1] or lost[2])
        if go is None and link and ready[helper] and (ready[2] if helper == 1 else a["done"]):
            go, event_at = t, t + event_after
            legs = []
            for q in nc.order_targets((h["n"], h["e"]), [dict(n=p[0], e=p[1]) for p in extras]):
                dp = (q["n"], q["e"])
                legs += [("move", dp, alt[helper], 0.0, "to_drop"), ("desc", dp, 8.0, 5.0, "shared_drop"),
                         ("climb", dp, alt[helper], 0.0, "climb_after_drop")]
            legs += [("move", wait, alt[helper], 0.0, "to_wait"), ("hold", wait, alt[helper], 120.0, "pad_wait")]
            h["legs"][h["leg_i"] + 1:h["leg_i"] + 1] = legs
            h["leg_i"] += 1
            h["wait_rem"], h["phase"] = h["legs"][h["leg_i"]][3], "to_drop"
        elif go is not None and back is None and h["phase"] == "pad_wait":
            back = t
        if event_at is not None and t >= event_at:
            event_at = None
            if mode == "abort":
                for d in (1, 2):
                    if not st[d]["done"]:
                        st[d]["mode"], st[d]["phase"] = "RTL", "rtl_climb"
                        st[d]["rtl_target_alt"] = max(st[d]["z"], 15.0 if d == 1 else 20.0)
            elif mode == "link_loss":
                which = rng.choice([(1,), (2,), (1, 2)])
                for d in which:
                    lost[d] = True
        for d in (1, 2):                                       # the GCS extends every hold in time
            if st[d]["phase"] == "pad_wait" and not lost[d] and st[d]["wait_rem"] < 40.0 and t < 26 * 60:
                st[d]["wait_rem"] = 120.0
        clear1 = lambda: link and go_done(1) and (b["done"] or ready[2])
        clear2 = lambda: link and a["done"] and go_done(2)

        def go_done(d):
            """Nobody lands before the sharing is over, except Drone 1 when Drone 2 will help."""
            return back is not None or (helper == 2 and d == 1)
        _advance(a, DT, 1.0, clear1, is_d2=False)
        _advance(b, DT, 1.0, clear2, is_d2=True, timeout_to_rally=True, rally_pt=field["r2"], d2_loit_s=5.0)
        low = [not st[d]["done"] and 0.5 < st[d]["z"] < alt[d] - 1.0 and st[d]["phase"] not in ("takeoff", "search", "ground")
               for d in (1, 2)]
        if all(low) and (go is not None or a["phase"] == "landing"):
            both_low += 1
        if all(st[d]["z"] > 0.5 and not st[d]["done"] for d in (1, 2)):
            dh = math.hypot(a["n"] + pe[1][0] - b["n"] - pe[2][0], a["e"] + pe[1][1] - b["e"] - pe[2][1])
            if dh < 5.0 and abs(a["z"] + pe[1][2] - b["z"] - pe[2][2]) < 2.5:
                hit_b = True
        if a["done"] and b["done"]:
            break
    return dict(helper=helper, extras=len(extras), go=go is not None, hit_b=hit_b, both_low=both_low,
                landed=a["done"] and b["done"], t=t)


def _shared_chunk(job):
    pool, mode, seed, count = job
    rng = random.Random(seed)
    out = []
    while len(out) < count:
        r = run_shared(rng.choice(pool), rng, mode)
        if r is not None:
            out.append(r)
    return out


def run_shared_groups(pool, per_mode=1500, chunk=125):
    from concurrent.futures import ProcessPoolExecutor
    bad = 0
    jobs = [(pool, mode, 3000 + 1000 * m + k, chunk) for m, mode in enumerate(("normal", "abort", "link_loss"))
            for k in range(per_mode // chunk)]
    with ProcessPoolExecutor(max_workers=min(8, os.cpu_count() or 4)) as ex:
        done = list(ex.map(_shared_chunk, jobs))
    for mode in ("normal", "abort", "link_loss"):
        rows = [r for j, rs in zip(jobs, done) if j[1] == mode for r in rs]
        hits, low = sum(r["hit_b"] for r in rows), sum(r["both_low"] > 0 for r in rows)
        stuck, no_go = sum(not r["landed"] for r in rows), sum(not r["go"] for r in rows)
        # Rule 2 (one drone low at a time) can hold only while there is a link and no ABORT
        fail = hits + stuck + (low + no_go if mode == "normal" else 0)
        bad += fail
        print(f"\n=== KIT SHARING, {mode} ({len(rows)} missions, Drone 1 helps in {sum(r['helper'] == 1 for r in rows)}) ===\n"
              f"  (b) <5mH & <2.5mV = {hits} | both low after the first landing or shared kit = {low} | never landed = {stuck}"
              f" | not shared = {no_go} | longest {max(r['t'] for r in rows) / 60:.1f} min -> {'PASS' if not fail else 'FAIL'}", flush=True)
    return bad


def main():
    pool = build_mission_pool(num_fields=12, seed=101, d2_alt=32.0)
    print(f"Built {len(pool)} real-planner fields (D1=25m/RTL 15m/loit 35s, D2=32m/RTL 20m, "
          f"climb={CLIMB_MPS}, travel={TRAVEL_MPS}, desc={DESCEND_MPS}, land={LAND_MPS} m/s)")
    # Compare D2 loit 5 s vs 60 s on ABORT first
    run_group("CHECK D2 loit=5s vs 60s (5s)", pool, 2000, "abort_all", 2026, d2_loit_s=5.0)
    run_group("CHECK D2 loit=5s vs 60s (60s)", pool, 2000, "abort_all", 2026, d2_loit_s=60.0)

    shared_bad = run_shared_groups(pool)
    total_b = 0
    total_b += run_group("GROUP 1: ABORT ANY MOMENT", pool, 2000, "abort_all", 2026, d2_loit_s=5.0)
    total_b += run_group("GROUP 2: NORMAL (NO ABORT)", pool, 2000, "normal", 2027, d2_loit_s=5.0)
    total_b += run_group("GROUP 3: LINK LOST RANDOM", pool, 500, "link_loss", 2028, d2_loit_s=5.0)
    total_b += run_group("GROUP 4: ABORT FIRST 120s", pool, 5000, "abort_first120", 2029, d2_loit_s=5.0)
    total_b += run_group("GROUP 5: ABORT LAST KIT->LANDING", pool, 5000, "abort_endgame", 2030, d2_loit_s=5.0)
    print("\nOVERALL (b) VIOLATIONS ACROSS ALL 14,500 MISSIONS:", total_b, "->", "PASS" if total_b == 0 else "FAIL")
    print("KIT SHARING VIOLATIONS ACROSS 4,500 MISSIONS:", shared_bad, "->", "PASS" if shared_bad == 0 else "FAIL")
    sys.exit(0 if total_b == 0 and shared_bad == 0 else 1)


if __name__ == "__main__":
    main()
