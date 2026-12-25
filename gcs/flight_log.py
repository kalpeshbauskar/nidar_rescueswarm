"""One record for every flight from ARM to DISARM, manual flights too. Filled by the receiver threads of the hub.

The numbers are what the GCS received: about one battery value per second, so a shorter peak can be missed.
A motor test is not a flight, although the drone reports ARMED during it."""
import json
import os
import threading
import time

DEFAULT_DIR = os.path.expanduser("~/.nidar_gcs/flights")
KEEP_SHOWN, MAX_WARNINGS, SAVE_EVERY_S = 20, 100, 5.0
TOOK_OFF_M = 1.0


class FlightLog:
    def __init__(self, folder: str = None, is_sim=lambda did: False):
        self.folder, self.is_sim = folder or DEFAULT_DIR, is_sim
        self.lock = threading.RLock()
        self.now = {}                       # drone -> record of the running flight
        self._t0, self._saved = {}, {}      # drone -> monotonic start, monotonic time of the last save
        self.done = self._load()            # newest last

    def _load(self) -> list:
        out = []
        try:
            names = sorted((n for n in os.listdir(self.folder) if n.endswith(".json")), key=lambda n: n[3:])
        except OSError:
            return out
        for n in names[-KEEP_SHOWN:]:
            try:
                with open(os.path.join(self.folder, n), encoding="utf-8") as f:
                    rec = json.load(f)
            except (OSError, ValueError):
                continue
            rec["ended"] = rec["ended"] or "NOT CLOSED (the GCS stopped during this flight)"
            out.append(rec)
        return out

    def _save(self, did: int, mono: float):
        rec = self.now[did]
        rec["simulator"] = bool(self.is_sim(did))
        self._saved[did] = mono
        try:
            os.makedirs(self.folder, exist_ok=True)
            path = os.path.join(self.folder, rec["file"])
            with open(path + ".tmp", "w", encoding="utf-8") as f:
                json.dump(rec, f, indent=1)
            os.replace(path + ".tmp", path)
        except OSError:
            pass                            # a full disk must never disturb the radio thread

    # ---- called by the hub
    def heartbeat(self, did: int, armed: bool, mode: str, origin: str, mono: float):
        with self.lock:
            rec = self.now.get(did)
            if armed and rec is None and origin != "motor_test":
                t = time.localtime()
                rec = self.now[did] = {
                    "drone": did, "start": time.strftime("%Y-%m-%d %H:%M:%S", t), "armed_by": origin or "unknown",
                    "file": f"D{did}_{time.strftime('%Y%m%d_%H%M%S', t)}.json", "simulator": False, "took_off": False,
                    "seconds": 0.0, "max_alt_m": None, "min_v": None, "max_a": None, "modes": [], "warnings": [],
                    "last": {}, "ended": ""}
                self._t0[did] = mono
            if rec is None:
                return
            rec["seconds"] = round(mono - self._t0[did], 1)
            if armed and (not rec["modes"] or rec["modes"][-1]["mode"] != mode):
                rec["modes"].append({"t": rec["seconds"], "mode": mode})
                self._save(did, mono)
            if not armed:
                self._close(did, "DISARMED", mono)
            elif mono - self._saved.get(did, 0.0) >= SAVE_EVERY_S:
                self._save(did, mono)

    def position(self, did: int, lat: float, lon: float, alt_m: float):
        with self.lock:
            rec = self.now.get(did)
            if rec is None:
                return
            rec["last"].update(lat=lat, lon=lon, alt_m=round(alt_m, 1))
            if rec["max_alt_m"] is None or alt_m > rec["max_alt_m"]:
                rec["max_alt_m"] = round(alt_m, 1)
            if alt_m > TOOK_OFF_M:
                rec["took_off"] = True

    def power(self, did: int, volts, amps):
        with self.lock:
            rec = self.now.get(did)
            if rec is None:
                return
            if volts:
                rec["last"]["v"] = round(volts, 2)
                rec["min_v"] = round(min(volts, rec["min_v"] or volts), 2)
            if amps is not None:
                rec["max_a"] = round(max(amps, rec["max_a"] or 0.0), 1)

    def warning(self, did: int, text: str, mono: float):
        """A repeated text is kept once, with the time when it came first."""
        with self.lock:
            rec = self.now.get(did)
            if rec is None or len(rec["warnings"]) >= MAX_WARNINGS or any(w["text"] == text for w in rec["warnings"]):
                return
            rec["warnings"].append({"t": round(mono - self._t0[did], 1), "text": text})
            self._save(did, mono)

    def _close(self, did: int, why: str, mono: float):
        with self.lock:
            rec = self.now.get(did)
            if rec is None:
                return
            rec["ended"] = why
            self._save(did, mono)
            del self.now[did]
            self.done = (self.done + [rec])[-KEEP_SHOWN:]

    def interrupted(self, did: int, why: str):
        """The record ends although nobody saw the drone disarm: reboot or GCS closed."""
        self._close(did, why, time.monotonic())

    # ---- for the pages
    def last_values(self, did: int):
        with self.lock:
            return dict(self.now[did]["last"]) if did in self.now else None

    def recent(self) -> list:
        """Newest first; a running flight has ended = ''."""
        with self.lock:
            rows = self.done + list(self.now.values())
            return [json.loads(json.dumps(r)) for r in sorted(rows, key=lambda r: r["start"], reverse=True)][:KEEP_SHOWN]


def table_rows(flights: list) -> list:
    """(drone, start, time, highest, lowest V, highest A, modes, end and warnings)"""
    out = []
    for f in flights or ():
        m, s = divmod(int(f["seconds"]), 60)
        who = f"D{f['drone']}" + (" SIMULATOR" if f["simulator"] else "")
        end = (f["ended"] or "STILL ARMED") + ("" if f["took_off"] else ", did not take off")
        p = f["last"]
        if f["ended"] != "DISARMED" and p.get("lat") is not None:       # where to look for the drone
            end += f", last seen at {p['lat']:.6f}, {p['lon']:.6f}, height {p['alt_m']:.1f} m, {_num(p.get('v'), 'V')}"
        out.append((who, f["start"], f"{m}:{s:02d}", _num(f["max_alt_m"], "m"), _num(f["min_v"], "V"), _num(f["max_a"], "A"),
                    " > ".join(x["mode"] for x in f["modes"]),
                    "; ".join([end] + [f"{w['t']:.0f} s: {w['text']}" for w in f["warnings"]])))
    return out


def _num(v, unit: str) -> str:
    return "--" if v is None else f"{v:.1f} {unit}"


def report_lines(flights: list) -> list:
    return [f"  {who}  {start}  {t}  highest {h}, lowest {v}, highest {a}, modes {modes or '--'}  [{end}]"
            for who, start, t, h, v, a, modes, end in table_rows(flights)]
