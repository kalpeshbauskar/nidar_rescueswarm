"""Which of two GPS units the drone uses. The drone does not report it, so the GCS repeats the rules of
ArduCopter 4.4.4 (AP_GPS::update_primary) with the values of GPS_RAW_INT (GPS1) and GPS2_RAW (GPS2):
  GPS_AUTO_SWITCH 0: always GPS_PRIMARY (0 = GPS1, 1 = GPS2)
  GPS_AUTO_SWITCH 1: the higher fix at once; same fix: 1 more satellite after 20 s, 2 more after 5 s
  GPS_AUTO_SWITCH 2: both blended; the drone then counts the best fix, satellites and HDOP of the two
  GPS_AUTO_SWITCH 4: GPS_PRIMARY while it has a 3D fix, else like 1
  RTK moving base pair: always the base
With the same fix on both (rule 1) and with blending the result is an estimate: sure = False."""

STALE_S = 4.0
FIX_3D, NO_FIX = 3, 1
BASES, ROVERS = (17, 22), (18, 23)


class GpsChoice:
    def __init__(self):
        self.reset()

    def reset(self):
        self.unit = {}                  # 1 / 2 -> (fix, sats, hdop, time)
        self.used, self.swapped = 1, None

    def update(self, n: int, fix: int, sats, hdop, now: float, params: dict):
        self.unit[n] = (int(fix), sats, hdop, now)
        self._switch(now, params)

    def _live(self, now: float) -> dict:
        return {n: u for n, u in self.unit.items() if now - u[3] <= STALE_S}

    @staticmethod
    def _setting(params: dict, name: str, default: int) -> int:
        v = params.get(name)
        return default if v is None else int(round(v))

    def _primary(self, params: dict) -> int:
        n = self._setting(params, "GPS_PRIMARY", 0) + 1
        fitted = n in (1, 2) and self._setting(params, "GPS_TYPE" if n == 1 else "GPS_TYPE2", 1) != 0
        return n if fitted else 1

    def _switch(self, now: float, params: dict):
        live, mode = self._live(now), self._setting(params, "GPS_AUTO_SWITCH", 1)
        if mode == 0:
            new = self._primary(params)
        elif len(live) < 2:
            new = next(iter(live), 1)
        else:
            types = {1: self._setting(params, "GPS_TYPE", 1), 2: self._setting(params, "GPS_TYPE2", 1)}
            base = next((b for b in (1, 2) if types[b] in BASES and types[3 - b] in ROVERS
                         and (live[b][0] >= FIX_3D or live[b][0] >= live[3 - b][0])), None)
            prim = self._primary(params)
            if base:
                new = base
            elif mode == 4 and live[prim][0] >= FIX_3D:
                new = prim
            else:
                new, other = self.used, 3 - self.used
                more = (live[other][1] or 0) - (live[new][1] or 0)
                waited = now - self.swapped if self.swapped is not None else 1e9
                if live[other][0] > live[new][0] or (live[other][0] == live[new][0]
                                                     and (more >= 1 and waited >= 20 or more >= 2 and waited >= 5)):
                    new = other
        if new != self.used:
            self.used, self.swapped = new, now

    def choice(self, now: float, params: dict) -> dict:
        """used (text), fix, sats, hdop of the GPS in use, and sure."""
        live, mode = self._live(now), self._setting(params, "GPS_AUTO_SWITCH", 1)
        if mode == 2 and len(live) == 2 and min(u[0] for u in live.values()) > NO_FIX:
            hd = [u[2] for u in live.values() if u[2]]
            return {"used": "GPS1+GPS2", "fix": max(u[0] for u in live.values()),
                    "sats": max(u[1] or 0 for u in live.values()), "hdop": min(hd) if hd else None, "sure": False}
        fix, sats, hdop, _t = live.get(self.used, (None, None, None, 0))
        known = "GPS_AUTO_SWITCH" in params or len(live) < 2
        sure = known and (len(live) < 2 or mode == 0 or live[1][0] != live[2][0]
                          or mode == 4 and live[self._primary(params)][0] >= FIX_3D)
        return {"used": f"GPS{self.used}", "fix": fix, "sats": sats, "hdop": hdop, "sure": sure}
