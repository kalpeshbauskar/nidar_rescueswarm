"""Two signs of a drone that is out of control: it spins although nobody turns it, or its current jumps.

Only warnings: the GCS never sends a command because of them. The limits were checked with the crash of 25 Dec 2026:
hovering turned at most 53 deg/s, then more than 400 deg/s; the current went from 15 A to 45 A and 108 A."""
import collections
import statistics

SPIN_DPS = 150.0            # normal turns in AUTO reached 95 deg/s in the simulator, the crash was above 400
CURRENT_FACTOR, CURRENT_STEP_A = 2.5, 20.0
STICK_CENTRED_US = 60


class AirAlarm:
    def __init__(self):
        self.reset()

    def reset(self):
        self._fast, self._spinning = 0, False
        self._amps = collections.deque(maxlen=20)
        self._high = False

    def turning(self, dps: float, stick_centred: bool, airborne: bool, now: float) -> str:
        """'' or the alarm, once for each spin. One single high value is ignored."""
        if airborne and stick_centred and abs(dps) > SPIN_DPS:
            self._fast += 1
        else:
            self._fast, self._spinning = 0, False
        if self._fast < 2 or self._spinning:
            return ""
        self._spinning = True
        return f"SPINNING at {abs(dps):.0f} degrees per second, nobody turns the yaw stick"

    def current(self, amps: float, airborne: bool, now: float) -> str:
        """'' or the alarm, once for each peak. Compared with the usual current in the air."""
        if not airborne:
            self._amps.clear()
            self._high = False
            return ""
        usual = statistics.median(self._amps) if len(self._amps) >= 5 else None
        high = usual is not None and amps > max(CURRENT_FACTOR * usual, usual + CURRENT_STEP_A)
        if not high:
            self._amps.append(amps)
        first, self._high = high and not self._high, high
        return f"SUDDEN HIGH CURRENT {amps:.0f} A, usual {usual:.0f} A" if first else ""
