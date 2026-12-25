"""BEFORE FLIGHT: what only a person beside the drone can check. A missing tick is a warning, never a blocker.
The ticks are kept in hub.before_flight = {drone: set of keys} and cleared after every flight."""

ITEMS = (
    ("battery", "Battery strapped, connector locked"),
    ("shake", "Pull and shake test done"),
    ("props", "Propellers undamaged and tight"),
    ("arms", "Arms locked"),
    ("area", "Area clear"),
)


def warning(done: set) -> str:
    left = [text for key, text in ITEMS if key not in done]
    return "BEFORE FLIGHT not ticked on the CHECK page: " + "; ".join(left) if left else ""
