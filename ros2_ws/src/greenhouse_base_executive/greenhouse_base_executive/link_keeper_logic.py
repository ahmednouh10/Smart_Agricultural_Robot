"""What to ask of the controller manager when the ESP32 link is lost and comes back (no ROS here; the node is link_keeper.py).

A lost link makes the hardware plugin report an error; ros2_control then leaves the hardware "unconfigured". Humble 2.54 lets the controllers run on;
other versions stop them. The keeper asks for the hardware again until it is active, then for the controllers that were running and are not any more. The plugin comes back in HOLD:
nothing moves before a person or the mission sends ENABLE."""
from __future__ import annotations


class LinkKeeper:
    def __init__(self, retry_s: float = 2.0):
        self.retry_s, self.lost, self.dead = retry_s, False, False
        self._seen, self._off = False, {}           # the hardware was active once; controllers seen stopped while it was active: name -> times
        self.wanted: set[str] = set()
        self._next = 0.0

    def step(self, now: float, controllers: dict[str, str], hardware: str):
        """controllers: name -> state, asked BEFORE hardware: the state label of the component. Returns None or (what, names)."""
        if hardware == "finalized":                  # cannot be configured again: the program must be restarted
            first, self.dead = self._seen and not self.dead, True
            return ("dead", []) if first else None
        if hardware == "active":
            self._seen = True
            if not self.lost:
                self._remember(controllers)
                return None
            missing = sorted(n for n in self.wanted if controllers.get(n) != "active")
            if not missing:
                self.lost = False
                return None
            return self._ask(now, "controllers", missing)
        if hardware == "unconfigured" and self._seen and not self.lost:       # "inactive" = a person switched it off: leave it
            self.lost, self._next = True, now
        return self._ask(now, "hardware", []) if self.lost else None

    def _remember(self, controllers):
        for n, s in controllers.items():
            if s == "active":
                self.wanted.add(n); self._off.pop(n, None)
            elif n in self.wanted:                   # once may be the start of a loss; twice in a row: a person stopped it
                self._off[n] = self._off.get(n, 0) + 1
                if self._off[n] >= 2:
                    self.wanted.discard(n)

    def _ask(self, now, what, names):
        if what != "controllers" and now < self._next:
            return None
        self._next = now + self.retry_s
        return what, names
