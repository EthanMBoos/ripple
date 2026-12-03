"""Whether ArduPlane was ready when a catapult launch released the aircraft.

Kept apart from session.py so it can be tested without pymavlink:
python3 -m unittest discover -s crates/ardupilot/docker
"""

from pathlib import Path

# ArduPlane must be armed in its mode this long before the release.
MARGIN_S = 1.0


class ReleaseCheck:
    """Require readiness from the deadline until release, by the SITL clock."""

    def __init__(self, release_s):
        self.release_s = release_s
        self.done = release_s is None
        self.ready_since_s = None
        self.reported_s = None

    def missed(self, ardupilot_s, ready_to_fly):
        """True once, if ArduPlane was not ready at or before release."""
        if self.done:
            return False
        deadline_s = self.release_s - MARGIN_S
        if ardupilot_s <= deadline_s:
            if not ready_to_fly:
                self.ready_since_s = None
            elif self.ready_since_s is None:
                self.ready_since_s = ardupilot_s
        if ardupilot_s < deadline_s:
            return False
        if self.ready_since_s is None or (not ready_to_fly and ardupilot_s <= self.release_s):
            self.done = True
            return True
        self.done = ardupilot_s > self.release_s
        return False

    def observe(self, ardupilot_s: float, ready_to_fly: bool, report: Path) -> bool:
        """Publish a recent positive report for Ripple, or revoke it on failure."""
        if self.missed(ardupilot_s, ready_to_fly):
            report.unlink(missing_ok=True)
            return True
        if (not self.done and ardupilot_s >= self.release_s - MARGIN_S and
                (self.reported_s is None or ardupilot_s > self.reported_s)):
            temporary = report.with_suffix(".tmp")
            temporary.write_text(f"{self.ready_since_s} {ardupilot_s}\n")
            temporary.replace(report)
            self.reported_s = ardupilot_s
        return False
