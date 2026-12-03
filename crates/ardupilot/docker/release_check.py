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
        self.ready_seen = False
        self.reported_s = None

    def missed(self, ardupilot_s, ready_to_fly):
        """True once, if ArduPlane was not ready at or before release."""
        if self.done or ardupilot_s < self.release_s - MARGIN_S:
            return False
        if not ready_to_fly and (not self.ready_seen or ardupilot_s <= self.release_s):
            self.done = True
            return True
        self.ready_seen = True
        self.done = ardupilot_s > self.release_s
        return False

    def observe(self, ardupilot_s: float, ready_to_fly: bool, report: Path) -> bool:
        """Publish a recent positive report for Ripple, or revoke it on failure."""
        if self.missed(ardupilot_s, ready_to_fly):
            report.unlink(missing_ok=True)
            return True
        if (self.ready_seen and not self.done and
                (self.reported_s is None or ardupilot_s > self.reported_s)):
            temporary = report.with_suffix(".tmp")
            temporary.write_text(f"{ardupilot_s}\n")
            temporary.replace(report)
            self.reported_s = ardupilot_s
        return False
