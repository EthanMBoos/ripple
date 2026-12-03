"""Check the release-ready file produced by both firmware session adapters."""

from collections.abc import Iterator
import importlib.util
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from typing import Final
import unittest
from unittest.mock import Mock, patch


CRATES: Final = Path(__file__).resolve().parents[2]
ADAPTERS: Final = (("ardupilot", "start_sitl"), ("px4", "start_px4"))
ARMED: Final = 128


def system_time(boot_ms: int) -> SimpleNamespace:
    return SimpleNamespace(get_type=lambda: "SYSTEM_TIME", time_boot_ms=boot_ms)


def armed_heartbeat() -> SimpleNamespace:
    return SimpleNamespace(
        get_type=lambda: "HEARTBEAT",
        get_srcSystem=lambda: 1,
        get_srcComponent=lambda: 1,
        type=1,
        base_mode=ARMED,
        custom_mode=0,
    )


def run_session(
    adapter: tuple[str, str], messages: tuple[SimpleNamespace, ...],
) -> tuple[int, list[str]]:
    firmware, start_process = adapter
    docker = CRATES / firmware / "docker"
    spec = importlib.util.spec_from_file_location(f"{firmware}_session", docker / "session.py")
    assert spec is not None and spec.loader is not None
    session = importlib.util.module_from_spec(spec)

    process = Mock(returncode=0)
    process.poll.return_value = None
    connection = Mock(target_system=0, target_component=0)
    connection.mode_mapping.return_value = {"STABILIZED": 0}
    mavutil = SimpleNamespace(
        mavlink_connection=Mock(return_value=connection),
        mode_string_v10=Mock(return_value="STABILIZED"),
        interpret_px4_mode=Mock(return_value="STABILIZED"),
        px4_map={"STABILIZED": (1, 7, 0)},
        mavlink=SimpleNamespace(
            MAV_TYPE_GCS=6,
            MAV_AUTOPILOT_INVALID=8,
            MAV_MODE_FLAG_SAFETY_ARMED=ARMED,
            MAV_MODE_FLAG_CUSTOM_MODE_ENABLED=1,
            MAV_CMD_DO_SET_MODE=176,
        ),
    )

    with TemporaryDirectory() as directory:
        report = Path(directory) / "release-ready"
        reports: list[str] = []

        def receive() -> Iterator[SimpleNamespace | None]:
            for message in messages:
                yield message
                # The session unlinks the report on exit. Observe what the
                # release gate can read while the session is still running.
                if report.exists():
                    reports.append(report.read_text(encoding="ascii"))
            process.poll.return_value = 0
            yield None

        connection.recv_match.side_effect = receive()
        with (
            patch.dict(sys.modules, {"pymavlink": SimpleNamespace(mavutil=mavutil)}),
            patch.object(sys, "path", [str(docker), *sys.path]),
        ):
            spec.loader.exec_module(session)
            with (
                patch.object(session, start_process, return_value=process),
                patch.object(session, "time", SimpleNamespace(monotonic=lambda: 1.0)),
                patch.dict(
                    session.os.environ,
                    {"MODE": "STABILIZED", "RELEASE_S": "40", "RUN_DIR": directory},
                    clear=True,
                ),
            ):
                return session.main(), reports


class SessionReleaseTest(unittest.TestCase):
    def test_heartbeat_bounded_before_deadline_publishes_fresh_readiness(self) -> None:
        for adapter in ADAPTERS:
            with self.subTest(firmware=adapter[0]):
                status, reports = run_session(adapter, (
                    system_time(38_000), armed_heartbeat(),
                    system_time(38_800), system_time(39_150),
                ))
                self.assertEqual(status, 0)
                self.assertTrue(reports, "no release-ready file was published")
                ready_since, latest = map(float, reports[-1].split())
                self.assertTrue(38.0 <= ready_since <= 39.0, reports[-1])
                self.assertEqual(latest, 39.15)

    def test_heartbeat_without_timely_clock_evidence_cannot_publish_readiness(self) -> None:
        position = SimpleNamespace(
            get_type=lambda: "GLOBAL_POSITION_INT", time_boot_ms=39_020, lat=0, lon=0,
        )
        for adapter in ADAPTERS:
            for case, intervening in (
                ("position already past deadline", (position,)),
                ("next clock sample is the first upper bound", ()),
            ):
                with self.subTest(firmware=adapter[0], case=case):
                    status, reports = run_session(adapter, (
                        system_time(38_950), *intervening,
                        armed_heartbeat(), system_time(39_150),
                    ))
                    self.assertEqual(reports, [], "published readiness without timely evidence")
                    self.assertEqual(status, 1)
