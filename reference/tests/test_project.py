import json
import subprocess
import unittest

from project import ROOT


class ProjectTests(unittest.TestCase):
    def test_stock_rust_minimum_covers_the_locked_workspace_dependencies(self) -> None:
        # Use the default-feature Linux resolution of the locked workspace.
        metadata = json.loads(subprocess.check_output(
            ["cargo", "metadata", "--locked", "--format-version", "1",
             "--filter-platform", "x86_64-unknown-linux-gnu"],
            cwd=ROOT, text=True,
        ))
        packages = metadata["packages"]
        member_ids = set(metadata["workspace_members"])
        stock = next(p for p in packages if p["id"] in member_ids and p["name"] == "ripple")

        def version(number: str) -> tuple[int, ...]:
            return tuple(map(int, (number.split(".") + ["0"])[:3]))

        minimum = version(stock["rust_version"])
        incompatible = {
            p["name"]: p["rust_version"] for p in packages
            if p["id"] not in member_ids and p["rust_version"]
            and version(p["rust_version"]) > minimum
        }
        self.assertFalse(incompatible, f"locked packages exceed Ripple's minimum: {incompatible}")
