#!/usr/bin/env python3
"""Behavior tests for the repository documentation gate."""

from __future__ import annotations

import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path


SCRIPT_SOURCE = Path(__file__).with_name("check_docs.py")
COMPONENTS = (
    "common",
    "families/fixed_wheel",
    "families/axle_steered",
    "families/swerve",
    "interfaces",
    "odometry",
    "actuator/axis/velocity",
    "actuator/module/swerve",
    "command/twist_shaper",
    "command/field_frame",
    "chassis_loop",
)
REQUIRED = (
    "README.md",
    "AGENTS.md",
    "docs/README.md",
    "docs/public/README.md",
    "docs/shared/README.md",
    "docs/shared/GAPS.md",
    "docs/user/README.md",
)
LEGACY_HEADER = "---\nclass: work\ngenerated: false\naccepted: false\n---\n"


class CheckDocsTests(unittest.TestCase):
    def setUp(self) -> None:
        self.temp_dir = tempfile.TemporaryDirectory()
        self.repo = Path(self.temp_dir.name)
        (self.repo / "scripts").mkdir()
        shutil.copy2(SCRIPT_SOURCE, self.repo / "scripts/check_docs.py")
        subprocess.run(
            ["git", "init", "-q"], cwd=self.repo, check=True
        )

    def tearDown(self) -> None:
        self.temp_dir.cleanup()

    def write(self, relative: str, body: str = "# Fixture\n") -> Path:
        path = self.repo / relative
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(body, encoding="utf-8")
        return path

    def make_minimal_layout(self, legacy_headers: bool = False) -> None:
        prefix = LEGACY_HEADER if legacy_headers else ""
        for relative in REQUIRED:
            self.write(relative, prefix + "# Fixture\n")
        for component in COMPONENTS:
            self.write(f"{component}/README.md", prefix + "# Component\n")
        self.write(".gitignore", "/docs/agent/\n")
        subprocess.run(["git", "add", "."], cwd=self.repo, check=True)

    def run_gate(self) -> subprocess.CompletedProcess[str]:
        return subprocess.run(
            ["python3", "scripts/check_docs.py"],
            cwd=self.repo,
            text=True,
            capture_output=True,
            check=False,
        )

    def assert_gate_passes(self) -> None:
        result = self.run_gate()
        self.assertEqual(0, result.returncode, result.stdout + result.stderr)

    def assert_gate_fails(self) -> None:
        result = self.run_gate()
        self.assertNotEqual(0, result.returncode, result.stdout + result.stderr)

    def test_required_entry_missing_fails(self) -> None:
        self.make_minimal_layout(legacy_headers=True)
        (self.repo / "docs/shared/GAPS.md").unlink()
        self.assert_gate_fails()

    def test_valid_minimal_layout_needs_no_front_matter(self) -> None:
        self.make_minimal_layout()
        self.assert_gate_passes()

    def test_broken_local_link_in_long_term_document_fails(self) -> None:
        self.make_minimal_layout(legacy_headers=True)
        self.write(
            "docs/public/README.md",
            LEGACY_HEADER + "# Public\n\n[missing](missing.md)\n",
        )
        self.assert_gate_fails()

    def test_source_line_reference_in_public_document_fails(self) -> None:
        self.make_minimal_layout(legacy_headers=True)
        self.write(
            "docs/public/README.md",
            LEGACY_HEADER + "# Public\n\nSee `src/control.cpp:42`.\n",
        )
        self.assert_gate_fails()

    def test_source_line_reference_in_user_note_is_allowed(self) -> None:
        self.make_minimal_layout(legacy_headers=True)
        self.write(
            "docs/user/README.md",
            LEGACY_HEADER + "# Notes\n\nMy note: `src/control.cpp:42`.\n",
        )
        self.assert_gate_passes()

    def test_tracked_agent_document_fails(self) -> None:
        self.make_minimal_layout(legacy_headers=True)
        self.write("docs/agent/task/TASK.md", LEGACY_HEADER + "# Task\n")
        subprocess.run(
            ["git", "add", "-f", "docs/agent/task/TASK.md"],
            cwd=self.repo,
            check=True,
        )
        self.assert_gate_fails()

    def test_untracked_agent_document_is_ignored(self) -> None:
        self.make_minimal_layout(legacy_headers=True)
        self.write("docs/agent/task/TASK.md", "# Local task\n")
        self.assert_gate_passes()

    def test_active_document_linking_to_legacy_fails(self) -> None:
        self.make_minimal_layout(legacy_headers=True)
        self.write("trash/legacy.md", "# Old\n")
        self.write(
            "docs/shared/README.md",
            LEGACY_HEADER + "# Shared\n\n[old](../../trash/legacy.md)\n",
        )
        subprocess.run(["git", "add", "."], cwd=self.repo, check=True)
        self.assert_gate_fails()

    def test_missing_configured_component_readme_fails(self) -> None:
        self.make_minimal_layout(legacy_headers=True)
        (self.repo / "common/README.md").unlink()
        self.assert_gate_fails()

    def test_broken_link_in_root_contributing_guide_fails(self) -> None:
        self.make_minimal_layout(legacy_headers=True)
        self.write("CONTRIBUTING.md", "# Contributing\n\n[missing](nope.md)\n")
        self.assert_gate_fails()

    def test_broken_link_in_component_readme_fails(self) -> None:
        self.make_minimal_layout(legacy_headers=True)
        self.write("families/fixed_wheel/README.md", "# Kinematics\n\n[missing](nope.md)\n")
        self.assert_gate_fails()


if __name__ == "__main__":
    unittest.main()
