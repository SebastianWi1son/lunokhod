#!/usr/bin/env python3
"""Deterministic documentation checks for lunokhod."""

from __future__ import annotations

import argparse
import re
import subprocess
import sys
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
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
REQUIRED_FILES = (
    "README.md",
    "AGENTS.md",
    "docs/README.md",
    "docs/public/README.md",
    "docs/shared/README.md",
    "docs/shared/GAPS.md",
    "docs/user/README.md",
)
MD_LINK = re.compile(r"\[[^\]]*\]\(([^)]+)\)")
LINE_REFERENCE = re.compile(
    r"(?:[A-Za-z0-9_./-]+\.(?:c|cc|cpp|h|hh|hpp|py|md)):\d+"
)
SKIP_PARTS = {".git", ".venv", "build", "node_modules", "reference", "legacy", "trash"}
ACTIVE_PREFIXES = (
    Path("README.md"),
    Path("AGENTS.md"),
    Path("docs/README.md"),
    Path("docs/public"),
    Path("docs/shared"),
    Path("docs/user"),
)
ACTIVE_FILES = {
    Path("CONTRIBUTING.md"),
    Path("GLOSSARY.md"),
    *(Path(component) / "README.md" for component in COMPONENTS),
}


def tracked_files(root: Path) -> set[str]:
    result = subprocess.run(
        ["git", "-C", str(root), "ls-files"],
        text=True,
        capture_output=True,
        check=True,
    )
    return {line for line in result.stdout.splitlines() if line}


def is_active(relative: Path) -> bool:
    if relative in ACTIVE_FILES:
        return True
    if relative == Path("README.md") or relative == Path("AGENTS.md"):
        return True
    if relative == Path("docs/README.md"):
        return True
    return any(relative == prefix or prefix in relative.parents for prefix in ACTIVE_PREFIXES[3:])


def collect_active(root: Path) -> list[Path]:
    paths = []
    for path in root.rglob("*.md"):
        relative = path.relative_to(root)
        if any(part in SKIP_PARTS for part in relative.parts):
            continue
        if relative.parts[:2] == ("docs", "agent"):
            continue
        if is_active(relative):
            paths.append(path)
    return sorted(paths)


def local_link_target(path: Path, target: str, root: Path) -> Path | None:
    target = target.strip().split("#", 1)[0]
    if not target or target.startswith(("http://", "https://", "mailto:", "data:")):
        return None
    candidate = (path.parent / target).resolve()
    try:
        candidate.relative_to(root.resolve())
    except ValueError:
        return None
    return candidate


def report(errors: list[tuple[str, str, str]], warnings: list[str]) -> int:
    for rule, path, message in errors:
        print(f"❌ {rule}  {path}\n      {message}")
    for warning in warnings:
        print(f"⚠️  {warning}")
    if errors:
        print(f"\n❌ {len(errors)} 处违规")
        return 1
    print(f"\n✅ 全部通过（{len(warnings)} 条提示）")
    return 0


def check(root: Path) -> tuple[list[tuple[str, str, str]], list[str]]:
    errors: list[tuple[str, str, str]] = []
    warnings: list[str] = []
    tracked = tracked_files(root)

    for required in REQUIRED_FILES:
        if not (root / required).exists():
            errors.append(("入口", required, "必要入口不存在"))
    for component in COMPONENTS:
        readme = f"{component}/README.md"
        if not (root / readme).exists():
            errors.append(("模块入口", readme, "按需消费的模块缺少 README"))

    for tracked_path in sorted(tracked):
        if Path(tracked_path).parts[:2] == ("docs", "agent"):
            errors.append(("Agent", tracked_path, "docs/agent/ 不得被 Git 跟踪"))

    for path in collect_active(root):
        relative = path.relative_to(root).as_posix()
        text = path.read_text(encoding="utf-8", errors="replace")
        scoped_line_check = (
            relative == "README.md"
            or relative == "AGENTS.md"
            or relative == "docs/README.md"
            or relative == "CONTRIBUTING.md"
            or relative == "GLOSSARY.md"
            or relative in {f"{component}/README.md" for component in COMPONENTS}
            or relative.startswith("docs/public/")
            or relative.startswith("docs/shared/")
        )
        if scoped_line_check:
            for match in LINE_REFERENCE.finditer(text):
                errors.append(("行号", relative, f"长期文档出现源码行号引用 `{match.group(0)}`"))

        for match in MD_LINK.finditer(text):
            target = match.group(1).strip()
            target_path = target.split("#", 1)[0]
            if any(part in {"trash", "legacy"} for part in Path(target_path).parts):
                errors.append(("隔离区", relative, f"活跃文档不得链接到隔离路径 `{target}`"))
            resolved = local_link_target(path, target, root)
            if resolved is not None and not resolved.exists():
                errors.append(("链接", relative, f"本地链接目标不存在 `{target}`"))

    return errors, warnings


WHY = """\
规则来源：新的 public/shared/user/agent 文档工作流

  入口    根入口、三类文档入口与已配置模块 README 必须存在
  链接    活跃文档的本地链接必须存在
  Agent   docs/agent/ 是本地耗材，不得被 Git 跟踪
  隔离    活跃文档不得链接到 trash/ 或 legacy/
  行号    public/、shared/、AGENTS.md 与入口文档不使用源码行号
  用户    user/ 只检查断链，不检查格式、分类或写法
"""


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="lunokhod 文档门禁")
    parser.add_argument("--list", action="store_true", help="列出活跃文档")
    parser.add_argument("--why", action="store_true", help="说明检查规则")
    args = parser.parse_args(argv)

    if args.why:
        print(WHY)
        return 0

    paths = collect_active(ROOT)
    if args.list:
        print(f"活跃文档 {len(paths)} 个")
        for path in paths:
            print(path.relative_to(ROOT).as_posix())
        return 0

    print(f"文档门禁  {ROOT.name}\n活跃文档 {len(paths)} 个")
    errors, warnings = check(ROOT)
    return report(errors, warnings)


if __name__ == "__main__":
    sys.exit(main())
