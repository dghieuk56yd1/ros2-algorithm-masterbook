#!/usr/bin/env python3
"""Generate docs/repos/yaml_parameters.md: every YAML parameter of the reference repos, flattened.

Usage (from the repo root, needs PyYAML and the clones in _references/):
    python3 -I docs/scripts/gen_yaml_appendix.py
"""
import subprocess
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[2]
REFS = ROOT / "_references"
OUT = ROOT / "docs" / "repos" / "yaml_parameters.md"
REPOS = ["esp32-4wd-amr-ros2-humble", "sorting-robot-sim", "esp32-eye-in-hand-arm-ros2-humble"]
# Build / CI manifests, not robot parameters.
SKIP = (".github/", "extra_packages/")


def flatten(node, prefix=""):
    """Yield (dotted_key, value). Lists of scalars stay on one line."""
    if isinstance(node, dict) and node:
        for key, value in node.items():
            yield from flatten(value, f"{prefix}.{key}" if prefix else str(key))
    elif isinstance(node, list) and any(isinstance(v, (dict, list)) for v in node):
        for i, value in enumerate(node):
            yield from flatten(value, f"{prefix}[{i}]")
    else:
        yield prefix, node


def main():
    lines = [
        "# Phụ lục: toàn bộ tham số YAML của 3 repo",
        "",
        "Trang này do `docs/scripts/gen_yaml_appendix.py` sinh từ `_references/`, **không sửa tay**. "
        "Mỗi dòng có dạng `khóa.lồng.nhau = giá trị`; chú thích và đơn vị nằm trong file gốc.",
        "",
    ]
    total = 0
    for repo in REPOS:
        files = subprocess.run(["git", "-C", str(REFS / repo), "ls-files", "*.yaml"],
                               capture_output=True, text=True, check=True).stdout.split()
        lines += [f"## {repo}", ""]
        for rel in files:
            if rel.startswith(SKIP) or "/extra_packages/" in rel:
                continue
            text = (REFS / repo / rel).read_text(encoding="utf-8")
            rows = [f"{k} = {v!r}" for doc in yaml.safe_load_all(text) for k, v in flatten(doc)]
            total += len(rows)
            lines += [f"### `{Path(rel).name}`", "",
                      f"Nguồn: `_references/{repo}/{rel}` ({len(rows)} tham số)", "",
                      "```text", *rows, "```", ""]
    OUT.write_text("\n".join(lines), encoding="utf-8")
    print(f"{OUT.relative_to(ROOT)}: {total} parameters")


if __name__ == "__main__":
    main()
