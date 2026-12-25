#!/usr/bin/env python3
"""Check that every `_references/...` path cited in the docs exists in the clones.

Usage (from the repo root):  python3 docs/scripts/check_references.py
A trailing :LINE or :LINE,LINE or :A-B is checked against the file length. Exit code 1 on any miss.
"""
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
CITE = re.compile(r"`(_references/[^`\s:]+)(?::([\d,\-]+))?`")


def main():
    bad, seen = [], 0
    for md in [*sorted((ROOT / "docs").rglob("*.md")), ROOT / "README.md", ROOT / "CLAUDE.md"]:
        if not md.exists():
            continue
        for no, line in enumerate(md.read_text(encoding="utf-8").splitlines(), 1):
            for path, where in CITE.findall(line):
                if "..." in path or any(ch in path for ch in "<*{"):  # templates and globs in prose
                    continue
                seen += 1
                target = ROOT / path
                if not target.exists():
                    bad.append(f"{md.relative_to(ROOT)}:{no}: missing {path}")
                elif where and target.is_file():
                    last = max(int(n) for n in re.findall(r"\d+", where))
                    length = len(target.read_text(encoding="utf-8", errors="replace").splitlines())
                    if last > length:
                        bad.append(f"{md.relative_to(ROOT)}:{no}: {path} has {length} lines, cited {where}")
    print("\n".join(bad) if bad else f"OK: {seen} citations checked")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
