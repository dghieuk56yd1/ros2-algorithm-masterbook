#!/usr/bin/env python3
"""Check that the learning path is told the same way in mkdocs.yml, in the box of every page and in roadmap.md.

Usage (from the repo root):  python3 docs/scripts/check_path.py
"""
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
NAV = re.compile(r"- (?:(Tầng) (\d)\. (.+):|Bước (\d+)\. .+: (\S+\.md))$")
BOX = re.compile(r'^!!! abstract "Bước (\d+)/(\d+) · Tầng (\d): (.+)"$', re.M)


def main():
    steps, tier, bad = [], None, []
    for line in (ROOT / "mkdocs.yml").read_text(encoding="utf-8").splitlines():
        m = NAV.match(line.strip())
        if m and m[1]:
            tier = (int(m[2]), m[3])
        elif m:
            steps.append((int(m[4]), m[5], tier))
    if [n for n, _, _ in steps] != list(range(1, len(steps) + 1)):
        bad.append(f"mkdocs.yml: steps are not 1..{len(steps)} in order")
    roadmap = (ROOT / "docs/roadmap.md").read_text(encoding="utf-8")
    for n, page, (t, name) in steps:
        box = BOX.search((ROOT / "docs" / page).read_text(encoding="utf-8"))
        if not box or (int(box[1]), int(box[2]), int(box[3]), box[4]) != (n, len(steps), t, name):
            bad.append(f"docs/{page}: box says {box and box[0]!r}, expected step {n}/{len(steps)}, tier {t}: {name}")
        if not re.search(rf"\[{n}\. [^\]]+\]\({re.escape(page)}\)", roadmap):
            bad.append(f"docs/roadmap.md: no link [{n}. ...]({page})")
    # "Bước n" used as link text must lead to the page of that step
    where = {(ROOT / "docs" / page).resolve(): n for n, page, _ in steps}
    for md in (ROOT / "docs").rglob("*.md"):
        for text, target in re.findall(r"\[Bước (\d+)\]\(([^)#\s]+)", md.read_text(encoding="utf-8")):
            if where.get((md.parent / target).resolve()) != int(text):
                bad.append(f"{md.relative_to(ROOT)}: [Bước {text}] leads to {target}")
    print("\n".join(bad) or f"OK: {len(steps)} steps, the same order in mkdocs.yml, the pages and roadmap.md")
    return bool(bad)


if __name__ == "__main__":
    sys.exit(main())
