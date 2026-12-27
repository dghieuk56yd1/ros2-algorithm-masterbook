#!/usr/bin/env python3
"""Rebuild the web pages of this repo in place.

    pip install mkdocs-material==9.8.3 beautifulsoup4 lxml
    python3 site_src/build.py

curriculum.py  the order of the lessons, what each one needs; checked before every build
docs/          pages in Markdown
body/          lessons kept as HTML; edit the text between the tags
redirects.json addresses of the first edition -> lessons
"""
import json
import re
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(HERE))
from curriculum import CHAPTERS, LESSONS, PARTS, check  # noqa: E402

BUILT = HERE / "built.txt"                                      # files written by the last build, removed by the next one
MOVED = """<!doctype html>
<html lang="vi"><head><meta charset="utf-8"><title>Trang này đã chuyển</title>
<meta name="robots" content="noindex"><link rel="canonical" href="{to}">
<script>
var map = {ids};
location.replace(map[decodeURIComponent(location.hash.slice(1))] || "{to}");
</script>
<noscript><meta http-equiv="refresh" content="0; url={to}"></noscript></head>
<body><p>Trang này đã chuyển sang <a href="{to}">chỗ mới</a>.</p></body></html>
"""


def nav():
    q = lambda t: json.dumps(t, ensure_ascii=False)  # noqa: E731
    out = ["nav:", "  - Bắt đầu:", "      - Trang chủ: index.md", "      - Lời nói đầu: loi-noi-dau.md", "      - Cách học: roadmap.md"]
    for p, (name, _) in enumerate(PARTS, 1):
        out.append(f"  - {q(f'Phần {p}. {name}')}:")
        for c in CHAPTERS:
            if c["part"] == p:
                out += [f"      - {q(f'{c["n"]}. {c["title"]}')}:", f"          - chuong/{c['n']:02d}/index.md"]
                out += [f"          - {q(f'{LESSONS[s]["code"]}. {LESSONS[s]["title"]}')}: bai/{s}.md" for s in c["lessons"]]
    return "\n".join(out + [
        "  - Tra cứu:", "      - Bậc thang thuật toán: algorithm_ladder.md", "      - Chọn thuật toán: chon-thuat-toan.md",
        "      - Thuật ngữ: thuat-ngu.md", "      - Code chạy kèm sách: scripts.md", "      - Kiểm chứng và nguồn: nguon.md",
        "      - Bản kiểm kê ba repo: 00_audit_inventory.md", "      - Tham số YAML của ba repo: repos/yaml_parameters.md", ""])


def main():
    if bad := check():
        sys.exit("curriculum.py: " + "; ".join(bad))
    with tempfile.TemporaryDirectory() as tmp:
        docs, site = Path(tmp) / "docs", Path(tmp) / "site"
        shutil.copytree(HERE / "docs", docs)
        for body in (HERE / "body").rglob("*.html"):
            stub = docs / body.relative_to(HERE / "body").with_suffix(".md")
            stub.parent.mkdir(parents=True, exist_ok=True)
            stub.write_text(re.search(r"<h1[^>]*>.*?</h1>", body.read_text(encoding="utf-8"), re.S)[0] + "\n", encoding="utf-8")
        text = (HERE / "mkdocs.yml").read_text(encoding="utf-8")
        text = text.replace("hooks: [hook.py]", f"hooks: ['{HERE / 'hook.py'}']").replace("base_path: [..]", f"base_path: ['{ROOT}']")
        (Path(tmp) / "mkdocs.yml").write_text(f"{text}docs_dir: {docs}\nsite_dir: {site}\n{nav()}", encoding="utf-8")
        subprocess.run([sys.executable, "-m", "mkdocs", "build", "-q", "-s", "-f", str(Path(tmp) / "mkdocs.yml")], check=True)
        for page, ids in json.loads((HERE / "redirects.json").read_text(encoding="utf-8")).items():
            up = "../" * (page.count("/") + 1)
            target = site / page / "index.html"
            assert not target.exists(), page
            target.parent.mkdir(parents=True, exist_ok=True)
            target.write_text(MOVED.format(to=up + ids[""], ids=json.dumps({k: up + v for k, v in ids.items() if k}, ensure_ascii=False)), encoding="utf-8")
        for name in BUILT.read_text(encoding="utf-8").splitlines() if BUILT.exists() else []:
            (ROOT / name).unlink(missing_ok=True)
        for name in sorted({p.split("/")[0] for p in BUILT.read_text(encoding="utf-8").splitlines()} if BUILT.exists() else []):
            for d in sorted((ROOT / name).rglob("*"), reverse=True) if (ROOT / name).is_dir() else []:
                if d.is_dir() and not any(d.iterdir()):
                    d.rmdir()
        BUILT.write_text("\n".join(sorted(str(p.relative_to(site)) for p in site.rglob("*") if p.is_file())) + "\n", encoding="utf-8")
        shutil.copytree(site, ROOT, dirs_exist_ok=True)
    print(f"{len(CHAPTERS)} chapters, {len(LESSONS)} lessons built")


if __name__ == "__main__":
    main()
