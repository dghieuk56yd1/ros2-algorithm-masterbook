"""MkDocs hook: frames every lesson and chapter with what site_src/curriculum.py says about it."""
import html as H
import json
import re
import sys
from pathlib import Path

import markdown
from bs4 import BeautifulSoup
from mkdocs.structure.toc import get_toc

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from curriculum import CHAPTERS, COURSES, GOALS, LESSONS, PARTS, VIDEO, closure  # noqa: E402

USED_BY = {s: [t for t, x in LESSONS.items() if s in x["needs"]] for s in LESSONS}


def stars(n):
    return f'<span class="stars" title="Độ khó {n} trên 5">{"★" * n}{"☆" * (5 - n)}</span>'


def up(text):
    return H.escape(text[0].upper() + text[1:], quote=False)


def link(slug, root, text=None):
    x = LESSONS[slug]
    return f'<a href="{root}bai/{slug}/">{text or f"{x["code"]}. {H.escape(x["title"], quote=False)}"}</a>'


def next_first(slug):
    """The next lesson of the first pass, or None."""
    after = [t for t, x in LESSONS.items() if x["n"] > LESSONS[slug]["n"] and x["first"]]
    return after[0] if after else None


def videos(slug, root):
    """The videos of the two courses that go with a lesson."""
    rows = []
    for c, n, titles in VIDEO.get(slug, ()):
        names = "; ".join(f"“{H.escape(t.strip())}”" for t in titles.split(" | "))
        rows.append(f'<a href="{COURSES[c]["url"]}">{COURSES[c]["name"]}</a>, phần {n} ({H.escape(COURSES[c]["sections"][n][0])}): {names}')
    return "<br>".join(rows) + f' <small><a href="{root}roadmap/#udemy">về hai khóa này</a></small>' if rows else ""


def video_table(root):
    """For the study guide: section of a course -> lessons."""
    out = []
    for c, x in COURSES.items():
        rows = []
        for n, (name, size) in x["sections"].items():
            here = [s for s in LESSONS if any(v[:2] == (c, n) for v in VIDEO.get(s, ()))]
            rows.append(f'<tr><td>Phần {n}. {H.escape(name)}' + (f"<br><small>{size}</small>" if size else "") + f'</td><td>{"<br>".join(link(s, root) for s in here) or "–"}</td></tr>')
        out.append(f'<h3 id="udemy-{c.lower()}"><a href="{x["url"]}">{x["name"]}</a></h3><table><thead><tr><th>Phần trong khóa</th><th>Đọc bài nào trước khi xem</th></tr></thead>'
                   f'<tbody>{"".join(rows)}</tbody></table>')
    return "".join(out)


# ---- lesson pages
def lesson_head(slug, root):
    x = LESSONS[slug]
    c = CHAPTERS[x["chapter"] - 1]
    needs = ", ".join(link(s, root) for s in x["needs"]) or "không cần gì"
    go = next_first(slug)
    skip = ""
    if not x["first"]:
        skip = "<dt>Lượt 2</dt><dd>Bài mở rộng, lượt đầu bỏ qua được." + (f" Sang {link(go, root)}." if go else "") + "</dd>"
    watch = f"<dt>Xem video</dt><dd>{v}</dd>" if (v := videos(slug, root)) else ""
    return (f'<div class="lesson" data-slug="{slug}"><p class="lesson__line"><a href="{root}chuong/{x["chapter"]:02d}/">Chương {x["chapter"]}. '
            f'{H.escape(c["title"])}</a> {stars(x["stars"])}</p><dl><dt>Cần có trước</dt><dd>{needs}</dd>'
            f'<dt>Học xong</dt><dd>{up(x["out"])}</dd>{skip}{watch}</dl></div>')


def lesson_foot(slug, root):
    x = LESSONS[slug]
    go = next_first(slug)
    users = USED_BY[slug]
    more = f" và {len(users) - 4} bài nữa" if len(users) > 4 else ""
    rows = [f'<label class="lesson__done"><input type="checkbox" data-done="{slug}"> Đã học xong bài này</label>']
    if go and (not x["first"] or LESSONS[go]["n"] != x["n"] + 1):
        rows.append(f"<p><strong>Lượt 1 đi tiếp:</strong> {link(go, root)}</p>")
    if users:
        rows.append(f'<p><strong>Bài này dùng lại ở:</strong> {", ".join(link(s, root) for s in users[:4])}{more}</p>')
    rows.append(f'<p><a href="{root}nguon/#{x["blocks"][0].lower()}">Code, mức kiểm chứng và nguồn của bài</a></p>')
    return f'<div class="lesson lesson--end">{"".join(rows)}</div>'


def mark_later(html, n):
    """Links to lessons further on say so."""
    def one(m):
        s = m[2]
        if s not in LESSONS or LESSONS[s]["n"] <= n:
            return m[0]
        return f'<a class="later" title="Bài phía sau, chưa cần mở"{m[1]}href="{m[0].split("href=" + chr(34), 1)[1]}'
    return re.sub(r'<a( (?:[a-z-]+="[^"]*" )*)href="\.\./([a-z0-9-]+)/[^"]*"', one,
                  re.sub(r'href="\.\./\.\./bai/', 'href="../', html))


def widen(html):
    """A long left-to-right diagram gets a width of its own, so that a phone scrolls it instead of shrinking the words."""
    def one(m):
        code = H.unescape(re.sub(r"<[^>]+>", "", m[1]))
        if not re.match(r"\s*(?:flowchart|graph) LR", code):
            return m[0]
        nxt = {}
        for line in code.splitlines():
            ids = re.findall(r"(?:^|[-.=]+>|---)\s*(?:\|[^|]*\|)?\s*(\w+)", re.sub(r'"[^"]*"', "", line.strip()))
            for a, b in zip(ids, ids[1:]):
                nxt.setdefault(a, set()).add(b)

        def depth(a, seen=()):
            return 1 + max((depth(b, (*seen, a)) for b in nxt.get(a, ()) if b not in seen), default=0)
        d = max((depth(a) for a in nxt), default=1)
        return f'<div class="wide" style="--w:{d * 125}px">{m[0]}</div>' if d >= 4 else m[0]
    return re.sub(r'<pre class="mermaid"><code>(.*?)</code></pre>', one, html, flags=re.S)


def practice(slug, html, config):
    """them/<slug>.md, if there is one: more practice, added to the end of a lesson as its last section. [[slug]] is a link to a lesson."""
    file = HERE / "them" / f"{slug}.md"
    if not file.exists():
        return ""
    text = re.sub(r"\[\[([a-z0-9-]+)\]\]", lambda m: f"[bài {LESSONS[m[1]]['code']}](../{m[1]}/)", file.read_text(encoding="utf-8"))
    text = text.replace("](../images/", "](../../images/")                 # Markdown pages are written one level up
    last = [int(n) for n in re.findall(rf'<h2[^>]*>{re.escape(LESSONS[slug]["code"])}\.(\d+)', html)]
    title, _, text = text.partition("\n")
    text = f"## {LESSONS[slug]['code']}.{max(last, default=0) + 1}. {title.lstrip('# ')} {{#lam-them}}\n{text}"
    out = markdown.markdown(text, extensions=config["markdown_extensions"], extension_configs=config["mdx_configs"])
    return re.sub(r"__(codelineno|span)-", r"__\1-t", out)                 # line anchors must differ from those of the lesson itself


# ---- chapter pages
def chapter_table(n, root):
    rows = []
    for s in CHAPTERS[n - 1]["lessons"]:
        x = LESSONS[s]
        needs = ", ".join(link(t, root, LESSONS[t]["code"]) for t in x["needs"]) or "–"
        plus = "" if x["first"] else ' <span class="plus" title="Mở rộng, học ở Lượt 2">Lượt 2</span>'
        plus += "".join(f' <span class="video" title="{H.escape(COURSES[c]["name"])}, phần {n}: {H.escape(COURSES[c]["sections"][n][0])}">▶ {"TF" if c == "TF" else "Nav2"} {n}</span>'
                        for c, n, _ in VIDEO.get(s, ()))
        rows.append(f'<tr data-row="{s}"><td>{link(s, root)}{plus}<br><small>{up(x["out"])}</small></td>'
                    f'<td>{stars(x["stars"])}</td><td>{needs}</td></tr>')
    return ('<table class="lessons"><thead><tr><th>Bài, và học xong làm được gì</th><th>Độ khó</th><th>Cần bài</th></tr></thead><tbody>'
            + "".join(rows) + "</tbody></table>")


# ---- home and study guide
def book_map(root):
    out = []
    for p, (name, what) in enumerate(PARTS, 1):
        items = []
        for c in CHAPTERS:
            if c["part"] != p:
                continue
            n = c["n"]
            first = sum(LESSONS[s]["first"] for s in c["lessons"])
            count = f"{len(c['lessons'])} bài" + (f", Lượt 1: {first}" if 0 < first < len(c["lessons"]) else "" if first else ", Lượt 2")
            items.append(f'<li value="{n}"><a href="{root}chuong/{n:02d}/">{H.escape(c["title"])}</a> <small>({count})</small><br>{H.escape(c["q"])}</li>')
        out.append(f'<h3 id="phan-{p}">Phần {p}. {name}</h3><p>{what}</p><ol class="map">{"".join(items)}</ol>')
    return "".join(out)


def goals(root):
    out = []
    for name, targets in GOALS:
        path = closure(targets)
        rows = []
        for c in CHAPTERS:
            here = [s for s in c["lessons"] if s in path]
            if here:
                some = "cả chương" if len(here) == len(c["lessons"]) else ", ".join(link(s, root, LESSONS[s]["code"]) for s in here)
                rows.append(f'<tr><td><a href="{root}chuong/{c["n"]:02d}/">{c["n"]}. {H.escape(c["title"])}</a></td><td>{some}</td></tr>')
        out.append(f'<details class="note"><summary>{name}: {len(path)} bài</summary><table><thead><tr><th>Chương</th><th>Bài cần học</th></tr></thead>'
                   f'<tbody>{"".join(rows)}</tbody></table></details>')
    return "".join(out)


def progress(root):
    data = [[s, x["code"], x["title"], int(x["first"])] for s, x in LESSONS.items()]
    first = next(iter(LESSONS))
    return (f'<div class="lesson" id="progress" data-root="{root}"><p>Bắt đầu: {link(first, root)}</p>'
            f'<script type="application/json">{json.dumps(data, ensure_ascii=False)}</script></div>')


def on_page_markdown(markdown, page, config, files):
    m = re.fullmatch(r"bai/(.+)\.md", page.file.src_uri)
    if m and not LESSONS[m[1]]["first"]:
        page.meta["status"] = "extra"
    return markdown


def tokens(html):
    """Table of contents, in the form that Python-Markdown would give."""
    root = {"level": 0, "children": []}
    stack = [root]
    for h in BeautifulSoup(html, "lxml").find_all(re.compile("^h[1-6]$")):
        if not h.get("id"):
            continue
        for a in h.find_all("a", class_="headerlink"):
            a.decompose()
        name = h.get_text().strip()
        item = {"level": int(h.name[1]), "id": h["id"], "name": name, "html": name, "data-toc-label": "", "children": []}
        while stack[-1]["level"] >= item["level"]:
            stack.pop()
        stack[-1]["children"].append(item)
        stack.append(item)
    return root["children"]


def on_page_content(html, page, config, files):
    uri = page.file.src_uri
    body = HERE / "body" / (uri[:-3] + ".html")
    root = "../" * page.url.count("/")
    if body.exists():
        html = body.read_text(encoding="utf-8")
        html = re.sub(r'<h([2-6]) id="([^"]+)">(.*?)</h\1>', r'<h\1 id="\2">\3<a class="headerlink" href="#\2" title="Permanent link">&para;</a></h\1>', html, flags=re.S)
        page.toc = get_toc(tokens(html))
    m = re.fullmatch(r"bai/(.+)\.md", uri)
    if m and (more := practice(m[1], html, config)):
        html += more
        page.toc = get_toc(tokens(html))
    html = widen(html)
    if m:
        s = m[1]
        html = mark_later(html, LESSONS[s]["n"])
        html = re.sub(r"</h1>", lambda _: "</h1>" + lesson_head(s, root), html, count=1) + lesson_foot(s, root)
    if m := re.fullmatch(r"chuong/(\d+)/index\.md", uri):
        n = int(m[1])
        c = CHAPTERS[n - 1]
        html = re.sub(r"</h1>", lambda _: f'</h1><p class="ask">{H.escape(c["q"])}</p>', html, count=1)
        html = html.replace("<!--LESSONS-->", chapter_table(n, root)).replace("<!--GATE-->", f"<p>{H.escape(c['gate'])}</p>")
    if "<!--MAP-->" in html:
        html = html.replace("<!--MAP-->", book_map(root)).replace("<!--PROGRESS-->", progress(root))
        page.toc = get_toc(tokens(html))
    if "<!--VIDEOS-->" in html:
        html = html.replace("<!--VIDEOS-->", video_table(root))
        page.toc = get_toc(tokens(html))
    html = html.replace("<!--GOALS-->", goals(root)) if "<!--GOALS-->" in html else html
    if 'class="mermaid"' in html:                                         # our own copy, so that diagrams need no internet
        html += f'<script src="{root}vendor/mermaid/mermaid.min.js"></script>'
    return re.sub(r"<!--USED:(\w+)-->", lambda m: ", ".join(link(s, root) for s, x in LESSONS.items() if m[1] in x["blocks"]), html)

