"""MkDocs hook of the public edition (mkdocs.public.yml).

GitHub Pages offers source files as downloads. This hook moves them out of the web pages into docs/scripts/, the path
that the commands in the book use, and points the links at github.com, where the browser shows code with line numbers.
"""
import re
from pathlib import Path
from urllib.parse import urljoin

SITE = "https://dghieuk56yd1.github.io/ros2-algorithm-masterbook/"
FILES = "https://github.com/dghieuk56yd1/ros2-algorithm-masterbook/blob/main/docs/"
SOURCE_LINK = re.compile(r'href="([^":#?]+\.(?:py|sh|cpp|h|xml|yaml|service|rules|action))"')


def on_post_page(output, page, config):
    def rewrite(match):
        target = urljoin(SITE + page.url, match[1])
        return f'href="{target.replace(SITE, FILES, 1)}"'

    return SOURCE_LINK.sub(rewrite, output)


def on_post_build(config):
    site, source = Path(config["site_dir"]), Path(config["docs_dir"])
    for path in sorted((site / "scripts").rglob("*")):
        if path.is_file() and path.suffix != ".html":
            target = site / "docs" / path.relative_to(site)
            target.parent.mkdir(parents=True, exist_ok=True)
            path.chmod((source / path.relative_to(site)).stat().st_mode)  # MkDocs drops the executable bit
            path.rename(target)
