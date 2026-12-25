"""MkDocs hook of the public edition (mkdocs.public.yml).

GitHub Pages offers source files as downloads. Point those links at the same file on github.com, where the browser
shows it with colours and line numbers.
"""
import re
from urllib.parse import urljoin

SITE = "https://dghieuk56yd1.github.io/ros2-algorithm-masterbook/"
FILES = "https://github.com/dghieuk56yd1/ros2-algorithm-masterbook/blob/main/"
SOURCE_LINK = re.compile(r'href="([^":#?]+\.(?:py|sh|cpp|h|xml|yaml|service|rules|action|cfg|txt))"')


def on_post_page(output, page, config):
    def rewrite(match):
        target = urljoin(SITE + page.url, match[1])
        return f'href="{target.replace(SITE, FILES, 1)}"'

    return SOURCE_LINK.sub(rewrite, output)
