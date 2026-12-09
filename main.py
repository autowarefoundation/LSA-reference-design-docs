"""Macros of the site, for the mkdocs-macros plugin."""

import html
import os
import re
from pathlib import Path

import jinja2


def define_env(env):
    @env.macro
    @jinja2.pass_context
    def diagram(context, path, caption=""):
        """Put an SVG diagram into the page, so that the theme colors apply to it.

        The diagram style is the one of the Autoware documentation. See
        https://github.com/autowarefoundation/autoware-documentation/blob/main/tools/diagrams/README.md
        """
        page = context["page"]
        docs_dir = Path(env.conf["docs_dir"])
        svg = (docs_dir / os.path.dirname(page.file.src_path) / path).read_text(encoding="utf-8")
        # The fallback style and definitions are for viewers outside the site, for example GitHub.
        svg = re.sub(r'<(style|defs) data-aw-standalone="">.*?</\1>', "", svg, flags=re.DOTALL)
        svg = re.sub(r"<\?xml[^>]*\?>|<!--.*?-->", "", svg, flags=re.DOTALL)
        svg = re.sub(r">\s+<", "><", svg.strip())
        svg = re.sub(r"\s*\n\s*", " ", svg)
        figcaption = f"<figcaption>{html.escape(caption)}</figcaption>" if caption else ""
        return f'<figure class="aw-diagram">{svg}{figcaption}</figure>'
