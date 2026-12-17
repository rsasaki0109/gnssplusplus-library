#!/usr/bin/env python3
"""Put the landing page at the root of the GitHub Pages site.

The Docs workflow builds MkDocs into <site>/docs/ and the browser GUI into
<site>/app/. This copies pages/ (the landing page and its images) to
<site>/ and, for every page of <site>/docs/, writes a redirect at its old
address (the docs used to be the site root), so links to
https://.../gnssplusplus-library/quickstart/ land on .../docs/quickstart/.

    python3 scripts/docs/assemble_pages_root.py --site site
"""

from __future__ import annotations

import argparse
import html
import shutil
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
PAGES_DIR = ROOT / "pages"

REDIRECT = """<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<title>Moved: {title}</title>
<link rel="canonical" href="{target}">
<meta http-equiv="refresh" content="0; url={target}">
<meta name="robots" content="noindex">
<script>location.replace({target_js} + location.search + location.hash);</script>
</head>
<body><p>The documentation moved to <a href="{target}">{target}</a>.</p></body>
</html>
"""


def copy_landing(site: Path) -> list[Path]:
    written = []
    for src in sorted(PAGES_DIR.rglob("*")):
        if src.is_dir() or src.name == "README.md":
            continue
        dst = site / src.relative_to(PAGES_DIR)
        if dst.exists():
            raise SystemExit(f"{dst} already exists: the landing page would overwrite it")
        dst.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(src, dst)
        written.append(dst)
    return written


def write_redirects(site: Path, docs_subdir: str) -> list[Path]:
    """A redirect at <site>/<page>/index.html for each <site>/docs/<page>/index.html."""
    docs = site / docs_subdir
    if not (docs / "index.html").is_file():
        raise SystemExit(f"no MkDocs site at {docs} (build it with: mkdocs build -d {docs})")
    written = []
    for page in sorted(docs.rglob("index.html")):
        rel = page.parent.relative_to(docs)
        if rel == Path("."):
            continue  # the docs home: the landing page links to it
        old = site / rel / "index.html"
        if old.exists():
            continue  # never shadow the GUI (app/) or the landing page
        # Relative target, so the stubs work under any host and base path.
        depth = len(rel.parts)
        target = "../" * depth + f"{docs_subdir}/{rel.as_posix()}/"
        old.parent.mkdir(parents=True, exist_ok=True)
        old.write_text(
            REDIRECT.format(
                title=html.escape(rel.as_posix()),
                target=html.escape(target),
                target_js=repr(target),
            ),
            encoding="utf-8",
        )
        written.append(old)
    return written


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--site", type=Path, required=True, help="site directory (MkDocs output under <site>/docs/)")
    ap.add_argument("--docs-subdir", default="docs")
    args = ap.parse_args()
    site = args.site.resolve()
    redirects = write_redirects(site, args.docs_subdir)
    landing = copy_landing(site)
    # GitHub Pages serves <site>/404.html for any missing address; MkDocs
    # writes its 404 page with absolute links (site_url), so it works there.
    not_found = site / args.docs_subdir / "404.html"
    if not_found.is_file() and not (site / "404.html").exists():
        shutil.copy2(not_found, site / "404.html")
    print(f"landing page: {len(landing)} files; redirects from the old docs addresses: {len(redirects)}")


if __name__ == "__main__":
    main()
