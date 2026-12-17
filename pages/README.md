# Site landing page

`index.html` and `img/` become the root of the GitHub Pages site
(<https://rsasaki0109.github.io/gnssplusplus-library/>). The Docs workflow
builds MkDocs into `site/docs/` and the browser GUI into `site/app/`, then
runs `scripts/docs/assemble_pages_root.py --site site`. That copies this
directory (without this README) to `site/` and writes a redirect at every
old docs address (`/quickstart/` → `/docs/quickstart/`).

The page is self-contained: no requests to other sites. `img/*.jpg` are
screenshots of the demo pages (`web/sky.html`, `prop.html`, `spoof.html`) and
of the GUI, taken from the assembled site at 1280 px wide.
