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

`img/og-*.jpg` are the link preview cards (1200×630, Open Graph and X
`summary_large_image`) that `web/sky.html`, `prop.html`, `spoof.html` and this
page name in `og:image`. Remake them after a visible change to a demo:

```bash
python3 wasm/assemble_site.py --dist build-wasm/wasm/dist --out build-wasm/site/app
node scripts/docs/make_og_cards.mjs build-wasm/site pages/img
```
