# Site landing page

`index.html` and `img/` become the root of the GitHub Pages site
(<https://rsasaki0109.github.io/gnssplusplus-library/>). The Docs workflow
builds MkDocs into `site/docs/` and the browser GUI into `site/app/`, then
runs `scripts/docs/assemble_pages_root.py --site site`. That copies this
directory (without this README) to `site/` and writes a redirect at every
old docs address (`/quickstart/` → `/docs/quickstart/`).

The page is self-contained: no requests to other sites. `img/*.jpg` are
screenshots of the demo pages (`web/sky.html`, `prop.html`, `spoof.html`,
`logcheck.html`, `simulator.html`) and
of the GUI, taken from the assembled site at 1280 px wide; `antennas.jpg`, `drone.jpg` and `echo.jpg` show only the 3D scene of
their page, `imu.jpg` the verdict and charts. `attitude_overview_ja.mp4` (with its poster) is the Japanese version of `docs/attitude_overview.mp4`, made with
`scripts/promo/overview/`; the English page plays the one under `docs/`.

`img/og-*.jpg` are the link preview cards (1200×630, Open Graph and X
`summary_large_image`) that `web/sky.html`, `prop.html`, `spoof.html`, `logcheck.html`, `simulator.html`, `attitude.html`, `antennas.html`, `drone.html`, `echo.html`, `imu.html` and this
page (`og-home.jpg`) name in `og:image`. Remake them after a visible change to a demo:

```bash
python3 wasm/assemble_site.py --dist build-wasm/wasm/dist --out build-wasm/site/app
node scripts/docs/make_og_cards.mjs build-wasm/site pages/img [name ...]   # all cards, or e.g. simulator
```

`scripts/docs/make_promo_video.mjs` records a vertical promo video
(1080×1920, about 27 s, Japanese and English) of three demos (visibility, propagation, spoofing) for posting
on X or Shorts. It steps a paused page clock one frame at a time, so the output
does not depend on the machine's speed. It needs ffmpeg; the videos are not
committed.

```bash
node scripts/docs/make_promo_video.mjs build-wasm/site build-wasm/promo ja en
node scripts/docs/make_promo_video.mjs build-wasm/site build-wasm/promo --story logcheck ja en   # the log check page, about 23 s
node scripts/docs/make_promo_video.mjs build-wasm/site build-wasm/promo --story simulator ja en  # the signal simulator page, about 31 s
```
