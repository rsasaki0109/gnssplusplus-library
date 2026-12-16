# Sky forecast broadcast ephemerides

`brdc_2024205_thin.nav`: multi-GNSS broadcast ephemerides (GPS, GLONASS,
Galileo, BeiDou, QZSS) of 2024-07-23 (day 205, GPS week 2324), thinned with
`scripts/signal/thin_rinex_nav.py --kepler-hours 4 --glonass-hours 1` from
the IGS merged daily file `BRDC00IGS_R_20242050000_01D_MN.rnx`
(https://igs.bkg.bund.de/root_ftp/IGS/BRDC/2024/205/). Source: International
GNSS Service (IGS) broadcast navigation data, made openly available by the
IGS.

It is the satellite sky of `gnss city-visibility` in the browser sky
forecast (`web/sky.html`, `docs/city_visibility.md`): for whole-day
visibility, one Keplerian record per satellite every 4 hours and one GLONASS
record per hour are enough.
