# Phone logs for the interference check

Text logs of Google's GnssLogger app, shortened: 220 s and 150 s, the first band
only, and only the columns the check reads (rates and C/N0 rounded).

| File | What it is | Source |
| --- | --- | --- |
| `pixel5a_spoof.txt` | A phone in an anechoic chamber. False GPS L1 signals, 1 km north of the true ones and 25 dB stronger, start about 95 s in and take it over. | `dev-pixel5_scenario-spoof_run-02.txt`, Argo and Closas, doi:10.5281/zenodo.22289148, CC BY 4.0 |
| `bus_normal.txt` | A phone on a bus in ordinary traffic; no attack known. | `BUS/gnss_log_2024_10_14_09_08_08.txt`, Medina and Lohan, doi:10.5281/zenodo.14712684, CC BY 4.0 |

`web/logcheck.html` offers both as examples. `web/test/web_app.test.mjs` and
`tests/test_report_interference_check.py` check them.
