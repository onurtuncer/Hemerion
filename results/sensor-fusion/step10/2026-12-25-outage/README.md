# Loss of GNSS after 60 s, 50 seeds, 2026-12-25

`seeds.csv` has one row per flight of the batch case `11-outage`: check-case 11
with GNSS for 60 s, then 140 s without. All 50 completed.

| | |
|---|---|
| Flown | on a Linux workspace, not on GitHub: `scripts/run_navigation_batch.py --case 11-outage --seeds 1-50` |
| Hemerion | host and GNC FMU as of `280a09da1849e46ae3fc92de8ccc688331360f51` |
| Aetherion | 0.21.0, `b1c876ec05441f1ca12ad08b4604ab3709ff984d` |
| Settings | IMU 250 Hz, GNSS 10 Hz, 4 ms step, W20 8 m/s, no magnetometer, no gate |
| Window | 10 s to 200 s |

`judge_navigation.py`: **PASS**, every criterion. Units: m, m/s and degrees;
`*_nees` are means over the window, `nis_*` over the flight.

Reading: `doc/explanation/gnc_navigation.rst`, "When the estimate is valid".
