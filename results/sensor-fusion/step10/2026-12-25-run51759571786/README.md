# Step-10 Monte Carlo campaign at 250 Hz, 2026-12-25

`seeds.csv` has one row per flight: cases 11, 12, 13.3 and 13.4, seeds 1–50
each, 200 flights, all completed.

| | |
|---|---|
| Run | [51759571786](https://github.com/onurtuncer/Hemerion/actions/runs/51759571786), `step10-monte-carlo.yml`, Linux |
| Hemerion | `e8b7188f362eef8d828026a293b747ebd8adec17` |
| Aetherion | 0.21.0, `b1c876ec05441f1ca12ad08b4604ab3709ff984d` |
| Settings | IMU 250 Hz, GNSS 10 Hz, 4 ms step, W20 8 m/s, no magnetometer, no gate, no GNSS latency |
| Window | second half of each flight: 100–200 s (11, 12), 120–240 s (13.3, 13.4) |

- The rows are the "Per run" tables in the logs of the twenty flight jobs,
  unchanged. Units: m, m/s and degrees; `*_nees` and `nis_*` are means over
  the window or the flight.
- The run's `step10-summary` artifact holds the workflow's own tables from 10 s
  on, with the share of samples in the 50-run band, and `judge_navigation.py`'s
  verdict. **They are not evaluated here.**

Reading: `doc/explanation/gnc_navigation.rst`, "Fifty seeds at 250 Hz".
