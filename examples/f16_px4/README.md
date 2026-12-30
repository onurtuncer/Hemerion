# F-16 with PX4 on Hemerion's sensors

`f16_px4.py` flies Aetherion's F-16 with unmodified PX4 SITL on the IMU, barometer, GNSS and magnetometer samples that Hemerion's
drivers decode, and compares PX4's EKF2 and Hemerion's `NavigationFilter` with the truth.

| File | Purpose |
|---|---|
| `f16_px4.py` | One flight: Aetherion's PX4 probe with Hemerion's sensors in place of its ideal ones |
| `sensor_chain.py` | The sensor FMUs and the GNC FMU as one Python object |
| `fly_bridge.py` | The same flight through Aetherion's `aetherion_px4_bridge`, without the filter comparison |
| `hemerion_sensors.json` | Hemerion's sensors as the bridge's profile describes them |
| `compare_filters.py` | Errors of both filters for a recorded run |

How to run it: `doc/how-to/fly_f16_with_px4.rst` and `doc/how-to/fly_f16_with_px4_bridge.rst`. Results: `doc/explanation/gnc_navigation.rst`.
