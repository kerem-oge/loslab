# PX4 flight data

Source: public logs on [PX4 Flight Review](https://logs.px4.io/browse), license **CC-BY PX4**.

| Flight | Log | Vehicle | Flight modes | Airborne | Body rate (roll+pitch RMS) |
| --- | --- | --- | --- | --- | --- |
| A — calm | [b4acb0dc-7d15-4e4c-a7d1-03f609f2ef5a](https://logs.px4.io/plot_app?log=b4acb0dc-7d15-4e4c-a7d1-03f609f2ef5a) | Quadrotor (airframe 4055), PX4_FMU_V4, PX4 v1.12.3 | Loiter, Offboard, Land | 11.1 min | 5.4 °/s |
| B — aggressive | [512c05ec-b926-40a3-8d36-44e58e537bf8](https://logs.px4.io/plot_app?log=512c05ec-b926-40a3-8d36-44e58e537bf8) | Generic Quadcopter, MICOAIR_H743_V2, PX4 v1.24.0 | Altitude, Position, Follow Target, RTL | 2.1 min | 36.5 °/s |

- Gyro sample rate in `sensor_combined`: flight A ~200 Hz, regular; flight B ~222 Hz median,
  with gaps (mean ~163 Hz). The simulation interpolates on the timestamps, so the gaps are handled.
- `*_gyro_airborne.npz`: `sensor_combined.gyro_rad` (rad/s), takeoff to landing only
  (`vehicle_land_detected`); produced from the .ulg file by `experiments/e4_px4_montecarlo.py`.
- The raw `.ulg` files are not included in the repo (`.gitignore`). To regenerate, download them
  from the log page on Flight Review ("Download → Log File") and put them in this folder.
- `docs/index.html` embeds a 60 s excerpt of each flight, downsampled to 100 Hz.
