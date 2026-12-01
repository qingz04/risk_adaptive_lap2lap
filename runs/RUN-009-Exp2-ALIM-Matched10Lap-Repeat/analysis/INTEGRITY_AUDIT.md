# E068-ALIM-MatchedProfile-10Lap-IndependentRepeat-Monza-20261129-001 — post-run integrity audit

**Disposition:** 10/10 planned scored ALIM laps completed. Foreground visible PAIRSim, one instance, no headless/fake plant. Zero-write warm-up. No lateral warning, off-track, or safety/telemetry stop. The registered horizon ended normally; full MCAP retained.

## Integrity

- LapSummary times: 162.430–169.950 s; 10-lap cumulative 1650.840 s; best 162.430 s; mean 165.084 s.
- TrackPosition wrapped-distance ratio 0.999472–0.999931; GNSS geodesic ratio 0.999066–0.999726; speed-integral ratio 1.000488–1.001165; INS/GNSS distance ratio 1.001154–1.001749.
- LapSummary vs TrackPosition bag-span max difference 0.0106 s; bad timestamp intervals 0.
- Monitor: 10 valid scored laps, 0 warning samples, zero off-track; highest scored-lap lateral P95 0.819 m.
- In-motion topic-rate ranges: GNSS 121.998–128.000 Hz, IMU 121.998–128.000 Hz, INS 121.998–128.000 Hz, vehicle data 97.499–102.500 Hz, TrackPosition 99.989–100.013 Hz.
- The 724-bin initial v_mem is zero-write over warm-up. Four-decimal checksum `975c1d2af4489d9678838601a229fd5ad708c8588fa9f583282b6a1ad8e36c44` matches all six reference runs E040/E041/E042/E065/E066/E067: True.
- Export contains warm-up lap 0, scored laps 1–10 and a 1.92 s post-endpoint tail (lap 11), excluded from scored statistics.

## Scored laps

| Lap | Time (s) | Mean actual speed (m/s) | Speed RMSE (m/s) | Lateral P95 (m) | Progress ratio | GNSS ratio | INS/GNSS |
|---:|---:|---:|---:|---:|---:|---:|---:|
| 1 | 169.790 | 34.131 | 3.193 | 0.762 | 0.999773 | 0.999333 | 1.001749 |
| 2 | 169.950 | 34.079 | 3.210 | 0.796 | 0.999472 | 0.999066 | 1.001423 |
| 3 | 167.320 | 34.626 | 3.433 | 0.760 | 0.999889 | 0.999467 | 1.001358 |
| 4 | 165.140 | 35.094 | 3.512 | 0.801 | 0.999842 | 0.999462 | 1.001676 |
| 5 | 164.210 | 35.281 | 3.650 | 0.811 | 0.999596 | 0.999297 | 1.001493 |
| 6 | 163.490 | 35.450 | 3.719 | 0.804 | 0.999728 | 0.999501 | 1.001665 |
| 7 | 163.020 | 35.543 | 3.782 | 0.812 | 0.999475 | 0.999249 | 1.001668 |
| 8 | 162.730 | 35.612 | 3.920 | 0.802 | 0.999788 | 0.999594 | 1.001481 |
| 9 | 162.760 | 35.607 | 3.983 | 0.808 | 0.999579 | 0.999442 | 1.001660 |
| 10 | 162.430 | 35.671 | 3.983 | 0.819 | 0.999931 | 0.999726 | 1.001154 |
