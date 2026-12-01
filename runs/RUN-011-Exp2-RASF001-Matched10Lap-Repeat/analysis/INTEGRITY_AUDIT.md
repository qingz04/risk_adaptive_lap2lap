# E067-RASF001-MatchedProfile-10Lap-IndependentRepeat-Monza-20261129-001 — post-run integrity audit

**Disposition:** 10/10 planned scored laps completed. The visible foreground GUI and one simulator were used. Zero-write warm-up. No off-track or hard safety/telemetry stop; lateral warnings stayed below 3 m. The startup stability signal at <5 m/s was held below the monitor speed gate. Raw MCAP retained.

## Integrity

- Time range 161.610–169.719 s; 10-lap cumulative 1643.559 s; best 161.610 s; mean 164.356 s.
- TrackPosition wrapped-distance ratio 0.999324–0.999972; GNSS geodesic ratio 0.999105–1.000144; speed-integral ratio 1.000456–1.001850; INS/GNSS distance ratio 1.001337–1.001794.
- LapSummary and TrackPosition bag-span max difference 0.0107 s; bad timestamp intervals 0.
- Safety monitor recorded 10 valid laps, 555 warning samples, and zero off-track events. Maximum warning amplitude 2.555 m.
- In-motion topic-rate ranges: GNSS 120.986–129.014 Hz, IMU 120.986–129.014 Hz, INS 121.486–128.514 Hz, vehicle data 96.989–103.012 Hz, TrackPosition 99.983–100.017 Hz.
- Warm-up snapshot 724 bins, zero-write; four-decimal initial v_mem checksum `975c1d2af4489d9678838601a229fd5ad708c8588fa9f583282b6a1ad8e36c44`. Matches E040/E041/E042/E065/E066: True.
- Eleven LapSummary messages include warm-up lap 0 and 10 scored laps; post-endpoint 1.92 s tail is excluded from lap metrics.

## Scored laps

| Lap | Time (s) | Mean actual speed (m/s) | Speed RMSE (m/s) | Lateral P95 (m) | Progress ratio | GNSS ratio | INS/GNSS |
|---:|---:|---:|---:|---:|---:|---:|---:|
| 1 | 169.719 | 34.124 | 3.169 | 0.741 | 0.999524 | 0.999105 | 1.001352 |
| 2 | 161.610 | 35.864 | 3.347 | 1.146 | 0.999770 | 0.999856 | 1.001356 |
| 3 | 161.760 | 35.829 | 3.329 | 0.961 | 0.999842 | 0.999536 | 1.001634 |
| 4 | 163.020 | 35.539 | 3.382 | 1.063 | 0.999479 | 0.999455 | 1.001337 |
| 5 | 163.590 | 35.426 | 3.468 | 1.125 | 0.999551 | 0.999426 | 1.001681 |
| 6 | 164.590 | 35.237 | 3.606 | 1.179 | 0.999972 | 1.000144 | 1.001705 |
| 7 | 163.610 | 35.415 | 3.425 | 0.993 | 0.999666 | 0.999525 | 1.001401 |
| 8 | 165.110 | 35.106 | 3.685 | 1.027 | 0.999572 | 0.999498 | 1.001794 |
| 9 | 165.500 | 35.012 | 3.445 | 1.081 | 0.999324 | 0.999240 | 1.001734 |
| 10 | 165.050 | 35.107 | 3.944 | 1.009 | 0.999678 | 0.999494 | 1.001466 |
