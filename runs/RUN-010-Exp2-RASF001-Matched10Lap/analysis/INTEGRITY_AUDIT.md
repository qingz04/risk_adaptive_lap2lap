# E065-RASF001-MatchedProfile-10Lap-Frozen-Monza-20261128-001 — post-run integrity audit

**Disposition:** 10 scored valid laps completed at the planned endpoint. The GUI was foreground and single-instance; no headless or fake plant. Raw MCAP retained. Warm-up was zero-write. No safety pause, off-track event, or telemetry stop; lateral warnings stayed below the 3 m pause line.

## Timing and distance integrity

- Scored LapSummary times span 161.690–169.620 s; 10-lap cumulative time 1642.750 s; best 161.690 s; mean 164.275 s.
- For all scored laps, TrackPosition wrapped-distance / track-length ratios: 0.999401–0.999872; GNSS geodesic ratios: 0.999201–0.999597; TrackPosition speed-integral ratios: 1.000878–1.001302; INS-speed / GNSS-distance ratios: 1.001386–1.001771.
- Every scored LapSummary agrees with TrackPosition bag span within 0.0105 s. There are no bad timestamp intervals in scored laps.
- The monitor observed 10 valid scored laps and 233 lateral-warning samples; largest warning was 2.336 m. Off-track count was zero for every scored lap.
- In-motion topic-rate ranges over the 10 scored laps: GNSS 122.481–128.006 Hz, IMU 122.481–128.006 Hz, INS 122.481–128.004 Hz, vehicle data 97.495–102.505 Hz, TrackPosition 99.984–100.014 Hz.
- Initial 724-bin v_mem snapshot is identical before and after warm-up; 4-decimal v_mem hash: `975c1d2af4489d9678838601a229fd5ad708c8588fa9f583282b6a1ad8e36c44`. This hash exactly matches E040, E041, and E042.
- The analysis export includes 11 LapSummary messages; lap 0 is warm-up and lap 11 is a 1.92 s post-endpoint tail. Neither is included in the 10 scored-lap metrics.

## Scored laps

| Lap | Time (s) | Mean actual speed (m/s) | Speed RMSE (m/s) | Lateral P95 (m) | Progress ratio | GNSS ratio | INS/GNSS |
|---:|---:|---:|---:|---:|---:|---:|---:|
| 1 | 169.620 | 34.158 | 3.162 | 0.757 | 0.999872 | 0.999493 | 1.001386 |
| 2 | 161.690 | 35.845 | 3.303 | 1.149 | 0.999431 | 0.999471 | 1.001716 |
| 3 | 161.700 | 35.843 | 3.310 | 0.994 | 0.999858 | 0.999498 | 1.001683 |
| 4 | 164.020 | 35.327 | 3.466 | 1.025 | 0.999444 | 0.999282 | 1.001644 |
| 5 | 164.040 | 35.321 | 3.523 | 1.013 | 0.999667 | 0.999493 | 1.001394 |
| 6 | 164.150 | 35.312 | 3.736 | 1.004 | 0.999783 | 0.999597 | 1.001706 |
| 7 | 163.110 | 35.524 | 3.476 | 1.094 | 0.999401 | 0.999201 | 1.001735 |
| 8 | 163.450 | 35.451 | 3.658 | 1.139 | 0.999604 | 0.999488 | 1.001459 |
| 9 | 165.650 | 34.990 | 3.654 | 1.104 | 0.999635 | 0.999457 | 1.001771 |
| 10 | 165.320 | 35.054 | 3.713 | 1.150 | 0.999810 | 0.999532 | 1.001541 |
