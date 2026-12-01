# E066-ALIM-MatchedProfile-10Lap-IntegrityRepeat-Monza-20261128-002 — post-run integrity audit

**Disposition:** 10/10 planned scored laps completed; monitor reached planned endpoint. Visible foreground GUI, single real PAIRSim instance. No headless/fake plant. Zero-write warm-up; no safety warning, off-track event, or safety/telemetry censoring. Raw MCAP retained.

## Integrity

- Scored LapSummary time range: 162.360–169.670 s; cumulative 10-lap time: 1648.890 s; best: 162.360 s; mean: 164.889 s.
- TrackPosition wrapped distance / track length: 0.999494–0.999878; GNSS geodesic distance / track length: 0.999089–0.999915; speed-integral / track length: 1.000382–1.001678; INS speed integral / GNSS distance: 1.001294–1.001763.
- LapSummary versus TrackPosition bag span maximum absolute difference: 0.0105 s. Bad timestamp intervals: 0 across scored laps.
- Monitor: 10 valid scored laps; 0 lateral warning samples; off-track count 0. The highest scored-lap lateral P95 is 0.900 m.
- In-motion topic-rate ranges across the scored window: GNSS 122.492–127.992 Hz, IMU 122.492–127.992 Hz, INS 122.492–128.000 Hz, vehicle data 97.992–102.494 Hz, TrackPosition 99.970–100.028 Hz.
- Initial v_mem contains 724 bins and is zero-write over warm-up (`v_mem_before` equals `v_mem_after`); 4-decimal checksum `975c1d2af4489d9678838601a229fd5ad708c8588fa9f583282b6a1ad8e36c44`. It matches E040/E041/E042/E065: True.
- Export contains 11 LapSummary messages: warm-up lap 0, scored laps 1–10, and a 1.92 s post-endpoint tail (lap 11) excluded from the scored metrics.

## Scored laps

| Lap | Time (s) | Mean actual speed (m/s) | Speed RMSE (m/s) | Lateral P95 (m) | Progress ratio | GNSS ratio | INS/GNSS |
|---:|---:|---:|---:|---:|---:|---:|---:|
| 1 | 169.670 | 34.154 | 3.213 | 0.756 | 0.999838 | 0.999333 | 1.001700 |
| 2 | 169.210 | 34.224 | 3.075 | 0.741 | 0.999615 | 0.999089 | 1.001294 |
| 3 | 167.290 | 34.644 | 3.404 | 0.774 | 0.999840 | 0.999440 | 1.001720 |
| 4 | 165.020 | 35.112 | 3.465 | 0.775 | 0.999494 | 0.999172 | 1.001734 |
| 5 | 163.950 | 35.336 | 3.601 | 0.795 | 0.999575 | 0.999312 | 1.001444 |
| 6 | 163.050 | 35.543 | 3.675 | 0.809 | 0.999878 | 0.999664 | 1.001417 |
| 7 | 163.040 | 35.542 | 3.754 | 0.794 | 0.999739 | 0.999668 | 1.001342 |
| 8 | 162.360 | 35.715 | 3.852 | 0.900 | 0.999704 | 0.999915 | 1.001763 |
| 9 | 162.800 | 35.591 | 3.959 | 0.812 | 0.999656 | 0.999371 | 1.001544 |
| 10 | 162.500 | 35.664 | 3.982 | 0.816 | 0.999745 | 0.999600 | 1.001517 |
