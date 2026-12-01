# E071 lap-8 stability-stop audit

- The unchanged monitor paused the visible simulator at 2026-11-29 16:56:29.166551 UTC, lap 8, s=3450.165 m, segment 431.
- Trip values: r_stability=0.83435 > 0.50, beta=-0.18342 rad (-10.51 deg), yaw rate=1.41119 rad/s, speed=54.713 m/s. r_tracking=0.00031, r_actuator=0.00012, r_feasibility=0.
- Nearest track-position sample (1.54 ms later): s=3454.124 m, lateral=-0.0082 m, heading error=0.2080 rad, speed=54.220 m/s, v_cmd=45.523 m/s, v_mem=46.265 m/s.
- Nearest INS sample (0.30 ms): vx=53.255 m/s, vy=-10.518 m/s, yaw=1.490 rad/s. This is a dynamic-risk event despite near-zero instantaneous lateral offset; edge clearance is unavailable.
- Nearest vehicle-input sample (0.20 ms): throttle command 0, brake command 9000, steering command -25.69; measured normalized brake fraction was 0.992 and throttle 0.023. The controller was braking hard as the event developed.
- First seven valid scored laps remain eligible; lap 8 is partial and excluded from cumulative scoring. Source-stream distance audit is reported separately in lap_time_integrity.csv. All raw topics are preserved.
- This event does not reproduce E069's earlier stop location (s=1276.9 m) and therefore is not the same local event; it is a second instability stop in a separate corridor. No threshold or algorithm change is made.
