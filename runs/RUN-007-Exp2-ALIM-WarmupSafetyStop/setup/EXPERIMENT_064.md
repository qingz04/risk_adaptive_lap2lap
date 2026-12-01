# E064 preregistration — integrity-verified matched-profile ALIM, 10 scored laps

**Role:** first formal ALIM arm after independent stream/time integrity gate E062 passed. This run replaces no prior run; E042 remains intact and pace-ineligible.

## Protocol
- Real visible PAIRSim 8.3.4, one instance; Monza-LowPoly / Default / AV24-IAC / ROS / Default IAC; Hot Start on; Pitlane and Test Mode off.
- One zero-write warm-up lap, then 10 consecutive valid scored laps. The evaluation horizon is fixed at 10 before observing E063 outcomes.
- Exact frozen ALIM transfer command copied from E042: alim_fuzzy, naive, A_lim initial 8 m/s², bounds 1–17, a1=4.5, a2=0.2666666667, error scale 0.5, buffer 0.35 s, steering ratio 15.015, min samples 1, attribution gate false, native start lap 2.
- Shared frozen controller, projection, stability governor, 1800 rpm downshift, incident ceiling, profile and safety monitor remain as in E042/E040/E041. No algorithm, controller or safety threshold changes.
- Initial 724-bin v_mem profile checksum at CSV precision: d29635ef4533e80dc635d3a5f6234968c7d87a2b0f2d5a9eaf5583ddbd52854e, exactly equal across E040, E041, E042 and E062.
- Incident ceiling SHA-256: a8df05fa5a38fbc32e000593084261a82e21a6570b511ca161af922da79d75b1.

## Integrity gate E062
- Visible GUI GREEN selected and confirmed by RaceControl track_flag=1.
- Full scored lap 1: LapSummary 169.81024 s; TrackPosition bag span 169.79980 s (difference 0.01044 s).
- Track progress 5786.62 m / 5788.28 m; GNSS geodesic 5783.93 m; raw INS observed-only integral 5791.27 m; TrackPosition speed integral 5791.97 m.
- INS/GNSS distance ratio 1.00127; INS dense time coverage 99.9925%; max raw INS interval 0.0612 s; max GNSS interval 0.0760 s; no gaps >0.5 s.
- Header minus bag medians: TrackPosition -0.074 ms, INS -0.031 ms, GNSS -0.020 ms. LapSummary header-bag -1.61 ms; safety-monitor completion event was 1.65 ms after LapSummary header.
- GUI endpoint timer was 1.53 s beyond the last LapSummary when the external stop reached the pause overlay; the simulator timer continued during the pause command latency. It is retained as a stop-latency observation; official lap durations remain LapSummary/bag aligned.

## Stop and preservation
- External monitor: warning 2 m, lateral pause 3 m, stability-risk pause 0.50 above 5 m/s, telemetry timeout 12 s, startup grace 90 s, stop after 10 valid laps.
- Keep all warnings, censoring, failures, raw MCAP and exports. Any startup/integrity problem is retained and not retried indefinitely.
