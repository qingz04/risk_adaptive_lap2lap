# E069 stop event audit (partial run; no ten-lap performance claim)

## Classification

E069 completed two scored laps, then the unchanged live safety monitor censored the third lap. The event is not an off-track event and not a timing or distance-integrity failure. The raw MCAP export contains all 16 requested topics. The independent stream audit shows lap 1 and lap 2 track progress, GNSS arc distance, TrackPosition speed integral, INS speed integral, and LapSummary time agree to about 0.1%; the partial lap 3 sources agree on about 22.6% of track length.

## Trigger

At Monza s=1276.8688 m (segment 159), the monitor recorded `r_stability=0.5516`, above the frozen 0.50 stop threshold, at 44.34 m/s, `beta=0.139 rad`, and yaw rate `-1.767 rad/s`. It paused the visible GUI. There were zero off-track events. Subsequent bag samples during stop latency show the instability worsening (risk and yaw rate rising); those samples are post-trigger, not a reason to reclassify the trigger.

## Matched-location context

`stop_event_cross_run_segment159.csv` compares lap 3 at the same 1250–1305 m window in E037/E038, E065/E067, E066/E068, and E069. E037/E038 and RA-SF crossed the 1276.9 m location at roughly 44.9–45.8 m/s with `r_stability` near zero and yaw rate near -0.15 rad/s; ALIM was slower there (~40.4–40.9 m/s). E069 was around 44.3 m/s but developed a much larger yaw/side-slip response. This is evidence of a real run-specific dynamic instability, not proof that the learner caused it. The exact-repeat run E070 is needed to determine reproducibility.

## Interpretation limits

The trigger is safety-critical evidence. Do not count the partial third lap, divide or rescale lap times, relax the threshold, or claim ten-lap performance from E069. Keep its first two valid lap summaries available as descriptive prefix data only. No algorithm or shared controller was modified in response.
