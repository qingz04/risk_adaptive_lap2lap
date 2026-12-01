# E064 safety-censored run review

Outcome: external monitor stopped the real-GUI run during the zero-write warm-up, before any valid lap; no LapSummary was recorded. Raw MCAP and 16 topic exports are retained. This is a failure/censoring record, not an ALIM performance result.

Monitor trigger: 2026-11-29T04:14:23.076824+00:00; s=5746.815 m, segment 718, v=54.152 m/s, r_stability=0.872 > 0.50, beta=-0.1894 rad, yaw rate=2.0045 rad/s. The paired TrackPosition at that timestamp was lap 0 (invalid warm-up), lateral=0.167 m, s=5746.815 m.
Independent raw corroboration at the same time: IMU gyro z=2.0045 rad/s (bag offset -0.0030 s); INS vx=53.134, vy=-10.184 m/s (offset -0.0032 s), whose atan2(vy,vx)=-0.1894 rad, matching the logged beta to <1e-4 rad.
After the monitor stop began, raw sensors and the control stack continued briefly while the GUI pause command took effect; later risk/profile/position tails include extreme values and held TrackPosition fields. Those post-trigger tails are excluded from the physical-event interpretation.

Decision: classify as a genuine transient vehicle-stability event, not a timestamp/GNSS/INS integrity failure. Preserve unchanged thresholds. Continue to the preregistered frozen RA-SF comparison, with the same initial profile/controller/monitor; do not modify either learner from this one censored warm-up.
