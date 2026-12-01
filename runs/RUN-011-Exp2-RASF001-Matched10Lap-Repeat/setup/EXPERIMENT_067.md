# E067 preregistration — frozen RA-SF-001 independent repeat, 10 scored laps

**Role:** independent repeat of the frozen RA-SF-001 arm after E065. This is a reproduction run, not an algorithm change.

## Fixed protocol
- One visible foreground PAIRSim 8.3.4; Monza-LowPoly / Default / AV24-IAC / ROS / Default IAC; Hot Start on; Pitlane and Test Mode off.
- One zero-write warm-up lap, then 10 consecutive valid scored laps. Horizon fixed before motion.
- Same 724-bin initial profile as E040/E041/E042/E065/E066; SHA-256 of `v_mem_before` at 4 decimals: `975c1d2af4489d9678838601a229fd5ad708c8588fa9f583282b6a1ad8e36c44`.
- Frozen RA-SF-001 settings copied from E065: risk_adaptive + selective, target 0.50, epsilon 0.02, gains 0.15/0.15, low-risk threshold 0.20, tracking trend gate 0.02 m, minimum samples 8, lateral target 0.75 m, warm-up learning disabled.
- Shared controller/projection/stability settings copied from E065; v bounds 5–75 m/s, 8 m segments, projection on, stability governor enabled, feedforward 0.8 capped at 20%, downshift 1800 rpm.
- Incident ceiling SHA-256 `a8df05fa5a38fbc32e000593084261a82e21a6570b511ca161af922da79d75b1`. External safety monitor remains warning 2 m, pause 3 m, stability stop 0.50 above 5 m/s, telemetry timeout 12 s, startup grace 90 s; stop after 10 valid laps.
- Retain raw MCAP and all failures. Export the same 16 topics and require distance/time consistency before treating pace as valid.

## Pre-motion evidence
- `gui_preflight_preregistered.png` visibly shows Monza-LowPoly / Default / Default AV24 / Default IAC / ROS, Hot Start on, Pitlane/Test Mode off.
- Confirm exactly one visible PAIRSim, reset ROS daemon, verify simulation graph, wait for monitors, select GREEN in GUI and verify `/race_control.track_flag=1`.
