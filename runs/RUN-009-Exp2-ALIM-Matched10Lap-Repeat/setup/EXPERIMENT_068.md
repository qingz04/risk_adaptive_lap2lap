# E068 preregistration — frozen ALIM independent repeat, 10 scored laps

**Role:** second integrity-valid ALIM arm, providing an independent repeat of E066. No learner, controller, profile or safety changes.

## Fixed protocol
- One foreground visible PAIRSim 8.3.4; Monza-LowPoly / Default / AV24-IAC / ROS / Default IAC; Hot Start on; Pitlane and Test Mode off.
- One zero-write warm-up, then 10 scored valid laps; horizon fixed before motion.
- Exact initial 724-bin velocity memory shared with E040/E041/E042/E065/E066/E067; 4-decimal v_mem SHA-256 `975c1d2af4489d9678838601a229fd5ad708c8588fa9f583282b6a1ad8e36c44`.
- Frozen ALIM copied from E066: `alim_fuzzy`, `naive`, initial A_lim 8 m/s², bounds 1–17 m/s², a1 4.5, a2 0.2666666667, error scale 0.5, buffer 0.35 s, steering ratio 15.015, minimum samples 1, attribution gate off, learning starts at lap 2.
- Frozen shared stack: v_min=5, v_max=75 m/s, 8 m segment length, post-envelope projection on, unchanged stability governor; positive feedforward 0.8 capped at 20%; downshift 1800 rpm.
- Incident-ceiling SHA-256 `a8df05fa5a38fbc32e000593084261a82e21a6570b511ca161af922da79d75b1`. Monitor warning 2 m, pause 3 m, stability stop 0.50 above 5 m/s, telemetry timeout 12 s, startup grace 90 s; stop after 10 valid laps.
- Record the same 16 raw topics. Preserve every failure and raw MCAP; require consistency audit before pace use.

## Pre-motion evidence
- Visible scenario screenshot: Default scenario, Default AV24, Default IAC, ROS, Monza-LowPoly, Hot Start on, Pitlane/Test Mode off.
- Confirm one PAIRSim, reset ROS daemon, verify graph, monitors ready, and GUI GREEN confirmed by track_flag=1.
