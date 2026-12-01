# E066 preregistration — frozen ALIM, matched profile, 10 scored laps

**Role:** first integrity-valid ALIM comparison after E064 was safety-censored before its first scored lap. E042 remains an integrity-anomalous attempt and is not used as a pace result. E066 is an independent ALIM run; it is not an algorithm adjustment.

## Fixed protocol
- One visible PAIRSim 8.3.4 instance; foreground GUI; Monza-LowPoly / Default / AV24-IAC / ROS / Default IAC; Hot Start on; Pitlane and Test Mode off.
- One zero-write warm-up lap followed by 10 consecutive valid scored laps. Evaluation window fixed before motion.
- Same 724-bin initial velocity memory as E040/E041/E042/E065 at CSV precision; SHA-256 of `v_mem_before` values rounded to 4 decimals: `975c1d2af4489d9678838601a229fd5ad708c8588fa9f583282b6a1ad8e36c44`.
- ALIM frozen transfer: `alim_fuzzy`, `naive`, A_lim initial 8 m/s², bounds 1–17, a1=4.5, a2=0.2666666667, error scale 0.5, buffer 0.35 s, steering ratio 15.015, min samples 1, attribution gate off, learning start lap 2.
- Shared controller/projection/stability settings frozen: v_min=5, v_max=75 m/s, segment 8 m, post-envelope kinematic projection on, stability governor enabled (risk 0.18 internal trigger, min speed 15 m/s, start 16 m, horizon 48 m, base factor 0.92, max reduction 20%), positive acceleration feedforward 0.8 capped at 20%, downshift 1800 rpm.
- Incident speed ceiling SHA-256: `a8df05fa5a38fbc32e000593084261a82e21a6570b511ca161af922da79d75b1`.
- External safety monitor unchanged: lateral warning 2 m, pause at 3 m, stability-risk pause 0.50 above 5 m/s, telemetry timeout 12 s, startup grace 90 s; stop after 10 valid laps.
- Expected bag contains same 16 source topics as E065. Preserve full MCAP and any censored/failed outputs; no rescaling or pace result from partial laps.

## Pre-motion checks
- GUI screenshot at `gui_preflight_preregistered.png` shows the required scene, vehicle, sensor, control and Hot Start setup; Pitlane/Test Mode are off.
- One visible PAIRSim, ROS daemon reset, `/PAIRSIM` and `/RobotecGPULidar` graph checked before ROS startup.
- Green must be visibly selected and `/race_control.track_flag == 1` before the car moves.
