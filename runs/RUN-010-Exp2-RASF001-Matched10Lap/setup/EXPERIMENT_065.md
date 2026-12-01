# E065 preregistration — frozen RA-SF-001, matched-profile 10-lap arm

**Question:** under the same Monza profile, vehicle, shared controller, incident envelope and fixed safety monitor as E064 ALIM, what is frozen RA-SF-001's ten-lap behavior?

## Protocol
- Real visible PAIRSim 8.3.4; one Monza-LowPoly / Default / AV24-IAC / ROS / Default-IAC instance; Hot Start enabled, Pitlane/Test Mode disabled.
- One zero-write warm-up and 10 consecutive valid scored laps. Horizon fixed before any scored outcome.
- Frozen RA-SF-001 from E040/E041: RiskAdaptive 0.15 safety/feasibility separation, selective memory, target 0.50, epsilon 0.02, low-risk log gain 0.15, low-risk threshold 0.20, trend gate 0.02 m, min samples 8, lateral target 0.75 m, warm-up updates disabled.
- Same initial 724-bin profile as the ALIM/E062 gate: canonical rounded-value SHA-256 d29635ef4533e80dc635d3a5f6234968c7d87a2b0f2d5a9eaf5583ddbd52854e (E040/E041/E042/E062 exact match).
- Shared stack is copied unchanged from E041: Monza centerline, 15 m/s startup, 5-75 m/s bounds, 8 m bins, one-sided projection, stability governor, 0.8 positive-acceleration feedforward capped at20%, 1800 rpm downshift and same controller.
- Incident speed ceiling SHA-256: a8df05fa5a38fbc32e000593084261a82e21a6570b511ca161af922da79d75b1.

## Fixed safety / validity
External monitor: 2 m warning, 3 m lateral pause, stability-risk pause 0.50 above 5 m/s, telemetry timeout 12 s, startup grace 90 s, stop after 10 valid laps. No threshold relaxation. Preserve censored runs and all logs/raw data; export all 16 topics.

E064 ALIM was safety-censored in warm-up with raw INS/IMU corroboration; the event is retained. E065 runs the frozen candidate without changing the ALIM settings or shared safety gate, enabling a direct descriptive robustness comparison.
