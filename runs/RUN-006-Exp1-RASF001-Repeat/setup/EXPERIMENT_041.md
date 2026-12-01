# E041 — preregistered exact independent repeat of RA-SF-001

## Question
Does E040's safety/feasibility separation reproduce under an independent visible-GUI reset with identical controller, profile initialization, algorithm parameters, monitor thresholds, and evaluation horizon?

## Frozen treatment
Exact replay of E040 candidate RA-SF-001. The sole learner change versus E037/E038 is physical-safety-only UNSAFE classification and the associated safety-risk statistic; feasibility remains separately logged and the existing SATURATED achieved-speed cap remains active. No gain, target, planner, controller, governor, safety threshold, or path edits.

## Conditions
Monza Low-Poly, Default, AV24/IAC; 724 bins; same corrected centerline and initial curvature-derived profile (8 m/s^2, 75 m/s cap); 15 m/s initial-speed argument; one no-write warm-up, then three scored laps. Shared controller and 1800 rpm downshift. Existing external monitor: 3.0 m hard lateral stop, 2.0 m warning, stability risk 0.50 above 5 m/s, 12 s telemetry timeout, planned stop after three valid scored laps.

## Preregistered pass criteria
Complete all three scored laps; zero off-track events and algorithm-induced hard stops; each scored-lap lateral P95 remains below the existing 1.20 m analysis eligibility screen; cumulative 3-lap time is within 1% of E040; no physical-risk false-UNSAFE classification among bins with feasibility risk >=1 and all physical channels <1; all 16 recorded topics exported and in-motion ROS frequencies verified. Repeatability is descriptive at n=2; passing does not establish a population-level performance advantage.

## Decision
If all criteria pass, RA-SF-001 may be frozen as the development candidate for long-horizon validation and fair matched-profile ALIM comparison. If any safety or completion criterion fails, preserve the run and return to E037/E038 as the simpler reference; do not tune from this validation run.
