# Proposed physical validation

**Status**  No hardware data are available. This protocol separates the evidence a flight study would need from the completed simulations. It is a research plan. The simulated controller and localhost demo are unsuitable for direct aircraft deployment.

## Claims and evidence

| Question | First source of evidence | Outcome to report |
|---|---|---|
| Does the autopilot model anticipate a real braking response? | Single-aircraft logs matched to SITL references | Tracking delay, stopping-distance error, acceleration and jerk profiles with sensor uncertainty |
| Does the group maintain separation under ordinary flight? | Independent ground tracking of a nominal formation in a supervised test facility | Minimum body clearance, confidence bounds, downstream error and all aborts |
| Does the detector distinguish ordinary navigation from weaving? | Offline replay of recorded turns, gusts, position errors and benign manoeuvres | False removals per vehicle-hour and detection delay on labelled replay |
| Do severity, period and communication quality alter recovery? | Hardware-in-the-loop and replay of the same recordings with labelled perturbations | Miss rate by condition, recovery time, incorrect removals and communication cost |

## Before collecting data

1. Obtain site approval, qualified pilot oversight and an independent safety review. Document the permitted flight envelope and abort criteria for the actual aircraft. Keep the simulation thresholds separate from those limits.
2. Verify synchronized independent tracking, measured vehicle envelopes, an independent override, lost-link behaviour and logging on the bench. Validate each data channel against known motion. A range computed from simulated truth is unavailable in flight.
3. Freeze the controller version, firmware, endpoints, comparisons, exclusions and sample-size calculation before the confirmatory study. Separate calibration sessions from evaluation sessions. Use different days and wind conditions as blocks, pair by route and randomize controller order within blocks.
4. Keep induced faults, spoofing, loss of propulsion, emergency braking and radio outages in simulation or replay. Restrict any initial physical study to supervised nominal trajectories. Abort on loss of independent tracking, containment, communication or pilot confidence.

## Analysis

Use a session or independently randomized mission as the statistical unit. Report individual trajectories and include aborted trials. Account for body size, timestamp uncertainty and gaps between samples in clearance estimates. Log tracking and classification outcomes separately. Estimate uncertainty by resampling complete session blocks. For zero events in independent homogeneous trials the one-sided 95% binomial upper bound is 1 minus 0.05 raised to the power 1/n. Correlated trials require a different analysis.

Record firmware, parameters, site, airframe, payload, tracking system, wind, sensor uncertainty, pilot interventions, event times, mission outcomes and links to raw data. Publish the test plan and all exclusions with the results. Do not extrapolate nominal flights to fault tolerance or deployment safety.
