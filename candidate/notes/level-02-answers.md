# PROJECT ATLAS Level 2 Questionnaire

## 1. Black Box Design
I chose a structured Markdown handover at `candidate/black-box/handover.md`. Markdown keeps verified facts, outdated claims, source evidence, workcell changes, implementation files, and open actions readable to a new engineer or AI without requiring a separate parser or database.

## 2. Contradictions Caught
Shift Alpha's 0.28 m baffle height and 0.36 m TCP clearance became outdated when MC-412 replaced the barrier with a 0.42 m barrier. REC-02 also does not prove that 0.80 is the maximum speed: the actual error response says the accepted `speedScale` range is `[0.05, 1]`. REC-06 contradicts Shift Beta's IK-failure theory because it records a transient `GRIPPER_SLIP_FAULT`, followed by a successful retry with only 9.4 mm XY error.

## 3. Optimization Hypothesis & Result
The Level 1 baseline was saved before optimization in `candidate/experiments/baseline_metrics.json`. The recorded six-scenario baseline was 10/12 runs passing, with average simulation time 10.65 s, average joint travel 11.8865 rad, average path length 2.3996 m, and average 11 commands; `efficiency_corridor` was 0/2. The current Level 2 validator reports 5/6 scenarios passing, but the corridor still fails, so a valid final before/after optimization result has **not yet been established**; the validator's current comparison is informational and must not be presented as a completed improvement.

## 4. Trade-Offs & Continuity
The route planner must balance obstacle clearance and reachability: raising transit height can clear the carried-object envelope but can also make IK unreachable or violate joint limits, so every segment must retain collision and joint-limit checks. The handover records the updated workcell geometry, sensor bounds, grasp/release constraints, IK seeding behavior, gripper-slip evidence, and unresolved tests so a fresh reader can continue without relying on the original shift authors.
