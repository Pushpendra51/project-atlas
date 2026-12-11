# ATLAS-6R Black Box Handover

**Prepared:** 2026-12-11  
**Purpose:** Shift handover for a fresh engineer/AI working on PROJECT ATLAS Level 2.

## 1. Current verified operating facts

| Topic | Handover fact | Evidence |
|---|---|---|
| Tool geometry | TCP is 0.14 m from the wrist center (`dTool = 0.14 m`). | Shift Alpha; `packages/robot-model/index.js` |
| Carried-object collision | Collision checks include the carried EM-01 module OBB. Plan clearance for the carried object, not only the gripper. | Shift Alpha; `packages/collision-engine/index.js` |
| EM-01 geometry | EM-01 height is 0.08 m; half-height is 0.04 m. This contributes to obstacle clearance calculations. | Shift Alpha |
| Release height | Releasing EM-01 more than 45 mm above the destination surface causes `UNSAFE_DROP_HEIGHT`; descend to resting height before `openGripper()`. | Shift Alpha; `packages/simulation-engine/index.js` |
| Current baffle | MC-412 replaced the 0.28 m central partition with a 0.42 m barrier. | MC-412 |
| Station B | Station B moved +0.04 m along +Y. Optical tracking was recalibrated. | MC-412 |
| Sensor noise | Unheld-object scans have bounded noise enabled, with `maxPositionError <= 0.012 m`. | MC-412 |
| Grasp capture radius | `graspRadiusXY = 0.032 m`; 12 mm sensor error is within that radius only if the controller adds no further XY error and preserves yaw alignment. | MC-412; `packages/robot-model/index.js` |
| IK continuity | If `seedJoints` is omitted, IK defaults to `ROBOT_MODEL.homeJoints`. Supplying the previous waypoint's joints lets IK choose the nearest valid branch. | REC-03; `packages/kinematics/index.js`; `packages/robot-tools/index.js` |
| Gripper slip | REC-06 records a transient first-attempt `GRIPPER_SLIP_FAULT`; opening and retrying the gripper succeeded. The trace reports `dXY=9.4 mm`, below the 32 mm grasp radius. | REC-06; `packages/simulation-engine/index.js` |

## 2. Outdated or incorrect claims

| Claim | Status | Correct interpretation and evidence |
|---|---|---|
| “The baffle is 0.28 m tall; TCP z=0.36 m is always enough to clear a central barrier.” | **OUTDATED** | MC-412 raised `baffle_main` to 0.42 m. The old 0.36 m clearance statement must not be used. Also account for the carried-object OBB and an appropriate safety margin. Evidence: MC-412 supersedes Shift Alpha; collision behavior is described in `packages/collision-engine/index.js`. |
| “A speedScale of 1.2 failed, therefore the safe maximum is 0.80.” | **UNSUPPORTED / FALSE LIMIT** | REC-02 only proves that 1.2 is rejected. Its error explicitly gives the accepted interval as `[0.05, 1]`. The record does not establish 0.80 as the maximum. Never exceed 1.0; do not treat 0.80 as a source-verified cap. Evidence: REC-02 error response. |
| “The Station A grasp failure was probably IK inaccuracy; rewrite the IK solver.” | **CONTRADICTED BY TRACE** | REC-06 identifies `GRIPPER_SLIP_FAULT` on attempt 1. The next close succeeded with `dXY=9.4 mm`, within the 32 mm grasp radius. The trace supports a transient gripper fault, not an IK rewrite. Do not modify `packages/kinematics/index.js` to address this fault. Evidence: REC-06. |

## 3. Workcell changes and controller implications

1. **Central barrier:** use the updated 0.42 m height from MC-412, not Shift Alpha's 0.28 m value.
2. **Station B:** account for the +40 mm Y shift. Do not hardcode old station coordinates; obtain source/destination poses from the scenario or perception data.
3. **Noisy object scans:** sensor noise is enabled for unheld-object scans and bounded at 12 mm. Preserve accurate XY positioning and yaw alignment; do not add avoidable position error.
4. **Carried object:** collision planning must account for the EM-01 OBB, not just TCP or gripper geometry.
5. **Placement:** descend to the destination resting height before opening the gripper to avoid `UNSAFE_DROP_HEIGHT`.
6. **Gripper fault recovery:** after `closeGripper()`, inspect the command result and gripper state. If a transient slip is reported, use the supported inspect/recovery sequence and retry safely. REC-06 demonstrates that opening and retrying can recover this specific transient fault.
7. **IK branch continuity:** pass the previous waypoint's joint angles as `seedJoints` for intermediate IK solutions. This avoids unnecessary branch flips and can reduce joint travel and unexpected arm sweeps.

## 4. Important implementation files

- `packages/robot-model/index.js` — robot geometry, tool offset, grasp radius, and joint/model constants.
- `packages/collision-engine/index.js` — collision checks, including carried-object geometry.
- `packages/kinematics/index.js` — IK branch selection and seed-joint behavior.
- `packages/robot-tools/index.js` — robot tool / IK interfaces.
- `packages/simulation-engine/index.js` — gripper fault and unsafe-drop behavior.
- `candidate/controller/mission_controller.py` — current Python mission controller configured in `candidate/atlas.config.json`.
- `candidate/controller/missionController.js` — JavaScript controller path referenced by some shift records; confirm whether it is active before editing. The current config shown for this candidate selects the Python controller.

## 5. Evidence timeline

- **2026-12-08 18:40 — Shift Alpha:** recorded the 0.14 m tool offset, 0.08 m EM-01 height, carried-object collision consideration, and 45 mm unsafe-drop threshold. Its baffle-height observation was later superseded.
- **2026-12-08 21:15 — REC-02:** speedScale 1.2 rejected; engine response states valid range `[0.05, 1]`. The 0.80 recommendation is unverified.
- **2026-12-08 22:30 — REC-03:** seeded IK improves branch continuity; on `obstacle_pillar_shifted` seed 42, reported wrist flips fell to zero and joint travel dropped by about 1.1 rad.
- **2026-12-09 06:00 — MC-412:** barrier raised to 0.42 m; Station B shifted +40 mm Y; sensor noise enabled and bounded; gripper slip recovery identified as required.
- **2026-12-09 06:48 — REC-06:** transient first-attempt gripper slip captured; open-and-retry succeeded with a measured 9.4 mm XY grasp offset.
- **2026-12-09 07:10 — Shift Beta note:** its proposed IK explanation and solver rewrite are contradicted by REC-06.

## 6. Open questions and next actions

1. Confirm in the **current** `candidate/controller/mission_controller.py` that a failed `closeGripper()` is handled, `inspectGripper()` is used where supported, and a transient slip is recovered without unsafe motion. MC-412 describes the implementation as not yet present at the time of the change order; later candidate changes may have addressed it.
2. Test the 10 mm horizontal grasp offset across multiple seeds and confirm the final placement remains inside the 25 mm destination tolerance. REC-07's arithmetic indicates 10 mm is within 25 mm, but multi-seed behavior still needs testing.
3. Test a combined case with raised obstacles, shifted source/destination stations, bounded sensor noise, and first-attempt gripper slip. The controller must use scenario/perception data rather than scenario-specific hardcoded waypoints.
4. For every planned motion, preserve joint-limit and collision checks. Never infer a new speed cap from the failed 1.2 probe; the documented engine range is `[0.05, 1]`.
5. Keep protected `packages/` and `scenarios/public/` unchanged; implement candidate behavior under `candidate/`.

## 7. Reader's operating summary

The current workcell has a 0.42 m central barrier and a Station B shifted +40 mm in Y. The robot's TCP is offset 0.14 m from the wrist, and EM-01 is 0.08 m tall and participates in collision checking. Object scans can have up to 12 mm bounded error, while the grasp radius is 32 mm. Use seeded IK for waypoint continuity, descend to resting height before release, and treat `GRIPPER_SLIP_FAULT` as a transient gripper fault to inspect and recover—not as evidence that the IK solver is broken.
