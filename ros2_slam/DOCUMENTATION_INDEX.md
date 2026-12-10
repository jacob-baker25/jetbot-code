# Documentation index

**Current as of December 9, 2026.** Start with `CURRENT_STATUS.md`. Documents
marked historical preserve evidence and should not be executed as current
instructions.

## Current decision and execution documents

| Document | Status | Use |
| --- | --- | --- |
| `CURRENT_STATUS.md` | Authoritative | Exact configuration, evidence, artifacts, limits, and resumption checklist |
| `DOCUMENTATION_INDEX.md` | Authoritative index | Route readers to current versus historical material |
| `INDOOR_NAVIGATION_HANDOFF.md` | Active | Localization, planner, motor-safety, and lab gates |
| `PROJECT_TIMELINE_2027.md` | Active | Winter decision and spring milestones |
| `BREAK_OFFLINE_TESTING_PLAN.md` | Active | Ordered off-robot work packages, exit gates, and optional final lab visit |
| `WINTER_OFFLINE_RESULTS.md` | Active evidence log | Completed W0/W1/W5 results, W2 boundary, and W6 packet status |
| `JANUARY_NAVIGATION_RUNBOOK.md` | Active pre-lab packet | Read-only inventory command, measured localization form, plan-only form, and stop gates |
| `YAW0_LROUTE_RUNBOOK.md` | Active mapping fallback | Reproduce the qualified controlled L-route only if a new map is justified |
| `MAP_QUALITY_WORKSHEET.md` | Active reference | Robot geometry, course measurements, and preliminary acceptance values |
| `LIDAR_EXTRINSIC_YAW_FINDING.md` | Qualified evidence | Why yaw zero replaced the 180-degree assumption |
| `MAP_QUALITY_RECOVERY_PLAN.md` | Completed evidence log | Full investigation and final range-transfer decision; read its dated conclusion |

## Architecture and evidence references

| Document | Status | Use |
| --- | --- | --- |
| `HALLWAY_TO_NAVIGATION_PLAN.md` | Reference, superseded for next actions | Earlier architecture and safety reasoning |
| `REPLAY_CAPTURE_PLAN.md` | Reference | SQLite replay format, capture boundaries, and deterministic comparisons |
| `DESKEW_PLAN.md` | Completed candidate history | Deskew design, validation gates, and limitations |
| `LIVE_DESKEW_RUNBOOK.md` | Completed candidate history | Pinned live-deskew deployment and qualification procedure |
| `WHEEL_ODOMETRY_VALIDATION_RUNBOOK.md` | Completed evidence | Independent encoder scale validation |
| `LIDAR_HANDEDNESS_TEST.md` | Qualified evidence | Clockwise hardware to ROS counterclockwise repair |
| `LIDAR_BATCH_TRIAL.md` | Qualified evidence | Bounded serial batching decision |
| `LIDAR_INPUT_REVIEW.md` | Rejected-candidate evidence | Why raw-angle gap interpolation was not deployed |
| `LIDAR_READER_TRIAL.md` | Historical evidence | Earlier scan-delivery investigation |
| `IMU_PUBLISHER_TIMING_REPAIR.md` | Qualified evidence | Fixed clock-anchor and logging timing repair |
| `IMU_ROS_PASSIVE_TEST.md` | Qualified evidence | Passive IMU publication convention and test |
| `IMU_YAW_ODOMETRY_TEST.md` | Historical architecture | Earlier RF2O-translation plus IMU-yaw mode |
| `RF2O_COARSE_REPAIR_TEST.md` | Historical evidence | Coarse-level rank-deficiency repair |
| `RF2O_LOGGING_COMPARISON.md` | Historical evidence | Logging/solver timing comparison |
| `RF2O_OFFLINE_COARSE_CHECK.md` | Historical evidence | Saved-pair rank-deficiency audit |
| `RF2O_STAGE_TIMING_TEST.md` | Historical evidence | RF2O delay localization |

## Superseded experiment plans

| Document | Status | Superseded by |
| --- | --- | --- |
| `GUARDED_STRICT_TEST_PLAN.md` | Completed | `CURRENT_STATUS.md` and promoted profile |
| `LAB_EXPERIMENT_PLAN.md` | Historical | Verified Karto loader and later map-quality work |
| `IMU_AND_MAP_TEST_PLAN.md` | Historical | Yaw-zero wheel/IMU stack |
| `MEASURED_TURN_TIMING_RUNBOOK.md` | Completed | Measured boundaries and live deskew |
| `MIDTERM_EXECUTION_PLAN.md` | Historical schedule | `PROJECT_TIMELINE_2027.md` |
| `POST_EXPERIMENT_ANALYSIS.md` | Historical | Later guarded and yaw findings |
| `RECORDER_REPAIR_AND_TURN_TEST.md` | Historical | Repaired publisher/recorder and later timing captures |
| `STOP_SCAN_WALL_LAB_RUNBOOK.md` | Completed | `LIDAR_EXTRINSIC_YAW_FINDING.md` |

## Presentation material

The main checkout contains `presentation/AutoChair_SLAM_showcase_update_2026-12-10.md`
and current image options. `AutoChair_SLAM_presentation_kit.md` is the earlier
final-presentation snapshot and is retained only for historical comparison.

## How to add future documentation

Every new runbook must state its date, pinned commit, decision being tested,
success/failure gates, safety boundary, required artifacts, and whether it
supersedes another document. Update this index and `CURRENT_STATUS.md` when a
decision changes. Do not rewrite historical measurements to match a later
interpretation; add a dated status note instead.
