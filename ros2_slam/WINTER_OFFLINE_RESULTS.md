# Winter offline implementation results

**Started:** December 9, 2026

**Scope:** Execution record for `BREAK_OFFLINE_TESTING_PLAN.md`. This document
records completed evidence separately from planned work.

## Current status

| Work package | Status | Result |
| --- | --- | --- |
| W0 evidence freeze | Complete | Exact qualified map archive and internal members validate against the committed manifest |
| W1 map/footprint harness | Core screen complete | Correlated outbound L-route passes orientation-aware square-footprint screening |
| W2 Eloquent inventory | Tool complete; Jetson run pending | Read-only package, executable, interface, process, and storage inventory is ready |
| W3 localization bring-up | Not started | Requires W2 result before backend selection |
| W4 plan-only Nav2 | Not started | Requires W2/W3 |
| W5 command-safety core | Pure core complete | Disabled-by-default mixing/watchdog state machine passes 13 deterministic tests; no ROS or motor adapter exists |
| W6 January packet | Draft complete | Inventory command, physical setup, results forms, artifact closeout, and stop gates are ready; backend launch command awaits W2 |

## W0: frozen map evidence

Committed manifest:
`maps/yaw0_lroute_range4/navigation_map_manifest.json`

Validator:
`analysis/validate_navigation_map_artifact.py`

The validator reads the archive in place and fails closed on archive/member
hashes, map metadata, replay provenance, sensor transform, route fixture units,
and footprint/clearance consistency. It does not extract untrusted paths.

The real preserved archive passed with:

- archive SHA-256:
  `a2617658f64cfbe4884b9811df8afd44ac7fbc8afff9a269b40e5743cce86e93`;
- map PGM SHA-256:
  `31d0e1f98711612c7b1e11c6cb98951b87dcef9e02a68e350d889e3c2e32c106`;
- map YAML SHA-256:
  `d7bc6493ce43d6c7eff209be559fb4a6e9e6ac0c5bac48f115dbf2322e14db91`;
- replay-manifest SHA-256:
  `71fe6e492ef9891623a0c31ce9c61802b86a87e45f73655184a73da29b35a775`;
- source commit: `942605f4f64e640f0c5900f13fd7824a824e0f4c`;
- parameter SHA-256:
  `8da8a513ee762ad2064d3ec94785905b37217b874325999e49235458a57b1164`;
- database SHA-256:
  `44df1d015a0e53207fc8f5034f1cbae1ac43a98ba5f713f1248df602a2b441fc`;
- dimensions: 141 by 143 cells;
- resolution: 0.05000000074505806 m/cell; and
- origin: `[-3.760561769986432, -1.4957679601550586, 0]`.

This completes W0's identity/provenance gate. A second independent storage copy
remains an operator responsibility because large archives are outside Git.

## W1: orientation-aware route screen

Implementation commit: `6644304` (`Validate frozen navigation map geometry`).

The previous navigation report used circular centre clearance. The updated
analyzer intersects the rotated rectangular footprint with occupancy cells and
samples both translation and in-place rotation. Boundary contact, occupied
space, unknown space, and leaving the map all fail closed.

Real-map result:

- physical footprint: 0.22 m by 0.22 m;
- requested clearance: 0.05 m per side;
- conservative effective square: 0.32 m by 0.32 m;
- unknown space: blocked;
- route fixtures: six poses from start through the outbound L-route;
- maximum translational sample spacing: 0.0250000004 m;
- maximum yaw step: 0.1104854362 rad (about 6.33 degrees), selected so the
  effective footprint corner sweeps no more than approximately half a cell;
- evaluated samples: 160;
- collision samples: zero; and
- occupied, unknown, and outside-map negative controls: all rejected.

Generated local outputs:

- portable JSON report SHA-256:
  `cb489acbf1a8de0f910758c4321d5c75930e394f6a140e9998ea6f081e7ac14a`;
- rendered PNG SHA-256:
  `3bb51040f11e40558128bfe92ebe01f5a32665db8a73c18ea9dfa54269fd2892`.

The generated files are intentionally kept under the untracked
`.analysis_tmp/winter_nav/` directory and can be recreated from the manifest
and preserved archive. The image uses black for occupied, gray for unknown,
white for free, blue for the checked route, green for fixture footprints,
green for the start centre, orange for the end centre, and red for collisions.

### Interpretation boundary

This is stronger than the earlier centre-clearance result because it checks
the full rotated square and the corner turn. It is still correlated evidence:
the route fixtures came from the run used to create the map. It does not prove
held-out localization, planner behavior, dynamic obstacle response, or motor
safety. Those remain W3/W4 and lab gates.

## W2: read-only inventory prepared

Implementation commit: `4a1e57f` (`Prepare read-only navigation environment inventory`).

Runner: `run_navigation_environment_inventory.sh`

Analyzer: `analysis/inspect_navigation_environment.py`

The tool starts no ROS node, opens no sensor device, and imports no motor API.
It records package prefixes, expected executables, interfaces, processes,
storage, environment variables, and candidate readiness for AMCL localization
and plan-only Nav2. Package presence without the expected executable is not
reported as ready. Every runtime result remains explicitly unverified until a
motors-disabled bring-up.

The actual Jetson result is pending. Until it exists, do not choose AMCL versus
SLAM Toolbox localization and do not install navigation dependencies.

## W5: fail-closed command-safety core

Core: `local_nodes/cmd_vel_safety_core.py`

Tests: `analysis/test_cmd_vel_safety_core.py`

The implementation is intentionally isolated from ROS, JetBot motor APIs, and
hardware devices. It starts disabled, requires fresh odometry, scan, and
localization health, and requires every calibration and limit value from its
caller. It does not contain guessed wheelchair or JetBot motor constants.

Implemented behavior:

- independently clamps linear and angular commands;
- applies configurable differential-drive mixing, side gains, and polarity;
- clamps final left and right output;
- optionally rate-limits requested output changes;
- immediately produces zero for disable, emergency stop, command timeout,
  unhealthy/stale health data, and missing commands;
- rejects non-finite values and future timestamps;
- latches emergency stop, clock regression, command-time regression, health
  timestamp regression, and invalid-data faults; and
- requires an explicit fault clear followed by a separate enable after a
  latched fault.

All modeled safety stops bypass the optional output-rate limit and produce zero
immediately. Thirteen focused tests cover disabled startup, missing/stale/
unhealthy health streams, straight/reverse/zero/left/right/curved mixing,
polarity and gain, input/output saturation, timeout boundaries, acceleration
limiting, explicit disable, emergency-stop recovery, invalid data, future
timestamps, and clock/health timestamp regression.

### Interpretation boundary

This establishes deterministic software behavior only. It does not establish
motor polarity, duty-cycle scale, minimum effective command, stopping distance,
controller transport, real watchdog latency, obstacle response, or safe robot
motion. A ROS adapter and motor adapter must remain disabled by default and are
not justified until localization and plan-only gates pass and later wheels-up
calibration is authorized.

## Verification

The exact pushed `analysis/map-quality-replay` branch at `4a1e57f` was cloned
with full Git history into a fresh Linux filesystem. All 297 discovered offline
analysis tests passed. This includes the new artifact-tamper, map metadata,
world/grid conversion, rotated footprint, swept in-place rotation, out-of-map,
PNG generation, package/executable inventory, backend-selection, and
read-only-wrapper tests, plus the existing replay, sensor, deployment, and
mapping tests.

The exact pushed W5 implementation commit `a7f230d` was then cloned with full
Git history into a fresh Linux filesystem. All 310 discovered offline analysis
tests passed in 13.015 seconds. This clean run includes the 13 command-safety
tests as well as the existing mapping, replay, navigation-artifact, environment
inventory, sensor, and deployment tests.

## W6: January packet prepared

Runbook: `JANUARY_NAVIGATION_RUNBOOK.md`

The packet now contains a pinned, read-only W2 inventory block; an immediate
artifact-copy procedure for volatile `/dev/shm`; conditional backend decisions;
measured four-trial localization and five-case plan-only forms; acceptance and
stop gates; and artifact closeout. Backend-specific localization and planner
launch commands are intentionally absent until the actual Jetson inventory is
available. This avoids pretending package presence or ROS Eloquent
compatibility has already been established.

## Reproduction

From a checkout containing the preserved archive at the path recorded in
`CURRENT_STATUS.md`:

```text
python3 ros2_slam/analysis/validate_navigation_map_artifact.py \
  ros2_slam/maps/yaw0_lroute_range4/navigation_map_manifest.json \
  PATH/TO/yaw0_lroute_range4_942605f_01_deskew_range4.tar.gz

python3 ros2_slam/analysis/analyze_navigation_map_candidate.py \
  ros2_slam/maps/yaw0_lroute_range4/navigation_map_manifest.json \
  PATH/TO/yaw0_lroute_range4_942605f_01_deskew_range4.tar.gz \
  --output-json candidate_report.json \
  --output-png candidate_map.png
```

## Immediate next action

Run the W2 inventory once on the Jetson, in person or remotely, after sourcing
ROS Eloquent. Then select the localization backend and begin W3. Further map
tuning or another mapping route is not justified by the current results.

