# Winter-break offline testing roadmap

**Planning date:** December 9, 2026

**Scope:** Optional work that can be completed without transporting or driving
the JetBot. This plan advances the frozen yaw-zero indoor map toward saved-map
localization and plan-only navigation. It does not reopen map-quality tuning.

**Execution record:** See `WINTER_OFFLINE_RESULTS.md`. W0, the core W1
orientation-aware screen, and the pure W5 safety core are complete; the W2
inventory tool is ready for its first Jetson run. W5 has no ROS or motor
adapter and therefore cannot move hardware.

## Break outcome

At the end of the useful offline work, the repository should contain a
repeatable package that can be taken into the lab and used to answer two
questions safely:

1. Can the JetBot localize against the unchanged qualified map after restart?
2. Can the installed planner produce a square-footprint-clear path while motor
   output is physically disabled?

The desired handoff consists of:

- a versioned map package and manifest;
- an offline occupancy/footprint test report with rendered paths;
- a recorded ROS package/executable compatibility matrix;
- one motors-disabled localization launch path selected from actual Eloquent
  availability;
- hardware-independent command-safety logic with unit tests; and
- a short January lab procedure with explicit pass/fail fields.

Offline work may establish map consistency, configuration correctness, and
safety-logic behavior. It cannot establish real localization accuracy, motor
calibration, obstacle stopping, or wheelchair safety.

## Fixed inputs and assumptions

Do not change these merely to make an offline test pass:

- production profile commit:
  `55fc4422767896819657b4be6723afd93c0158a7`;
- LiDAR pose: `x=0`, `y=0`, `z=0.1778 m`, `yaw=0 rad`;
- odometry architecture: wheel translation plus Phidget IMU yaw;
- mapping scan: boundary-end-timed, live-deskewed `/scan_slam`;
- map profile: `guarded_strict_range4`;
- physical footprint: 0.22 m square; and
- requested clearance: 0.05 m beyond each side.

For a conservative standalone collision audit, use an effective 0.32 m square.
For Nav2, retain the physical 0.22 m square as the robot footprint and express
the extra clearance through the costmap/inflation configuration. Do not count
the same 0.05 m twice.

Authoritative laptop artifacts and hashes are listed in `CURRENT_STATUS.md`.
The selected map/replay archives must remain outside Git; generated reports may
be committed when small and reproducible.

## Work packages

### W0: freeze and verify the evidence package

**Time:** 1-2 focused hours

1. Verify the six recorded SHA-256 hashes in `CURRENT_STATUS.md`.
2. Keep a second copy of the selected bundle, replay archive, final map archive,
   attribution archive, and navigation JSON on independent storage.
3. Extract the qualified PGM/YAML into a clearly named, read-only working
   directory. Record their individual hashes.
4. Generate a manifest containing source commit, map resolution/origin,
   dimensions, profile name, sensor transforms, footprint, and artifact hashes.
5. Add a test that fails if the manifest and files disagree.

**Exit gate:** A fresh checkout can identify and validate the exact map without
relying on filenames, memory, `/dev/shm`, or the Jetson.

### W1: build the offline map and footprint harness

**Time:** 4-6 hours

Extend the existing navigation analysis rather than creating a second parser.

1. Load the qualified PGM/YAML and preserve ROS occupancy semantics:
   occupied, free, and unknown must remain distinct.
2. Validate resolution, origin, image orientation, and world-to-grid round trips.
3. Implement collision checks for the orientation-aware 0.22 m square and the
   conservative 0.32 m effective square.
4. Define named start/goal fixtures only in visually supported, traversed map
   regions: a straight-leg pair, a pre-corner pose, and a post-corner pose.
5. Test free, blocked, unknown, outside-map, and corner-sweep cases.
6. Produce JSON metrics and a PNG showing the tested footprint/path over the
   occupancy grid.

**Required automated tests:**

- YAML/PGM parsing and threshold semantics;
- map/world coordinate conversion at cell centers and boundaries;
- square footprint rotation near a wall and corner;
- unknown-space rejection;
- blocked start/goal rejection;
- path collision sampling at a spacing no larger than half a map cell; and
- deterministic report hashes for unchanged inputs where practical.

**Exit gate:** All named routes are either rejected with a specific reason or
rendered as collision-free under the documented geometry. This is a screening
result, not a Nav2 planner qualification.

### W2: record the actual ROS Eloquent compatibility boundary

**Time:** 2-4 hours after one Jetson inventory is available

Create a read-only inventory script. It must not open sensors or import JetBot
motor control. Record:

- installed ROS distributions and sourced overlays;
- package prefixes and executables for `nav2_map_server`, `nav2_amcl`, planner
  server, costmaps, lifecycle manager, behavior-tree navigator, and RViz;
- message/service/action interfaces needed by the selected packages;
- current TF frame names and intended authority for every edge; and
- Python/C++ and parameter-file compatibility constraints under Eloquent.

Build a compatibility matrix with three outcomes for every dependency:
present, absent, or present-but-unverified. Do not substitute current Rolling
documentation for observed Eloquent behavior.

**Decision gate:**

- Choose AMCL if the required Eloquent AMCL/map-server/lifecycle chain exists.
- Choose SLAM Toolbox localization only if a compatible serialized pose graph
  exists or can be reproduced and loaded.
- If neither chain exists, document the minimum bounded installation/build task
  before changing the Jetson.

### W3: prepare motors-disabled localization bring-up

**Time:** 4-8 hours

1. Package the frozen map and chosen localization parameters separately from
   mapping parameters.
2. Define the TF contract:
   localization owns `map -> odom`, wheel/IMU odometry owns
   `odom -> base_link`, and the static publisher owns
   `base_link -> laser`.
3. Add preflight checks for duplicate TF authorities, stale transforms, missing
   map files, wrong frame IDs, and accidental mapper launch.
4. Make motor disablement explicit. A successful localization launch must not
   import `jetbot.Robot`, publish motor duty, or connect planner velocity output.
5. Add an initial-pose input and a machine-readable observer for convergence
   time, covariance, pose age, and estimated pose.
6. If the Eloquent packages can run on an available Jetson, replay the existing
   yaw-zero database into the fixed map. Clearly label this a replay smoke test;
   its correlated mapping data is not a held-out physical accuracy result.

**Exit gate:** The launch/configuration passes static checks and, when a
compatible ROS environment is available, loads the unchanged map with one
authority per TF edge and no motor-capable process.

### W4: prepare plan-only Nav2 validation

**Time:** 4-8 hours, dependent on W2

1. Configure the physical 0.22 m square footprint and 0.05 m requested
   clearance without double inflation.
2. Set an explicit unknown-space policy and document it.
3. Add named straight, corner, blocked, unknown, and invalid-goal cases that
   correspond to W1 fixtures.
4. Capture planner status, path poses, minimum clearance, unknown-cell contact,
   and final-goal error in a report.
5. Keep controller and motor output disabled. If the installed Nav2 version
   cannot cleanly isolate its planner, call the planner service/action directly
   or stop at configuration validation rather than launching a controller.

**Exit gate:** The real installed planner returns repeatable paths for valid
fixtures and rejects invalid fixtures. Offline W1 and Nav2 should agree on
gross collisions; disagreements become January investigation items.

### W5: implement command-safety logic without hardware

**Time:** 6-10 hours

**Status, December 9, 2026:** Pure core and deterministic unit tests complete.
ROS message adapters, motor adapters, and numerical hardware calibration remain
deliberately unimplemented and deferred to later gates.

Implement the logic as a pure, unit-testable core before creating a ROS or
JetBot adapter. All numerical values remain configurable until measured.

Required behavior:

- reject non-finite commands;
- clamp linear and angular requests independently;
- apply a configurable differential-drive mix and motor polarity;
- clamp final left/right output;
- optionally limit acceleration/deceleration;
- stop after a short command timeout;
- stop on stale odometry, scan, or localization health;
- stop on explicit disable or emergency-stop input; and
- require a deliberate re-enable after a fault where appropriate.

Required tests cover straight, reverse, left/right turn, combined curvature,
saturation, polarity, zero command, stale inputs, timeout boundary, clock
regression, NaN/infinity, emergency stop, and recovery policy.

Do not guess the final duty-cycle scale, minimum effective duty, stopping
distance, or wheelchair controller interface. Those are lab measurements.

**Exit gate:** The pure core has deterministic tests and every modeled fault
produces zero output. Hardware adapters remain disabled by default.

### W6: create the January execution packet

**Time:** 2-3 hours

Produce one short runbook and results form covering:

1. cold-boot storage, source, package, device, and process preflight;
2. motors-disabled map and TF validation;
3. three measured localization poses, including two headings at one pose;
4. position error, heading error, convergence time, covariance, and false
   convergence fields;
5. plan-only straight, corner, blocked, and unknown tests;
6. wheels-up command/watchdog tests only after localization/planning gates; and
7. artifact copy and hash verification before shutdown.

Preliminary localization gates remain no more than 0.10 m position error,
5 degrees heading error, fresh transforms, and no false convergence. Revise
them only from measured clearance and repeatability evidence.

## Recommended break pacing

This is optional work, not a requirement to occupy the entire break.

| Priority | Work | Useful stopping point |
| --- | --- | --- |
| Minimum | W0, W1, W6 | Exact artifacts, footprint screening, and a ready lab procedure |
| Strong | Minimum plus W2 and W3 | Localization backend selected and bring-up prepared |
| Excellent | Strong plus W4 | Real plan-only integration ready or its exact dependency blocker known |
| Stretch | W5 | Safety core ready for later wheels-up calibration |

Work in that order. Do not spend break time installing or rewriting a complete
navigation stack before W2 proves what the Jetson actually supports.

## Optional final lab visit before travel

No additional mapping route is recommended.

### If less than 30 minutes is available

Run only a motors-disabled, read-only package/executable/TF/device/storage
inventory and copy its output to the laptop. This is more valuable than a
rushed physical experiment because it resolves W2 and prevents break work from
targeting unavailable packages.

### If 45-75 minutes is available

After the inventory, collect a small held-out localization corpus at three
physically measured poses on the existing mapped route:

1. original start, aligned to the recorded route;
2. a marked point on the first leg; and
3. a marked point after the corner.

For each independent capture, place the powered-off/stopped robot before
starting, measure LiDAR-centre offsets to fixed walls or tile lines, record the
heading reference, photograph the placement, then record 15-20 seconds of raw
LiDAR, wheel/IMU odometry, and TF while stationary. Do not run SLAM, do not
move the robot during a capture, and do not enable autonomous commands. Separate
captures make each odometry origin explicit.

This corpus would let winter development check scan/map likelihood and initial
pose handling against independently recorded physical poses. It still would
not replace January dynamic localization trials.

Only attempt this if a preflighted capture command is ready before entering the
lab. Do not improvise a new runner during the last visit. If source rebuild,
storage, USB, or capture readiness consumes the session, stop after the
inventory and preserve that result.

## Work explicitly deferred to the lab

- measured localization accuracy and false-convergence qualification;
- dynamic localization after restart and deliberate initial-pose offsets;
- motor polarity, minimum effective duty, linear/angular scale, and stopping
  distance;
- controller output, obstacle response, and lost-sensor stopping;
- supervised JetBot straight and corner goals; and
- every powered-wheelchair integration or safety claim.

## Stop conditions

Pause and document rather than widening scope when:

- a required artifact hash does not match;
- occupancy-grid orientation or origin remains ambiguous;
- the plan requires changing the frozen mapping stack;
- the Jetson package inventory is unavailable and a choice depends on it;
- a test would require live motors to answer an offline question; or
- a successful result cannot be distinguished from replaying the same data
  that built the map.

