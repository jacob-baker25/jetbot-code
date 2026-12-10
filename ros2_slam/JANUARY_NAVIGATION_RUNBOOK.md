# January saved-map navigation runbook

**Prepared:** December 9, 2026  
**Status:** Pre-lab packet; W2 inventory command is executable now. Localization
and planner launch commands remain intentionally blocked until W2 identifies
the packages and executables actually installed on the Jetson.

## Objective and safety boundary

Use the unchanged qualified yaw-zero 4 m map to answer, in order:

1. Which saved-map localization and planning components exist on ROS Eloquent?
2. Can the stopped JetBot localize at independently measured poses?
3. Can the installed planner return square-footprint-clear paths with motor
   output disconnected?

Do not remap, retune SLAM, connect planner output to motors, or claim autonomous
navigation during these gates. The first two sessions require no wheel motion.

## Frozen inputs

- production mapping profile commit:
  `55fc4422767896819657b4be6723afd93c0158a7`;
- qualified map archive SHA-256:
  `a2617658f64cfbe4884b9811df8afd44ac7fbc8afff9a269b40e5743cce86e93`;
- LiDAR pose: `x=0`, `y=0`, `z=0.1778 m`, `yaw=0 rad`;
- odometry: wheel translation plus Phidget IMU yaw;
- physical footprint: 0.22 m square;
- requested clearance: 0.05 m beyond each side;
- standalone audit footprint: 0.32 m square; and
- unknown space: blocked.

Do not change these to make a test pass. For Nav2, configure the physical 0.22 m
footprint and express the additional clearance once through costmap/inflation;
do not use a 0.32 m footprint and add the same clearance again.

## Session 0: read-only Jetson inventory

This block starts no ROS nodes, opens no sensor ports, imports no motor API, and
does not require the robot to be in the hallway. Run it after a cold boot while
the Jetson is reachable. It uses RAM because `/dev/shm` is cleared on reboot.

```bash
(
set -eo pipefail

candidate=4a1e57f917fd718e348338fdc05a2219a403b32c
source_root=/dev/shm/navigation-preflight-4a1e57f
output=/dev/shm/navigation_environment_4a1e57f_01.json

test ! -e "$source_root"
test ! -e "$output"
test "$(df -Pk /dev/shm | awk 'NR == 2 {print $4}')" -ge 131072

git clone \
  --single-branch \
  --branch analysis/map-quality-replay \
  https://github.com/jacob-baker25/jetbot-code.git \
  "$source_root"

cd "$source_root"
git cat-file -e "${candidate}^{commit}"
git checkout --detach "$candidate"
test "$(git rev-parse HEAD)" = "$candidate"

python3 -m unittest discover \
  -s ros2_slam/analysis \
  -p 'test_navigation_environment*.py'

bash ros2_slam/run_navigation_environment_inventory.sh "$output"

echo "COPY THIS FILE BEFORE REBOOT: $output"
)
```

Copy the JSON to the laptop immediately; `/dev/shm` is volatile:

```powershell
$destination = "C:\Senior Year\Senior Design\jetbot_analysis\experiments\navigation_environment_4a1e57f_01.json"

if (Test-Path -LiteralPath $destination) {
    throw "Destination already exists: $destination"
}

scp jetbot@100.86.57.31:/dev/shm/navigation_environment_4a1e57f_01.json $destination

if ($LASTEXITCODE -ne 0) {
    throw "Inventory download failed"
}

Get-FileHash -Algorithm SHA256 -LiteralPath $destination
```

### Session 0 decision form

| Field | Result |
| --- | --- |
| JSON SHA-256 | |
| ROS distro | |
| Motor-capable process matches (must be empty) | |
| Recommended backend | |
| AMCL missing packages | |
| AMCL missing executables | |
| Plan-only missing packages | |
| Plan-only missing executables | |
| `/dev/shm` free bytes | |
| Root filesystem free bytes | |

Decision:

- `AMCL_CANDIDATE`: prepare AMCL plus map-server motors-disabled bring-up.
- `SLAM_TOOLBOX_LOCALIZATION_CANDIDATE`: proceed only if the compatible
  serialized pose graph is independently preserved; PGM/YAML alone is not
  enough.
- `UNRESOLVED`: stop. Record the missing dependency set before considering any
  installation. Do not improvise a different navigation stack in the lab.

Package presence is only a static prerequisite. It is not runtime validation.

## Session 1: motors-disabled saved-map localization

Do not run this session until a backend-specific launch path has been created
from Session 0 and tested without motors. The eventual launch must:

- load the exact frozen PGM/YAML without editing it;
- publish exactly one authority for each edge of `map -> odom -> base_link`;
- run no keyboard teleop, motor bridge, controller server, or process that can
  import the JetBot motor API;
- preserve map, localization, TF, scan, and odometry logs; and
- expose an explicit initial-pose input.

### Physical setup

Mark three poses using LiDAR-centre coordinates, not chassis-edge estimates:

1. original map start, at the recorded heading;
2. a point on the first straight leg; and
3. a point after the corner.

At one position, test two headings separated by a measured angle. Measure
offsets to fixed walls or tile lines, photograph each placement, and record the
reference direction. Place the stopped robot before starting each independent
trial. Do not drive between measurement trials while recording.

### Localization results form

| Trial | Physical x (m) | Physical y (m) | Physical yaw (deg) | Seed x/y/yaw | Estimated x (m) | Estimated y (m) | Estimated yaw (deg) | Position error (m) | Heading error (deg) | Convergence (s) | Final covariance | Minimum TF rate/maximum age | False convergence? | Artifact path/hash | Pass? |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | --- | --- | --- | --- | --- |
| Start/heading A | | | | | | | | | | | | | | | |
| First leg | | | | | | | | | | | | | | | |
| After corner | | | | | | | | | | | | | | | |
| Repeated position/heading B | | | | | | | | | | | | | | | |

Preliminary per-trial acceptance gates:

- position error no greater than 0.10 m;
- heading error no greater than 5 degrees;
- fresh, continuous transforms;
- bounded covariance that settles rather than diverges; and
- no false convergence.

Record the full distribution even if every trial passes. Seeding a known pose
is not global kidnapped-robot recovery and must not be described as such.

## Session 2: plan-only navigation

Proceed only if Session 1 passes. Keep motor output physically and logically
disconnected. Use the 0.22 m square footprint, one 0.05 m clearance policy,
and blocked unknown space.

Required cases:

| Case | Start/goal | Expected | Planner result | Path poses | Minimum audited clearance | Unknown/outside contact | Final goal error | Repeatable? | Artifact path/hash | Pass? |
| --- | --- | --- | --- | ---: | ---: | --- | ---: | --- | --- | --- |
| Short straight | Named fixtures | Path | | | | | | | | |
| One corner | Named fixtures | Path | | | | | | | | |
| Occupied goal | Negative control | Reject | | | | | | | | |
| Unknown-space goal | Negative control | Reject | | | | | | | | |
| Outside-map goal | Negative control | Reject | | | | | | | | |

Save the planner's path and audit it with the same orientation-aware full-square
geometry used by `analysis/analyze_map_navigation.py`. A path existing is not
enough; every interpolated footprint sample must remain in known free space.

## Session 3: wheels-up interface qualification (deferred)

The pure `cmd_vel_safety_core.py` state machine is tested, but it has no ROS or
motor adapter and contains no hardware calibration. Only after Sessions 1 and 2
pass may a later, separately reviewed adapter be tested with wheels off the
floor. That test must measure polarity, command scale, minimum effective duty,
watchdog latency, and stop behavior. It must inject stale odometry, stale scan,
lost localization, command timeout, and emergency stop.

No floor motion and no powered-wheelchair connection is authorized by this
runbook.

## Artifact closeout after every session

Before reboot or shutdown:

1. stop processes cleanly;
2. list all output paths;
3. compute SHA-256 hashes;
4. copy volatile `/dev/shm` artifacts to the laptop;
5. verify laptop hashes against Jetson hashes; and
6. update `WINTER_OFFLINE_RESULTS.md` without rewriting earlier evidence.

## Stop conditions

Stop and preserve evidence if any of these occurs:

- frozen artifact hash mismatch;
- unexpected motor-capable process;
- more than one TF authority for an edge;
- missing backend dependency or executable;
- stale or discontinuous scan, odometry, localization, or TF;
- false localization convergence;
- planner/controller coupling cannot be separated cleanly;
- a result depends on editing the frozen map; or
- output cannot be copied and hashed before reboot.
