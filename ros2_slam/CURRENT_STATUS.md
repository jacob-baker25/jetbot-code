# Current AutoChair SLAM status

**Status date:** December 9, 2026

**Active branch:** `analysis/map-quality-replay`

**Production-profile commit:** `55fc4422767896819657b4be6723afd93c0158a7`

This is the authoritative resumption document. If another plan disagrees with
it, treat that plan as historical unless a later dated decision says otherwise.

## Executive state

The map-quality investigation has reached a defensible stopping point. A
measured-wall experiment and held-out replay showed that the retained
180-degree LiDAR yaw was incorrect. Replaying the same database and identical
mapper parameters with yaw zero changed a fragmented, doubled hallway into a
clean L-shaped map. Subsequent live yaw-zero routes reproduced coherent local
geometry.

The indoor mapping configuration is frozen. The next technical question is
whether the robot can localize against the unchanged map and produce a real
footprint-clear path. More cosmetic mapping work is out of scope unless those
tests expose a specific repeatable mapping failure.

## Frozen indoor configuration

| Layer | Qualified value |
| --- | --- |
| LiDAR transform | `x=0`, `y=0`, `z=0.1778 m`, `yaw=0 rad` |
| LiDAR angle convention | Hardware clockwise converted once to ROS counterclockwise |
| Translation | Waveshare wheel telemetry, calibrated scale `-0.007621337662870547` |
| Heading | Phidget IMU yaw |
| Wheel publication | 20 Hz; raw telemetry is approximately 50 Hz |
| LiDAR reader | Batched normal packets |
| Resampling | Cartesian same-scan resampling |
| Timestamp | Measured scan boundary end |
| Motion correction | Live planar SE(2) deskew to `/scan_slam` |
| Matcher | `guarded_strict_range4` |
| Maximum indoor range | 4.0 m |
| Robot footprint | 0.22 m by 0.22 m square |
| Requested clearance | 0.05 m beyond the physical footprint per side |

The 12 m guarded-strict profile remains an immutable diagnostic comparison.
The 4 m limit is an indoor profile, not a universal claim about RPLIDAR range.

## What the evidence establishes

### Decisive yaw result

- Same replay database: `e6c19a26e27f16f97a5f0c6851ca7dd313dc0d78e50c759134c258f41639743f`.
- Same mapper-parameter hash: `7225a739d9584f74d621e88fd6958d6eee402deda533c2c7b6ad3b3364dacf89`.
- The controlled raw-scan comparison changed only the static yaw from
  `3.14159265` to `0`.
- Yaw zero reduced occupied components from 280 to 31, isolated occupied cells
  from 157 to 10, and increased the largest clearance-connected area from
  3.18 m2 to 9.29 m2.
- The exact historical-parameter rerun reproduced the yaw-zero map byte for
  byte, ruling out parameter drift as the explanation.

### Live physical confirmation

The measured right-wall yaw-zero run found outbound and return wall medians of
0.8932 m and 0.8925 m against a measured 0.9144 m offset. Pass medians differed
by 0.7 mm, the largest matched-stop difference was 2.7 mm, and fitted wall
angles differed by 0.13 degrees. The old 180-degree interpretation could not
consistently identify that physical right wall.

### Final indoor range transfer

- 2,686 deskewed scans replayed at 0.5x with zero late messages.
- All 28 sequential scan matches were accepted at both 12 m and 4 m.
- The final poses differ by only 9.6 mm and 0.4 degrees.
- The 4 m map retains 98.42% of valid corrected points.
- Occupied components decrease from 46 to 36; isolated occupied cells decrease
  from 23 to 19; clearance components decrease from six to three.
- The largest connected clear region increases from 9.07 to 9.215 m2.
- The recorded route is unblocked at the preliminary 0.16 m centre-clearance
  audit. This does not replace an orientation-aware Nav2 footprint check.

Visual context from the operator explains several remaining returns: distant
hallway sections were visible but not traversed, the operator occupied the
top-right indentation, and pedestrians crossed the scan. Treat those as
plausible explanations, not pixel-by-pixel proof.

## Important completed engineering work

1. Repaired the RPLIDAR clockwise-to-ROS-counterclockwise angle convention.
2. Repaired and verified SLAM Toolbox parameter loading into Karto.
3. Added guarded sequential scan-match policies and fail-closed runtime markers.
4. Repaired IMU timestamp anchoring and added passive timing observers.
5. Bounded LiDAR serial reads and made recovery/timing observable.
6. Captured and decoded Waveshare wheel telemetry at approximately 50 Hz.
7. Validated wheel distance independently and fused wheel translation with IMU
   yaw.
8. Added raw SQLite replay recording, deterministic playback, archive hashes,
   map metrics, endpoint attribution, and navigation screening.
9. Measured real LiDAR scan boundaries and implemented live deskew.
10. Corrected the LiDAR yaw using measured-wall and held-out evidence.
11. Qualified the 4 m guarded-strict indoor profile and promoted it to the live
    route runner.

## Investigations that should not be repeated without new evidence

- Broad matcher-parameter sweeps.
- Rotation-only scan filtering at 1, 2, or 3 degrees.
- Moving-scan translation filtering as a general map fix.
- Stationary-only mapping or stationary temporal medians as the complete
  solution.
- Denser 0.25 m / 0.25 rad keyframes.
- Fixed publish-delay timestamp corrections.
- Treating deskew alone as the root-cause fix.
- Restoring the 180-degree LiDAR transform.
- Choosing a larger map merely because it contains more occupied pixels.

These experiments remain valuable evidence. Their original runbooks are kept
as historical records and indexed in `DOCUMENTATION_INDEX.md`.

## Artifact inventory on the laptop

Known root:
`C:\Senior Year\Senior Design\jetbot_analysis\experiments`

| Artifact | SHA-256 |
| --- | --- |
| `yaw0_lroute_55449e3_01_bundle.tar.gz` | `c2ae34829bd1ed393716958ba491a478e5e73d8c26440cd981ff660f211ed22e` |
| `yaw0_lroute_55449e3_01_replay_bag.tar.gz` | `f729c0ebf81bc9eab91139e58d756de50299442a891e155066a0cf0716055438` |
| `yaw0_lroute_ab_74d4a6d_01_deskew.tar.gz` | `e5d3e833cbeae6103335f56e88b0e9caba4e5100f3300bb3f578c6578ee9c91d` |
| `yaw0_lroute_range4_942605f_01_deskew_range4.tar.gz` | `a2617658f64cfbe4884b9811df8afd44ac7fbc8afff9a269b40e5743cce86e93` |
| `yaw0_lroute_range4_942605f_01_deskew_range4_attribution.tar.gz` | `7204e8cd5b2ef8f6db7cf98cac8225dafd32a7e086de3261bf88f093f389b500` |
| `yaw0_lroute_range4_942605f_01_deskew_range4_navigation.json` | `a386da4474e7404fdc0ae84b0af80f34718dc7e423beaaf0cad3a036955e1e3a` |

Presentation-ready images and the December showcase update are under the main
checkout's `presentation/` directory. Large archives are not committed to Git.

## Known limitations

- No localization trial has yet held the map fixed after restart.
- No production choice between AMCL and SLAM Toolbox localization has been
  made. PGM/YAML supports AMCL; SLAM Toolbox localization also needs a
  serialized pose graph.
- Presence of `nav2_map_server` does not prove that the complete Nav2 planner,
  controller, lifecycle, and AMCL packages are installed on Eloquent.
- Existing keyboard teleop writes JetBot motor duty directly. A pure,
  disabled-by-default command-safety state machine now has deterministic
  offline tests, but there is still no ROS/motor adapter or calibrated,
  hardware-qualified `/cmd_vel` bridge.
- The preliminary circular/centre-clearance audit is not a replacement for the
  orientation-aware square footprint in the real costmap.
- Autonomous obstacle response, lost-localization stopping, restart recovery,
  and wheelchair integration remain untested.
- The Jetson eMMC has repeatedly been nearly full, and `/dev/shm` is volatile.

## Exact next decision sequence

Winter preparation has frozen and validated the exact map artifact and screened
the correlated outbound route with the orientation-aware 0.22 m square plus
0.05 m clearance per side. All 160 samples were collision-free with unknown
space blocked; occupied, unknown, and outside-map negative controls were
rejected. This remains correlated geometry evidence, not localization or Nav2
qualification. See `WINTER_OFFLINE_RESULTS.md`.

1. Run the prepared read-only inventory of installed localization and Nav2
   packages/executables without starting motors.
2. Choose one localization backend.
3. Load the existing saved map and test localization at three measured poses.
4. Require no more than 0.10 m position error, no more than 5 degrees heading
   error, fresh transforms, and no false convergence as preliminary gates.
5. Run the actual planner with motors disabled and the 0.22 m square footprint
   plus 0.05 m clearance.
6. After the localization/planning gates, wrap the tested pure safety core in
   disabled-by-default ROS/motor adapters and bench-test command scaling,
   watchdog, and stale sensor/localization inhibition with wheels up.
7. Execute one short supervised goal, then obstacle/lost-sensor stops, then one
   corner.
8. Map a larger area only after localization works on the existing map and only
   for a defined wheelchair demonstration route.

## Resumption checklist after a break or reboot

1. Read this file and `INDOOR_NAVIGATION_HANDOFF.md`.
   For winter work, continue with `BREAK_OFFLINE_TESTING_PLAN.md`; for the next
   Jetson/lab session, use `JANUARY_NAVIGATION_RUNBOOK.md`.
2. Check the current branch, commit, tracked changes, and remote status.
3. Verify the selected bundle/replay hashes on the laptop before uploading.
4. Assume every `/dev/shm` clone, database, build overlay, and output was erased.
5. Check eMMC and RAM capacity before cloning or building.
6. Inventory ROS packages and relevant running processes before opening sensors.
7. Keep motors disabled through package, TF, map-server, and localization
   preflight.
8. Do not rebuild the old strict overlay unless the selected workflow actually
   requires it.
9. Copy every material output off `/dev/shm` and verify hashes before leaving
   the Jetson unattended.
