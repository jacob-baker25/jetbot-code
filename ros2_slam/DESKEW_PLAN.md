# LiDAR deskew plan

> **Status (2026-12-09): completed design/evidence.** Live deskew is now part of
> the qualified indoor stack. For current work, start with `CURRENT_STATUS.md`.

## Goal

Improve wall geometry without giving up the loop closure already demonstrated
by the guarded-strict SLAM configuration.  The change is successful only if it
produces a more useful occupancy map while preserving repeatable closure and
safe navigation clearance.

Deskewing is a correction for motion during one LiDAR revolution.  It is not a
general cure for bad calibration, moving objects, weak scan matching, or poor
driving.  For that reason it remains opt-in until it passes every gate below.

## Evidence and current hypothesis

- The bridge publishes a completed revolution with a header stamp taken after
  acquisition, but `slam_toolbox` treats the whole scan as if every ray were
  captured at that one time.
- The recorded closed-L run contains 1,558 scans.  A scan takes about 72 ms,
  and turns move several degrees during some individual scans.
- Rejecting motion-heavy scans did not improve the map enough: a 1-degree
  cutoff removed 205 scans and reduced mapped free space without creating scan
  corrections.  That supports correcting useful measurements rather than
  discarding them.
- The current cartesian resampler reverses the clockwise hardware bins into
  ROS counter-clockwise bins.  For a 360-bin scan, acquisition rank is therefore
  `(-ros_bin) mod 360`.
- The recorded fused odometry supplies IMU yaw and RF2O translation.  It is
  available throughout the scan and is the best motion estimate in the current
  hardware/software stack.

## Fixed experimental controls

The first deskew comparison changes one factor only.  It uses the same captured
database, guarded-strict parameters, transform, replay cadence, and map-saving
path as the strict baseline.  Scan rejection is disabled when deskewing is
enabled.

The offline transform:

1. treats the scan interval as `[header_stamp - scan_time, header_stamp]`;
2. interpolates base position and unwrapped yaw from `/odom_rf2o`;
3. assigns each ROS bin its approximate clockwise acquisition time;
4. transforms each endpoint into the odometry frame at its beam time;
5. transforms it back into the laser frame at the scan-end reference pose;
6. rebins the endpoint, keeping the nearest return on collisions; and
7. publishes the corrected scan at the original end stamp with
   `time_increment = 0`, because all output points share one reference pose.

The source capture is never edited.  Scans without full odometry coverage are
passed through unchanged and counted in the result instead of extrapolated.

## Gates

### 1. Geometry and timing gate

- Stationary input must remain geometrically unchanged.
- Synthetic translation, rotation, yaw wrap, acquisition order, collision,
  and missing-coverage cases must pass unit tests.
- The real capture must produce finite diagnostics with no writer/database
  changes and no silent scan loss.

### 2. Same-data replay gate

Compare the deskew replay with the exact strict baseline and the rejected
rotation-filter trials.  Require:

- zero late replay messages and a saved map;
- final closure no worse than 0.15 m and 10 degrees;
- no major loss of mapped free space;
- fewer isolated occupied cells/components or visibly straighter, more
  continuous walls; and
- no new doubled walls or closed false passage at the L corner.

If the map is merely different, or closure improves while navigable structure
gets worse, reject the candidate rather than tuning the matcher around it.

### 3. Sensitivity gate

Only after the first replay passes, test bounded timing alternatives (for
example, a small scan-time scale adjustment) one at a time.  A result that
depends on a narrow magic value is not robust enough for the robot.

### 4. Live opt-in gate

Implement live deskew only after the offline evidence is positive.  The live
node must wait for motion history, expose coverage/correction counters, fall
back safely, and leave the existing raw scan and RF2O paths available.  Verify
the exact LiDAR model, scan direction, scan boundary, rate, mounting transform,
and timestamp convention before enabling it.

### 5. Physical and navigation gates

Run stationary, straight, turn-pair, and closed-route trials, followed by a
held-out hallway.  Preserve closure across repeated runs.  Finally inflate the
map with the documented 0.22 m footprint plus 0.05 m clearance per side and
verify that real passages remain connected before autonomous navigation.

## Stop conditions and fallback

Stop pursuing this implementation if corrected replay cannot beat the strict
baseline on the same capture, if results are highly sensitive to uncertain
timing, or if correction damages closure.  The safe fallback is guarded-strict
mapping with slower turns and deliberate pauses; scan filtering remains a
diagnostic, not the production solution.

## Reproducibility

Every candidate run records the source commit, database and parameter hashes,
laser transform, deskew flag, timing diagnostics, logs, map hashes, and archive
hash.  Baselines are retained and never overwritten.

## First replay decision (2026-11-24)

The first same-data deskew replay was technically valid but did not pass the
navigation-quality gate.  Relative to the strict baseline, endpoint fragments
and isolated occupied pixels decreased modestly and closure was preserved, but
the false wall remained, accepted scan corrections fell from 12 to 11, and the
largest region retaining 0.16 m obstacle clearance decreased from about
2.98 m2 to 2.33 m2.  Live deskew and scan-time parameter sweeps are therefore
paused.

The next bounded step is endpoint source attribution on the existing capture.
It will compare outbound, turnaround, and return observations and separate
stationary, translating, and turning scans.  This determines whether the false
structure is tied to turn timing, disagreement between route passes, persistent
sensor geometry, or a short-lived obstacle before another algorithm or physical
experiment is authorized.

## Keyframe attribution decision (2026-11-25)

The endpoint diagnostic reproduced all 29 mapper insertions exactly.  Although
the complete outbound and return streams agreed within one 0.05 m cell for
87--93% of active cells, the sparse map-building scans agreed for only 44--58%.
Seventeen of the 29 keyframes were captured during rotation or simultaneous
rotation/translation, 11 during straight translation, and one while stationary.
The saved map is therefore dominated by sparse, inconsistent turn views even
though the underlying stream is substantially more repeatable.

The next replay tests one coherent scan-selection policy, not a matcher tune:
suppress scans rotating more than 1 degree during acquisition, then reduce only
straight-line insertion spacing from 0.5 m to 0.25 m to restore coverage.  All
guarded-strict response and correction limits remain unchanged.  Accept this
policy only if it preserves closure, improves clearance-connected free space,
and removes or materially weakens the false wall relative to both the strict
baseline and the earlier rotation-filter-only diagnostic.

## Stable-0.25 decision and final capture-selection test (2026-11-25)

The combined 1-degree rotation filter and 0.25 m insertion spacing failed the
navigation-quality gate.  It accepted no matcher corrections, ended 0.474 m
from closure, increased occupied fragmentation from 262 to 351 components,
reduced the largest 0.16 m-clearance region from about 2.98 m2 to 2.31 m2, and
left the false horizontal wall visible.  Matcher diagnostics explain why:
the median proposed translation correction was about 0.171 m, near the search
boundary, and all 29 such corrections were rejected by the guarded limit.
This is longitudinal ambiguity in the short hallway, not evidence that the
translation guard should be relaxed; the earlier 0.12 m relaxation also made
the map worse.  The 0.25 m candidate is rejected and the 0.5 m strict baseline
gate is restored.

One final same-capture selection test is justified by the deliberate pauses in
the route: retain only scan revolutions spanning at most 0.003 m translation
and 1 degree rotation.  This implements a bounded stop-and-scan policy without
changing matcher tolerances or inventing geometry.  The two filters must report
independent counts over every scan.  Accept only if closure is at most 0.15 m,
the false wall materially weakens, occupied fragmentation does not exceed the
strict baseline, and the largest 0.16 m-clearance region reaches the baseline's
roughly 2.98 m2.  If it fails, stop tuning this capture and move to physical
LiDAR/environment inspection plus independent translation-odometry validation.

## Stationary-scan decision (2026-11-25)

The final selection replay was technically clean but failed the map-quality
gate.  Both motion filters classified all 1,558 scans independently and 803
revolutions survived their intersection.  The mapper inserted 13 states,
accepted three guarded corrections, and preserved strong closure at 0.055 m
and 2.90 degrees.  Occupied fragmentation fell from 262 to 177 components, but
mapped free cells fell from 10,133 to 6,859 and the largest connected region
with 0.16 m clearance collapsed from about 2.98 m2 to 1.08 m2.  The visual map
remains sparse and contains long false barriers/rays.  Good closure alone is
therefore not sufficient for navigation, and stop-and-scan filtering is
rejected as the production solution.

This completes same-capture mapper, motion-selection, and deskew tuning.  Do
not run more threshold sweeps on this database.  The next evidence must
separate two remaining causes: inconsistent LiDAR returns/physical geometry,
or incorrect translation poses between known stops.  First audit stationary
scan repeatability and return quality at repeated poses, then perform a short
tape-measured translation validation with a rigid, level sensor in a controlled
scene.  Only after one cause is identified should mapping code change again.

## Measured-boundary turn decision (2026-12-01)

A synchronized raw LiDAR/Phidget capture in a measured right-angle corner now
removes the largest uncertainty in the earlier deskew trial: the bridge recorded
the serial reader's physical start and end boundary for every revolution.  The
600-scan capture had no boundary-chain errors, overflows, recoveries, timeouts,
or angle-order reversals.  The corner fit was 90.00 degrees with walls at about
0.709 m and 0.996 m, consistent with tape measurements.

The original analysis incorrectly reported a 45.2-degree turn because it chose
only the longest of three motion bursts.  Correct integration gives 81.26
degrees over the capture.  Independent stationary before/after LiDAR alignment
gives 80.8--82.15 degrees across 27 reference-window, post-window, and range
combinations (median 81.5 degrees).  The angle discrepancy is therefore a test
control issue, not evidence of an IMU scale error.  The current keyboard helper
depends on terminal key repeat while a 0.15 s watchdog is active, which split
the maneuver into approximately 18.3, 16.2, and 45.2 degree bursts.

Measured timing produces a motion-specific improvement.  Across all 36 scans
rotating by at least 0.1 degree during acquisition, current publish-stamp wall
support within 1 cm was 58.4%.  Measured boundary-end timing reached 67.9%, and
per-point timing based on raw clockwise angular progress reached 72.6%.  Median
wall residual fell from 5.34 mm to 3.04 mm and the bounded p95 residual fell
from 49.4 mm to 24.6 mm.  For the 25 scans rotating 2--3.4 degrees per
revolution, mean 1 cm support rose from 52.9% to 71.7%.  A stationary control
was unchanged at 73.6%, supporting a motion-timing explanation rather than a
general wall-fit artifact.

Do not enable live deskew yet.  First repeat one externally referenced 90-degree
turn with command-event logging, five stationary seconds on each side, and no
translation.  Require LiDAR and integrated IMU rotation to agree within 2
degrees and both to be within 5 degrees of the floor reference.  If this gate
passes, implement two opt-in same-data candidates: measured boundary-end stamps
and raw-angle-progress per-point correction.  Compare them against the exact
guarded-strict baseline; preserve the existing matcher, closure policy, raw
scan topic, and a safe fallback.  Advance to live mapping only if corrected
corner geometry improves without reducing closure or navigation clearance.

## Externally referenced turn and clock-offset decision (2026-12-02)

The command-logged repeat is internally valid.  It contains 557 LiDAR scans,
2,216 IMU samples, 211 stationary scans before motion, and 241 after motion.
There were no reader overflows, recoveries, partial-scan discards, IMU drops,
or scan-boundary chain errors.  The physical revolution median was 73.62 ms;
the current publish stamp was a median 11.65 ms after the measured boundary
end.  Teleop recorded three commanded-motion episodes totaling 2.653 s.  The
last stop came from the 0.15 s watchdog rather than a Space key, so command
history is known rather than inferred.

The robot did not turn 90 degrees.  Bias-corrected IMU integration gives
83.76 degrees, while independent before/after LiDAR profile alignment gives
83.70 degrees for all nine combinations of scan window and 1.5--2.5 m range.
The 0.06-degree sensor disagreement passes the sensor-consistency gate by a
wide margin and supports a real roughly 6-degree underturn.  Because the floor
alignment was reported only as approximate, this capture does not meet the
separate absolute-reference gate and must not be described as a measured
90-degree validation.

The repeat also exposes a cross-sensor time offset that must be resolved before
choosing a deskew implementation.  The current IMU `DeviceTimeMapper` anchors
the first device timestamp to callback receipt and explicitly does not estimate
USB delivery latency.  On this capture, raw-angle-progress correction has its
best wall agreement when LiDAR ray times query IMU poses 20--25 ms later.  The
optimum is 25 ms in both temporal halves and both odd/even scan partitions
(one partition rounds to 20 ms).  Applying the same held-out analysis to the
independent 2026-12-01 capture also selects 25 ms in every partition.  On the
new capture, the fixed 25 ms candidate raises moving-point support within 1 cm
from 40.0% under the publish-stamp model to 68.3%, raises 2 cm support from
75.7% to 87.1%, and lowers the median residual from 12.29 mm to 7.16 mm.

This is evidence for a stable IMU-to-LiDAR offset, not yet proof that the cause
is USB latency or that 25 ms is production-safe.  The next hardware action is
one otherwise identical clockwise turn.  A real clock offset must retain the
same positive time correction when rotation direction reverses; a geometry or
sign artifact will not.  Do not tune the matcher, enable live deskew, or hard
code 25 ms before this direction-reversal gate.  If it generalizes, implement
an opt-in configurable IMU acquisition-latency correction, retain zero as the
fallback, and then compare publish, boundary-end, and per-ray timing on saved
route data before a live mapping trial.

## Clockwise reversal result and revised decision (2026-12-02)

The clockwise control passed its capture-validity gates.  It contains 482
LiDAR scans and 1,938 IMU samples with zero boundary-chain errors.  There were
246 stationary scans before the turn, 120 after it, and 34 scans containing
more than 0.1 degree of motion.  Physical revolution duration was 73.63 ms at
the median, and the publish stamp followed the measured boundary end by
11.42 ms at the median.  Teleop recorded five short command episodes totaling
2.940 s, including an explicit Space stop.

This turn was also a real underturn.  Bias-corrected IMU integration gives
-82.36 degrees, while before/after LiDAR profile alignment gives -82.30 to
-82.35 degrees over all nine combinations of scan window and 1.5--2.5 m range.
The roughly 0.06-degree disagreement repeats the counterclockwise sensor
agreement and rules out IMU scale or sign error as the explanation for the
reported underturns.

The direction-reversal gate rejects the fixed +25 ms correction.  Every
clockwise temporal split, odd/even partition, scan-window choice, and tested
range limit selects 0 ms; +25 ms degrades the result.  Therefore the earlier
counterclockwise optimum was a direction- or scene-dependent residual, not a
portable clock calibration.  Do not hard-code an IMU-to-LiDAR latency offset.

Measured per-ray acquisition timing remains useful.  On the clockwise moving
scans, zero-offset raw-angle-progress correction raises endpoint support within
1 cm from 36.5% under publish-stamp timing to 66.2%, raises 2 cm support from
59.5% to 84.8%, and lowers median residual from 14.54 mm to 7.39 mm.  Reversing
the acquisition order performs substantially worse, while applying the same
correction to stationary scans changes the metrics by less than 0.04 percentage
point.  This supports the acquisition order and the need to use measured scan
boundaries, but it is not yet a navigation-map qualification.

The next implementation candidate is consequently zero-offset planar SE(2)
deskew using measured boundary timing, Phidget yaw, and independent wheel
translation.  RF2O translation must not be used to deskew the same scan stream
that RF2O consumes because that would create a circular estimator.  Keep this
candidate opt-in and restricted to `wheel_imu_yaw`; preserve the unmodified
scan and guarded-strict baseline.  Before another route, add the deskew relay,
unit-test stationary/translation/rotation/fallback behavior, and run a
stationary stack smoke test.  Then use one controlled L-route A/B to decide
whether it improves corner geometry, pass overlap, closure, and 0.16 m-clearance
connectivity.  Stop this branch if those map-level measures do not improve.

Implementation status: candidate `15d41db` adds the opt-in relay and its
configuration gates.  It uses measured boundary-end stamps, zero clock offset,
wheel-plus-Phidget poses, scan-end reference geometry, startup-only scan drops,
and fatal post-readiness pose-coverage loss.  The replay runner can now select
recorded raw `/scan` or corrected `/scan_slam`, allowing both maps to come from
one physical capture.  The candidate has not yet passed its Jetson Python 3.6
or stationary ROS-stack gates; follow `LIVE_DESKEW_RUNBOOK.md` before motion.
