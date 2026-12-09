# Map quality recovery plan

> **Status (2026-12-09): completed investigation and decision log.** Read the
> final corrected-yaw/range-transfer sections for the outcome. Current next
> actions are in `INDOOR_NAVIGATION_HANDOFF.md`.

## Objective and decision rule

Produce a repeatable occupancy map that preserves the demonstrated closed-route
pose closure and leaves the real hallway connected after applying the documented
0.16 m center-to-obstacle clearance.  A visually different map is not success.
The map must support a saved-map localization trial and a supervised short route.

At this early stage, the original home replay had completed its purpose:
deskewing, rotation filtering, denser keyframes, range limiting, relaxed matcher
corrections, and stationary-only selection did not make that incorrectly
oriented capture navigation-ready. The later measured-wall and held-out replay
work identified the faulty LiDAR extrinsic, qualified yaw zero, and produced
the clean map described in the final sections of this document.

## Current evidence

- The strict baseline closes within 0.074 m, but contains false barriers and
  fragmented walls.
- Offline planar deskew changes the scans and modestly reduces occupied
  fragmentation, but leaves the false wall and reduces the largest 0.16 m
  clearance-connected region from about 2.98 m2 to 2.33 m2.
- The complete outbound and return streams overlap within one 0.05 m cell for
  87--93% of active cells, while the 29 mapper keyframes overlap for only
  44--58%.
- A final scan-selection replay publishes 803 revolutions acquired below
  0.003 m translation and 1 degree rotation.  It closes within 0.055 m and
  2.90 degrees, but its largest clearance-connected region is only 1.08 m2 and
  false barriers remain.
- The bridge preserves RPLIDAR quality values, but the mapper does not use them.
- The captured replay contains resampled 360-bin scans, not the original raw
  measurement order.  Scan duration is publication-to-publication time, and
  the bridge stamps after a completed revolution.  Exact beam timing is
  therefore not available in this database.
- LiDAR height is measured, but base-to-LiDAR x/y and yaw remain provisional.

These results make intra-scan motion a secondary contributor rather than the
complete explanation.  The leading alternatives are unstable/incorrect LiDAR
returns, an incorrect physical transform or scan plane, and inter-scan
translation-pose error in a geometrically ambiguous hallway.

## Phase 1: existing-data stationary repeatability audit

### Action

Analyze every stationary episode in the captured database without running
SLAM.  For each episode, measure:

- valid bins per scan and RPLIDAR return quality;
- per-angle median range and median absolute deviation;
- the fraction of repeatedly observed bins stable within 0.05 m;
- pose drift during the episode; and
- endpoint overlap between temporally separated episodes at nearly the same
  recorded pose, especially the initial and final stops.

### Interpretation

- **Poor within-stop repeatability:** prioritize sensor mounting, levelness,
  reflections, raw quality filtering, and resampling.  Do not tune odometry.
- **Good within-stop repeatability but poor same-pose revisit agreement:**
  inspect base-to-LiDAR calibration, environment changes, and accumulated pose
  error.
- **Good within-stop and revisit agreement:** the LiDAR is sufficiently
  repeatable for the scene; prioritize inter-stop translation pose and mapper
  observability.

This phase uses the immutable database and must emit thresholds, counts, and a
machine-readable report.  It is diagnostic only and cannot alter a map.

### Phase 1 result (2026-11-25)

The audit observed all 1,558 mapper scans, classified 802 as stationary, and
formed 13 stationary episodes containing 685 scans.  Within an episode, the
median stable-bin fraction was 1.0 and the median episode's 95th-percentile
per-bin range MAD was 0.00642 m.  Twelve of thirteen episodes had every
well-observed bin stable within 0.05 m.  Random stationary LiDAR noise is
therefore not the dominant map failure in this capture.

The initial and final stationary episodes were separated by 83.4 s.  Recorded
odometry placed them 0.055 m and 2.00 degrees apart, but only 53.8% and 56.7%
of their endpoint cells agreed within one 0.05 m cell.  A bounded rigid search
over +/-0.20 m and +/-10 degrees found a +0.100 m x, -0.075 m y, -2.0 degree
correction that raised the two directional overlaps to 93.5% and 94.5%.  The
search evaluated 6,069 poses and used no SLAM or map feedback.

This is positive evidence for Branch B: the same sensor observations are
highly repeatable and can be reconciled by a small pose correction, while the
recorded inter-stop pose does not align them.  It is not yet independent ground
truth because odometry selected the episodes and a geometric search found the
correction.  The next physical action is therefore the measured transform plus
taped translation-pose validation in Phase 3; another deskew or matcher change
is not justified first.

## Phase 2: controlled sensor and transform validation

Perform this only after Phase 1 determines what must be distinguished.

1. Measure base-link origin and LiDAR x, y, z, and yaw.  Check that the acrylic
   mount is rigid and level and that the scan plane misses the chassis, floor,
   cables, and wheels.
2. Place the stationary robot in a controlled scene containing one flat wall
   and one 90-degree corner at measured distances.  Remove people and reflective
   movable objects.
3. Capture at least 600 raw fractional-angle measurements with acquisition
   order and quality enabled.  Repeat without moving the robot, then repeat
   after a measured 90-degree reorientation.
4. Evaluate wall residual, corner angle, per-angle variance, invalid-return
   rate, quality distribution, and repeatability.  A candidate quality cutoff
   is allowed only if the controlled data shows that it removes unstable
   returns without erasing the wall or corner.

### Gate

Do not resume moving SLAM until stationary walls are continuous and repeated
captures agree within one 0.05 m cell for at least 90% of well-observed wall
endpoints.  If this fails, repair the mount/scan plane or preprocessing first.

## Phase 3: independent translation-pose validation

Use a taped hard-floor path with a distinctive stationary corner visible to the
LiDAR.  Mark 0 m, 1 m, and 2 m.  Start stationary, drive slowly to each mark,
stop for five seconds, and record checkpoints.  Repeat forward and backward.
Heading should remain fixed; this is not a mapping trial.

Compare RF2O raw translation, fused translation, lateral error, and the rigid
alignment of median stationary scans.  Require distance error below 0.05 m per
meter and lateral error below 0.05 m over 2 m before relying on that pose stream
for map construction.

- If scan alignment shows the physical motion correctly but odometry does not,
  improve or replace translation sensing.  Wheel encoders, optical flow, or
  visual odometry are stronger long-term options than widening the scan matcher.
- If odometry and stationary scans both agree, the remaining issue is mapper
  observability/keyframe construction rather than raw sensing.

## Phase 4: select one implementation branch

### Phase 3 result and Phase 4 gate (2026-11-27)

The measured 0--3--6--3--0 ft translation trial completed with valid timing and
no RF2O estimate rejections.  At the full 6 ft mark, fused radial distance was
1.810 m versus 1.829 m measured (-0.019 m).  The return 3 ft checkpoint was
0.913 m versus 0.914 m measured (-0.001 m), and final fused closure was 0.034 m
and 1.2 degrees.  The first 3 ft stop read 0.968 m (+0.054 m), slightly outside
the 0.05 m/m target, but the other measured stops do not show a systematic
scale error.  A swivel-caster event caused a visible return-path veer and a
manual heading correction, so this trial does not independently qualify the
lateral-error requirement.

The replay contained 3,213 stationary scans in seven dwell-qualified episodes.
Median within-stop p95 range MAD was 0.00815 m and the initial/final median
endpoints overlapped within one 0.05 m cell by 89.6% and 91.2% using the
recorded pose.  A 0.075 m lateral correction raised overlap to 95.6% and 94.7%.
This supports short-route pose consistency but leaves a small lateral ambiguity
that could be physical final offset, caster motion, or pose error.  It does not
justify replacing translation sensing before testing mapper observability.

The next authorized test is therefore a single Branch C offline comparison,
not another parameter sweep.  Consolidate each genuine stationary episode to
one per-angle temporal-median scan while replaying the original odometry and TF
unchanged.  Episode selection is fixed before looking at map output: at most
0.003 m and 1 degree motion during a scan, at most 0.03 m and 2 degrees spread
within an episode, no gap above 0.30 s, at least eight scans, and a valid return
in at least 60% of episode scans.  The old L-route should yield 13 consolidated
scans; the translation validation should yield seven.

Compare the L-route temporal-median map against the immutable strict baseline
and the prior 803-scan stationary-only replay.  Continue Branch C only if it
removes or materially weakens the known false barrier without degrading pose
closure or 0.16 m-clearance connectivity.  If the sparse old capture fails,
one new forward-only route with five-second stops every 0.25--0.30 m is allowed;
that capture tests the planned operating method rather than another threshold.
If both the old-capture comparison and the dense-stop confirmation fail, stop
Branch C and revisit lateral pose sensing or an alternative mapper.

### Sparse stationary-median result (2026-11-27)

The bounded-memory confirmation replay passed scheduling with zero late
messages (maximum lateness 0.135 s) and published exactly 13 median scans.  Its
map was byte-for-byte identical to the earlier timing-failed diagnostic map,
so the result is reproducible and not caused by the original scheduler stalls.

Median consolidation reduced occupied 8-connected components from 177 in the
803-scan stationary-only map to 150, and isolated occupied cells from 102 to
71.  However, mapped free cells fell from 6,859 to 5,600 and the largest region
retaining the conservative 0.16 m center clearance fell from 0.870 m2 to
0.708 m2.  The central false-barrier structure remains visible.  The old
capture therefore fails Branch C qualification: suppressing repeated scans is
not enough when its physical stops are roughly 0.75--1 m apart.

No more replays or thresholds are authorized on that capture.  The single
remaining Branch C test is a new forward-only L-route with stops every 1 ft
(0.305 m), five seconds stationary at each stop and after each turn, and no
reverse driving.  Record the normal continuous streams once, then produce two
offline maps from the immutable database: unfiltered strict baseline and the
fixed stationary-median policy.  Judge both with the same false-opening review,
occupied fragmentation, and 0.16 m-clearance connectivity.  If the dense-stop
median map does not materially improve connectivity and preserve closure, stop
Branch C rather than tuning its thresholds.

### Dense-stop capture status (2026-11-27)

The dense-stop L-route capture completed at commit `3b4c372` with valid timing,
fresh streams, 4,205 recorded `/scan_slam` messages, and 30 checkpoints.  The
fixed drive speed was 0.15.  Most consecutive translation checkpoints were
0.25--0.35 m apart.  Fused-odometry start-to-final closure was 0.009 m and 2.5
degrees; the live strict SLAM pose closed within 0.075 m and 1.7 degrees.  The
live map is not navigation-usable: after conservative 0.16 m center-clearance
inflation its largest connected region is 695 cells (1.738 m2), and 68 of 185
unique trajectory cells are blocked after inflation.

The operator reported heading corrections, displaced physical foot markers,
and manually freeing the caster after the 180-degree turn.  These disturbances
mean the run is not independent geometric ground truth and cannot qualify a
navigation map.  They do not invalidate the planned mapper comparison because
the strict baseline and stationary-median candidate will replay the same
immutable sensor and pose streams.  Run the fixed selector audit first, then
exactly one strict replay and one stationary-median replay.  Do not adjust the
episode thresholds after inspecting either map.

### Dense replay insertion-gate correction (2026-11-27)

The fixed selector reproducibly found 46 qualified episodes from 3,087 of
4,205 scans.  The strict replay retained 9,508 free cells and a largest
0.16 m-clearance component of 694 cells.  The first median replay reduced
occupied fragmentation but retained only 6,746 free cells, reduced the largest
clearance component to 626 cells, and left the trajectory blocked fraction
unchanged at 36.8 percent.

The SLAM log showed that this replay did not actually exercise dense keyframes:
46 median scans were published, but the mapper inserted only 15 because its
unchanged 0.50 m travel gate discarded most of the deliberately spaced 0.30 m
stops.  The repository already contains and tests the
`guarded_strict_stable025` configuration, which differs from strict only by a
0.25 m minimum travel distance.  One final median replay with that profile is
authorized as an implementation correction chosen from the physical stop
spacing, not from map output.  All episode-selection and sequential-matcher
safety thresholds remain fixed.  If the corrected replay does not materially
improve clearance connectivity and the known false barrier, stop Branch C;
do not try another travel distance or median threshold.

### Branch C final result and pose isolation (2026-11-27)

The corrected 0.25 m gate inserted 24 scans instead of 15, confirming that the
dense-stop implementation correction took effect.  It did not qualify: the
largest 0.16 m-clearance component fell to 613 cells (1.533 m2), compared with
694 cells (1.735 m2) for strict baseline, and the false-wall/fan structures
remained.  The trajectory blocked fraction improved from 36.8 to 32.9 percent
but remained far from a connected navigation route.  Eighteen of 23 sequential
matches were rejected by the fixed safety guards, mostly because the requested
translation corrections exceeded 0.05 m.  Branch C is stopped.

A Karto-free attribution projected the same 46 stationary median scans directly
at their recorded fused-odometry poses.  Outbound and return endpoints agreed
within one 0.05 m cell by only 64.6 and 62.3 percent.  The 0.25 m keyframe subset
agreed by only 63.5 and 64.7 percent.  A bounded global correction search over
+/-0.20 m and +/-10 degrees could raise the keyframe symmetric minimum only to
68.4 percent; its best coarse correction was +0.05 m x, +0.05 m y, and 0 degrees.
The all-median search did not improve the original symmetric minimum.  The
inter-pass discrepancy therefore varies along the route and cannot be repaired
by one end-of-route transform.

This evidence selects Branch B.  Stationary LiDAR observations are repeatable,
deskew and stop medians do not restore connectivity, and pose-only projection
already contains the duplicated geometry.  The next work must independently
measure or replace translation/planar pose; no further scan-selection, travel
gate, or sequential-matcher sweep is authorized on this capture.

### Branch B hardware path (2026-11-27)

The apparent Waveshare JetBot ROS AI Kit chassis already contains the most
promising independent translation sensor.  Waveshare documents AB-phase Hall
encoders on both drive motors, closed-loop motor speed control, and wheel
odometry output.  Its official `jetbot_pro` ROS package documents raw encoder
odometry on `/odom`, encoder measurements on `/motor/lvel` and `/motor/rvel`,
and an encoder-plus-IMU estimate on `/odom_combined`:

- https://www.waveshare.com/wiki/JetBot_ROS_AI_Kit
- https://www.waveshare.com/wiki/View_Node_Topics_with_ROS
- https://github.com/waveshare/jetbot_pro

This is not yet proof that the present robot has the manufacturer driver or
firmware installed.  The documented package is ROS 1, while the current mapper
uses ROS 2 Eloquent and drives the motors through the Python JetBot API.  Do not
install, launch, bridge, or modify firmware until a no-motion inventory has
identified the expansion-board serial device, installed ROS distributions,
existing `jetbot_pro` files, and any live encoder/odometry topics.

If the stock encoder stream is available, record raw wheel odometry alongside
the existing RF2O, IMU-yaw, scan, and TF streams before changing fusion.  First
qualify it on the taped 0--1--2--1--0 m straight path using scale, lateral
closure, repeatability, and dropout checks.  Only then add a configurable
wheel-translation/IMU-yaw candidate and repeat the Karto-free outbound/return
endpoint attribution.  Resume mapping only if pose-only endpoint agreement and
the independent distance gate improve.  If the stock stream is unavailable,
inspect the official protocol and implement the smallest read-only ROS 2
encoder bridge; visual odometry or optical flow remain fallbacks rather than
the first implementation.

The no-motion inventory found ROS 2 Eloquent only: no ROS 1 installation,
`jetbot_pro` package, live odometry topic, or ROS 2 chassis package.  It did
find the RP2040 as a TinyUSB composite device with stable links for
`/dev/ttyACM0` and `/dev/ttyACM1`; the independent CP2102 device is
`/dev/ttyUSB0`.  Waveshare's launch file selects `/dev/ttyACM0` at 115200 baud.
Its source defines a checksummed 45-byte telemetry frame containing accumulated
planar pose, per-cycle motion, measured wheel speeds, motor setpoints, and IMU
data.  The next gate is a five-second receive-only probe of the stable `if00`
device link.  The probe must not send the manufacturer's parameter, PID, or
continuous velocity frames.  Only after the real firmware frame rate and
layout pass this gate may the decoder become a ROS 2 publisher and recorder
input.

The receive-only stationary probe passed on the stable `if00` link: 251 valid
45-byte type-1 frames in 5.042 s (49.78 Hz), with zero checksum failures,
decode failures, discarded bytes, or buffer overflows.  Both measured wheel
velocities and setpoints remained exactly zero, accumulated x/y stayed zero,
and reported yaw stayed fixed at 0.042 rad.  This validates the documented
transport and field layout without establishing moving accuracy.

Before publishing or fusing the estimate, capture every raw decoded frame with
host receipt timestamps during one measured translation trial.  Align the
capture to existing checkpoints offline and compare encoder odometry, RF2O,
the fused pose, and tape measurements.  This preserves the encoder stream as
independent evidence and prevents a plausible-looking ROS topic from being
accepted before its scale, signs, dropout behavior, and return closure are
known.

The full-capture smoke test also passed: 254 frames in 5.081 s (49.99 Hz), a
maximum receipt gap of 0.0221 s, clean signal shutdown, and zero parser or
decoder errors.  The next physical test is fixed in advance: remain at one
heading, move 0--3--6--3--0 ft on hard floor, and drive backward for the return
rather than turning.  Stop for five seconds and record a checkpoint at every
mark.  Do not correct heading while moving; stop and annotate any caster event
or unavoidable intervention.  Record the normal trial and raw encoder stream
simultaneously, then align them by host time offline.

Encoder qualification requires zero parser/decode failures, at least 45 Hz,
no active-run receipt gap above 0.10 s, distance error no greater than 0.05 m
per measured meter at the 3 ft and 6 ft marks, and final position closure no
greater than 0.05 m.  RF2O is a comparator, not ground truth.  Failure selects
calibration or another independent sensor; success authorizes a configurable
wheel-translation/Phidget-yaw odometry candidate, followed by pose-only
endpoint attribution before any new map.

An offline audit of Waveshare's official firmware download found only the
compiled `jetbot ros code.uf2` image (SHA-256
`35f6ac5b59ceec62a0dae1647ef7c3c207aa13f32be8f330d046f9556e366b69`),
not the RP2040 source.  The image exposes no useful odometry-equation strings.
The official host source establishes the field meanings and shows that it
sends configurable linear and angular correction factors, but it does not make
the firmware's integration math or present correction state independently
auditable.  Do not infer accuracy from the manufacturer's field labels.  The
measured fixed-heading trial is therefore an irreducible qualification step,
not a repeat of the earlier RF2O translation trial.

The checkpoint analyzer now turns that trial into a predeclared automatic
decision.  It projects accumulated wheel pose along and across the initial
heading, checks each nonzero taped distance, lateral deviation, return closure,
checkpoint timestamp alignment, decoded frame rate, maximum receipt gap, and
all parser error counters.  The intended expected-distance sequence is
`0,0.9144,1.8288,0.9144,0` meters.  This analysis must be used unchanged before
any encoder scale calibration or wheel/IMU fusion is implemented.

### Raw wheel-velocity calibration result (2026-11-29)

The measured fixed-heading run completed with valid timing and no steering
corrections.  Capture transport passed for 322.9 seconds at 49.995 Hz, with a
0.0372-second maximum receipt gap and zero decode, checksum, framing, discard,
or overflow errors.  An extra `L` checkpoint at the final zero-foot mark was
followed by the automatic `Q` checkpoint, producing six rather than five
checkpoints; both describe the same stationary position and do not invalidate
the run.

The RP2040 accumulated pose and per-cycle delta fields remained frozen for the
entire physical motion.  They are not usable under the present receive-only
configuration.  The raw measured wheel-velocity fields did respond, however:
the left and right channels ranged from -20 to +18 and -20 to +17 respectively,
with nonzero measurements during every driven leg.  This selects host-side
integration of the raw wheel measurements rather than attempting to enable or
trust the opaque firmware pose integrator.

A timestamp-clipped trapezoidal integration of the mean left/right velocity
over the four measured legs gives a least-squares calibration of
`-0.007621337662870547 m/(tick*s)`.  When applied back to this calibration run,
the 3 ft outbound, 6 ft, and 3 ft return absolute-position errors are 0.0392 m,
0.0201 m, and 0.0267 m; return closure is 0.0289 m.  Maximum left/right distance
disagreement is 0.0067 m.  These values meet the numerical gates, but they are
not an independent validation because this same run selected the scale.

The next physical gate is fixed before further implementation: keep the same
heading and drive `0--2--5--2--0 ft`, returning backward, at drive command 0.15
on hard floor.  Use the calibration above unchanged.  Require transport to
pass, each nonzero absolute position to remain within 0.05 m per measured
meter, return closure no greater than 0.05 m, and left/right disagreement no
greater than 0.05 m.  A pass authorizes the configurable wheel-translation plus
Phidget-yaw ROS 2 odometry candidate.  A failure does not authorize fusion and
must be attributed to scale variability, velocity semantics, slip, stopping
ground truth, or dropout before another mapping run.

### Independent wheel validation and guarded candidate (2026-11-30)

The held-out `0--2--5--2--0 ft` run used the fixed scale above without refitting
and met the physical-validity conditions: no steering correction, collision,
manual repositioning, or caster event; the robot remained nearly straight and
finished within a few centimeters of its starting point.  The receive-only
capture sustained 49.99 Hz with a 0.0348-second maximum gap and no parser,
checksum, decode, discard, framing, or overflow error.  Absolute-position error
was 0.0013 m at 2 ft outbound, 0.0572 m at 5 ft, and 0.0150 m at 2 ft return;
closure was 0.0421 m and maximum integrated left/right disagreement was
0.0045 m.  All predeclared validation gates passed with the unchanged
`-0.007621337662870547 m/(tick*s)` scale.

A Karto-free A/B projection then replaced only RF2O translation with integrated
wheel translation while retaining the same recorded Phidget-yaw timeline.  The
all-scan outbound/return one-cell overlap was already saturated and remained
essentially unchanged (RF2O 96.75/95.23 percent; wheel 96.51/95.37 percent).
For the stationary one-scan/keyframe comparison, wheel translation improved
the two directional one-cell overlaps from 29.94/38.73 percent to
37.70/42.01 percent.  The bounded keyframe symmetric minimum rose only from
42.36 to 43.45 percent.  This is positive but modest evidence: the straight
course independently qualifies wheel distance and does not show a regression,
but it does not reproduce the turns or false barriers of the failed L-route.

This evidence authorizes a guarded live candidate, not production adoption.
The implementation is an explicit `wheel_imu_yaw` mode.  A receive-only ROS 2
node integrates the two raw measured wheel-velocity channels into translation;
the existing qualified Phidget-yaw adapter supplies heading and publishes the
unchanged mapper interface `/odom_rf2o` and `odom->base_link`.  RF2O continues
on `/odom_rf2o_raw` as a checkpoint and replay comparator, and raw wheel
odometry is recorded on `/odom_wheel_raw`.  Serial path, velocity scale, and
maximum telemetry gap remain configurable and are written into every trial
manifest.  Existing `rf2o` and `imu_yaw` modes are unchanged.

Before another route, run one stationary startup/shutdown smoke test.  It must
show the wheel source and fused source readiness markers, at least 45 Hz wheel
telemetry, no runtime parser/decode errors, no gap above 0.10 seconds, fresh
`/odom_wheel_raw` and `/odom_rf2o`, and negligible stationary drift.  If that
passes, capture exactly one controlled L-route with this mode and the existing
strict matcher, retaining the replay database.  Compare wheel candidate,
RF2O comparator, pose-only endpoint attribution, false barriers, and 0.16 m
clearance connectivity.  Continue only if pose-only repeat-pass agreement and
navigation connectivity materially improve without degrading closure; do not
tune the wheel scale from the mapping result.

The first stationary smoke attempt exposed a transport scheduling defect rather
than a sensor or estimator failure.  Wheel telemetry remained clean at 50.13 Hz
with a 0.0457-second maximum gap, the Phidget published 2,785 samples without a
source gap above 0.10 seconds, and the replay recorder had zero drops or writer
errors.  The fusion node nevertheless stopped after its single-threaded
Eloquent executor accumulated 45 wheel messages: the oldest wheel stamp was
only 0.0158 seconds newer than the newest IMU stamp, showing that valid queued
IMU callbacks had fallen behind the equally fast wheel publisher.

The bounded repair continues integrating every approximately 50 Hz telemetry
frame but publishes the complete accumulated wheel pose at a configurable
20 Hz.  This does not decimate the distance calculation; it reduces only ROS
callback and recording load while leaving the 50 Hz telemetry qualification and
strict gap checks intact.  The publish rate is validated, passed explicitly to
the source process, and stored in both manifests.  Repeat only the stationary
smoke after unit tests pass.  Require no synchronization fatal, a bounded
pending queue that repeatedly drains, fresh fused output, zero recorder drops,
and stationary preflight PASS before authorizing any route.

The repeat stationary qualification passed at commit `752b450`.  During about
160 seconds of wheel-node runtime, all 7,994 valid telemetry frames were
integrated at approximately 50.0 Hz and 3,196 complete poses were published at
the configured 20 Hz.  The maximum telemetry gap was 0.0478 seconds, with no
parser, checksum, decode, discard, overflow, or fatal error.  Every five-second
fusion status report showed zero or one pending pose, zero too-old drops, and
published output no more than one message behind input.  The 148.3-second replay
recording wrote every received message with zero drops or writer errors and a
maximum queue occupancy of 15/4,096.  Scan/TF was 20/20, timing and stream
freshness passed, and stationary start-to-final fused/SLAM motion was 0.000 m
and -0.3 degrees.  This satisfies the stationary gate and authorizes exactly
one controlled closed L-route; it does not yet qualify moving accuracy or map
navigation.

The authorized closed L-route completed at commit `a3aba65`.  The operator
reported only slight drift, one small heading correction on the return, no
collision or manual repositioning, and physical closure within a few
centimeters with a small residual left turn.  Transport evidence is valid:
wheel telemetry remained near 50 Hz, the fused wheel/IMU pose published at
20 Hz, timing and stream freshness passed, and the replay recorder wrote every
message with zero drops or writer errors.  Fused wheel/IMU closure was 0.037 m
and 6.0 degrees; raw RF2O closure was about 0.013 m and 5.3 degrees; SLAM
closure was 0.139 m and 8.4 degrees.  The physical first segment after the
first 90-degree turn was shorter than the nominal one-foot spacing, so this
capture is valid for immutable same-input A/B analysis but not exact geometric
ground truth for every checkpoint.

The wheel candidate did not by itself produce a navigable map.  The raster
still contains duplicated wall bands, radial artifacts, and false barriers.
Karto created 29 states, accepted 12 sequential corrections, rejected 15 at
the 0.05 m translation guard, rejected one for low response, and logged no
loop closure.  Rejected matches requested an average 0.143 m translation
correction, while accepted matches averaged 0.006 m.  This means the guard is
working as intended and the close final pose is primarily odometric evidence,
not proof that scan matching recognized the loop.

Do not run another physical route or tune wheel scale from this map.  The next
gate is a read-only pose-only attribution on this exact replay database.  Pair
the recorded IMU yaw once with `/odom_rf2o` wheel translation and once with
`/odom_rf2o_raw` RF2O translation, project the unmodified scans that the live
mapper actually received, then compare outbound/return endpoint
overlap and bounded residual alignment.  If wheel translation materially
improves repeat-pass consistency but the map remains blocked, translation is
not the limiting subsystem and work moves to scan/self-return attribution and
keyframe/loop policy.  If it is neutral or worse, do not promote wheel
odometry; retain it as an independent comparator and return to the better
translation source.  A full SLAM replay substitution is justified only after
this cheaper Karto-free comparison identifies a meaningful difference.

The exact raw-scan translation A/B at commit `af0b3db` rejects wheel
translation as the map-quality solution.  With wheel translation, all-scan
one-cell overlap was 95.97/91.92 percent outbound/return and the bounded
symmetric minimum was 93.11 percent.  Pairing the same recorded IMU yaw with
raw RF2O translation produced 96.39/92.42 percent and 93.21 percent.  At the
actual 0.5 m/0.5 rad keyframe gate, wheel produced 42.10/33.28 percent
one-cell overlap and a 45.69 percent bounded symmetric minimum; RF2O produced
42.47/36.35 percent and 45.55 percent.  The small mixed differences are not a
material wheel advantage, and RF2O is slightly stronger on most direct
overlap measures.  Do not promote wheel translation or spend another route on
it.  Preserve it as an independent comparator, and retain raw RF2O plus
Phidget yaw as the working pose source unless later evidence changes this
decision.

The contrast between approximately 92--96 percent dense all-scan overlap and
only 33--42 percent gated-keyframe overlap is now the primary lead.  Even the
best bounded keyframe alignment, requiring roughly 0.11--0.14 m translation
and 2 degrees rotation, aligns only about 45.6 percent of endpoint cells.  A
weaker loop threshold would therefore invite false constraints rather than
repairing the observations.  Before changing Karto loop policy, inspect the
copied attribution images and quantify robot-fixed short returns by angular
bin, especially around the two antennas reported in the laser plane.  Only if
a stable contaminated sector is measured should an angular mask be replayed
as a one-factor candidate.  If no such sector exists, proceed to raw scan
ordering/timestamp validation against a controlled wall rather than further
odometry work.

The angular-return audit found no persistent close-return candidate in 4,781
scans.  At the estimated chassis +30 and -30 degree antenna directions,
minimum ranges were about 0.93 m and observation rates were 79--96 percent;
the antennas therefore are not supplying the false occupied endpoints.  Two
adjacent bins near chassis 154--155 degrees were permanently missing, with
their neighbors mostly missing.  That is a real fixed blind sector, but those
beams already contain no returns, so masking them cannot remove an occupied
barrier.  Reject angular masking unless later measured geometry contradicts
this audit.

The bridge timestamp-model audit reconstructs a nonzero post-acquisition
conversion delay from the identity `header interval - scan_time = current
conversion - previous conversion`.  After conservatively shifting the unknown
constant so the minimum delay is zero, the median lower bound is 5.19 ms, p95
17.32 ms, p99 25.34 ms, and maximum 44.89 ms.  Most pose effects are tiny, but
the rotational tail is relevant: p99 is 0.48 degrees and the maximum is 1.90
degrees, while translation remains below 4.5 mm.  These are lower bounds and
are concentrated where turn keyframes already show displaced wall bands.
This authorizes one immutable replay that changes only `/scan_slam` header
stamps by the reconstructed per-scan lower bound.  It does not authorize a
live bridge change.  Accept only if replay timing passes and map coherence,
false barriers, and final pose improve without a new failure; otherwise reject
this timestamp model and move to acquisition phase/order validation.

The immutable replay rejected that reconstructed timestamp model.  After a
future scheduling anchor and 0.5x playback removed control timing pressure,
the unchanged control passed with zero late messages and 0.024 s maximum
lateness.  It produced 30 Karto states (13 accepted and 16 rejected sequential
matches).  The corrected run changed scan-gate selection at the first turn,
produced only 29 states (12 accepted and 16 rejected), and triggered a
3.49-second processing pause followed by a 174-message catch-up burst.  Its
map therefore is not a valid quality comparison; diagnostically, it retained
the same duplicated walls and false barriers rather than showing a compelling
improvement.  Per-message timing outside the single burst remained normal, so
the failure is the interaction between the shifted scan pose/keyframe and the
mapper, not general Python correction overhead.

Do not rerun or tune this lower-bound model.  The bridge stamps a revolution
only after resampling and publishing work, while the database lacks the raw
serial boundary time needed to recover the unknown common offset.  The next
capture adds passive scan-start and scan-end boundary observations to the
bounded raw-input artifact without changing the published stamp or mapper
input.  Validate those observations on a stationary flat wall and corner
before considering a ROS-compliant first-ray stamp or live deskew.

The first passive home-table timing capture passed at commit `0fe1f0b` and is
valid for timing/order evidence, not controlled scene geometry.  All 600 scan
boundaries formed an unbroken chain.  Boundary duration was exceptionally
stable (0.07144 s median, 0.07270 s p99, 0.07673 s maximum), and 99.55 percent
of 127,224 adjacent raw angle steps followed the expected increasing hardware
order.  There were no read timeouts, recoveries, overflows, discarded partial
scans, or capture budget drops.

The current bridge stamp followed the measured end boundary by 0.01146 s at
the median and 0.01634 s at p99.  It therefore followed the first-ray boundary
by 0.08285 s at the median, 0.08828 s at p99, and 0.10176 s at maximum.  This
is much larger and better identified than the rejected database-only lower
bound.  The bridge's publication-to-publication `scan_time` also reported a
false 2.5635 s first scan versus a measured 0.07347 s revolution, and one later
processing pause inflated it by 0.01629 s.  Boundary duration itself did not
show those pauses.

These measurements justify a candidate that derives `scan_time` from adjacent
serial boundaries and represents first-ray time explicitly.  They do not yet
justify deploying it into moving SLAM: the table scene has no measured wall
geometry and no motion.  The next lab gate remains a stationary measured wall
and 90-degree corner using the same raw capture, followed by one slow,
controlled turn capture with synchronized pose.  Only those data may select a
live first-ray stamp or raw-order deskew implementation.

### Branch A: sensor/timing defect

Timestamp scan boundaries in the serial reader, preserve raw received order,
publish a ROS-compliant first-ray timestamp, and deskew raw fractional points
before one final resampling step.  Use direct high-rate IMU integration for
yaw and the independently validated translation source.  Validate on the known
wall/corner before any hallway map.

### Branch B: translation-pose defect

Keep the current conservative matcher and correct the pose source.  Do not use
the LiDAR-derived RF2O translation as both the error source and its own ground
truth.  Qualify the replacement on the taped path, then replay the controlled
corner and a closed route.

### Branch C: sensors and pose pass, hallway remains ambiguous

Use deliberate stop-and-scan mapping: stop every 0.25--0.30 m and after each
turn, form one temporal-median scan from several stationary revolutions, and
insert only that scan.  This is different from filtering the existing capture,
whose stops were 0.75--1 m apart.  If needed, compare one alternative mapper
only after this controlled input is available; switching SLAM stacks before
the sensor and pose gates pass is not authorized.

## Final qualification

The selected branch must pass, in order:

1. controlled wall/corner geometry;
2. taped translation and turn-pair tests;
3. a closed route with position closure at most 0.15 m and heading closure at
   most 10 degrees;
4. no false barrier across the known opening;
5. a connected route after 0.16 m clearance inflation; and
6. a held-out hallway followed by saved-map localization and one supervised
   short autonomous route.

Preserve every baseline and use exact source/input hashes.  Reject a candidate
that improves closure while reducing navigable connectivity.  Stop a branch
after one controlled correction and one held-out confirmation fail; do not
continue threshold tuning without new evidence.

## Live deskew L-route result and return-source attribution (2026-12-03)

The controlled same-capture A/B is valid.  Both 0.5x replays completed with
zero late messages.  Wheel-plus-Phidget odometry closed within 0.039 m and
1.1 degrees, consistent with the operator's approximately 0.05 m physical
final offset; raw RF2O translation ended about 0.18 m away.  This confirms the
independent wheel/IMU pose source is useful and should remain the baseline.

Live deskew corrected 3,353 scans with one startup scan lacking pose coverage,
zero recorder drops, and zero writer errors.  Relative to raw `/scan`, the
deskewed map reduced occupied cells from 2,013 to 1,883 and occupied components
of at most two cells from 267 to 201.  Direct return-pass overlap improved by
about 1--2 percentage points.  Karto nevertheless accepted the same 14 of 29
sequential matches in both replays, and the principal mapped structures remain.
Deskew is therefore retained as an opt-in cleanup, not promoted as the primary
map-quality solution.

An endpoint-source audit projected every deskewed return with the recorded
wheel/IMU pose and retained its angle, range, quality, route segment, and motion
state.  It found no persistent return below 0.5 m and no persistent
constant-range angular bin with at least 75 percent observation and at most
0.10 m IQR.  The estimated antenna sectors are not contaminating the map, so
an angular mask remains rejected.  Quality gating is also rejected: thresholds
from 5 through 15 provide no consistent one-cell overlap gain, and keeping only
quality 15 makes repeatability worse.

Range is the one strong attribution.  Returns beyond 4 m are only 1.76 percent
of route endpoints but create 16.1 percent of endpoint cells.  Weak-cell rate
falls from 21.5 percent without a limit to 13.0 percent at 4 m; return-pass
agreement within 0.10 m rises from 96.2 to 98.6 percent.  The long returns form
the isolated outer rays seen in the saved map, while removing them does not
erase all repeatable short-range lab geometry.  The earlier 6 m replay was too
weak a test and visually confirms that most long-range artifacts survive at
that limit.

The cutoff curve has a bounded elbow.  A 3.5 m limit retains 96.25 percent of
endpoints, 77.2 percent of endpoint cells, and has a 10.9 percent weak-cell
rate.  A 4.0 m limit retains 98.24 percent of endpoints, 83.9 percent of cells,
and has a 13.0 percent weak-cell rate.  A 3.0 m limit removes 10.8 percent of
all endpoints and is rejected before replay.  Limits above 4 m progressively
restore weak distant cells.  This authorizes exactly two immutable replays,
3.5 m and 4.0 m, against the existing deskewed baseline.  No angular, quality,
matcher, odometry, or deskew setting may change.

Accept a range candidate only if it preserves closure and matcher safety while
materially reducing occupied fragmentation, removing outer false rays, and
improving the documented 0.16 m-clearance route metric.  If neither candidate
passes, stop range tuning.  The remaining dense short-range structure is
repeatable across both passes and must be treated as real scene geometry until
a controlled empty-corridor capture proves otherwise.

## Range replay result and translation-guard diagnostic (2026-12-03)

Both authorized range replays passed with the same 3,348 deskewed scans and
zero late messages.  The 4.0 m cap reduced the saved map from 14.35 by 16.50 m
to 9.00 by 8.85 m and removed the isolated outer rays.  It preserved matcher
behavior exactly: 14 of 29 sequential matches were accepted, the final Karto
state was unchanged, and 97.5 percent of its occupied cells had a baseline
occupied cell within 0.05 m.  Its inflated route-blocked fraction was 23.62
percent versus 23.66 percent for the 12 m baseline.  It is retained as bounded
indoor-map hygiene, but it did not repair the duplicated short-range geometry.

The 3.5 m cap is rejected.  It moved the final Karto state by about 0.018 m and
0.4 degrees, reduced median trajectory clearance from 0.522 m to 0.403 m, and
increased the inflated route-blocked fraction to 27.64 percent.  Range tuning
is now stopped.

Every one of the 15 rejected sequential matches in all three maps was rejected
by the 0.05 m translation guard; no range candidate changed the accepted and
rejected sequence.  This new wheel/IMU capture has independently credible
closure, so one controlled guard diagnostic is authorized on the immutable
recording.  It holds deskew, the 4.0 m range cap, scan source, odometry, keyframe
gates, response threshold, rotation limit, and replay schedule fixed.  Compare:

- 0.05 m: existing strict 4 m baseline;
- 0.12 m: the previously qualified guarded translation limit; and
- 0.20 m: diagnostic only, never a live-deployment profile without review.

The diagnostic is not a search for the best-looking map.  Report every newly
accepted correction and reject a candidate if it admits a low-response or
large-rotation match, moves the physically supported final pose, weakens
outbound/return consistency, or worsens 0.16 m-clearance connectivity.  A
candidate may advance only if the duplicated near-route structures materially
weaken while all those gates hold.  Otherwise retain 0.05 m, conclude that
the proposed large corrections are not a safe repair, and stop matcher tuning.

## Translation-guard diagnostic result (2026-12-04)

The controlled diagnostic rejects both larger guards.  The valid 0.12 m and
0.20 m replays used the same immutable database, 3,348 deskewed scans, 4.0 m
range limit, 0.5x rate, and eight-second scheduling lead.  Both had zero late
messages.  An earlier 0.12 m attempt with a 6.189 s startup scheduling burst
is explicitly excluded.

The 0.12 m candidate accepted 17 of 29 matches instead of 14.  Its three newly
accepted decisions included corrections of 0.082 and 0.085 m with responses
of 0.491 and 0.418.  Occupied components fell from 267 to 251 and the
production inflated-route blocked fraction fell from 26.67 to 25.33 percent,
but median route clearance also fell from 0.461 to 0.453 m.  The duplicated
near-route structures remain, only 68--70 percent of occupied cells agree
within 0.05 m, and the final Karto position moved 0.144 m relative to strict.
Its final distance from the route origin increased from 0.054 to 0.105 m even
though the physical return was approximately 0.05 m.  This fails the
predeclared pose and material-improvement gates.

The 0.20 m diagnostic is decisively worse.  It accepted 28 of 29 matches,
including responses as low as 0.305 and corrections up to 0.20 m.  The final
position moved 0.766 m from strict; occupied components increased to 287;
median route clearance fell to 0.300 m; and the production blocked-route
fraction rose to 36.42 percent.  This demonstrates that the rejected large
corrections are not latent correct loop closures: admitting them rapidly
deforms the map.

Retain the 0.05 m strict translation guard and the 4.0 m indoor range cap.
Stop matcher-threshold tuning on this capture.  The remaining short-range
structure is repeatable and cannot be safely erased by allowing larger pose
corrections.  The next evidence gate is a measured, controlled corridor or
wall scene that can distinguish real nearby structure from mapper duplication;
no additional threshold sweep is authorized without that new evidence.

## Current-capture keyframe support audit (2026-12-05)

Before requiring a new route, a Karto-free audit reproduced the mapper's scan
insertion gate on the immutable wheel/IMU plus live-deskew capture at the
selected 4.0 m range.  Dense outbound and return endpoint cells agree within
one 0.05 m cell by 97.68 and 96.46 percent, but the 0.50 m / 0.50 rad gate
selects only 30 scans and its keyframe cells agree by 46.58 and 50.32 percent.
The best bounded rigid return-pass alignment raises their symmetric agreement
only to 54.05 percent.  This isolates a keyframe sampling defect after the
sensor and pose streams rather than a lack of repeatable LiDAR geometry.

Changing only heading spacing to 0.25 rad selects 45 scans but leaves keyframe
agreement at 47.35 and 49.71 percent.  Changing only distance spacing to
0.25 m also selects 45 scans and raises agreement to 82.70 and 80.26 percent;
its bounded symmetric agreement is 85.44 percent.  Changing both thresholds
selects 60 scans but is slightly worse at 76.61 and 74.30 percent.  Therefore
exactly one replay is authorized with 0.25 m distance, unchanged 0.50 rad
heading, strict 0.05 m sequential correction guard, and the retained 4.0 m
range cap.  This is evidence selection, not a sweep over saved maps.

The candidate must have zero late messages and retain all strict matcher
limits.  It advances only if the production 0.16 m-clearance blocked-route
fraction improves by at least 20 percent relative to strict (26.67 percent to
at most 21.33 percent), median trajectory clearance does not fall below the
strict 0.461 m result, occupied fragmentation does not worsen, and the final
Karto position remains within 0.10 m of the route origin.  Otherwise reject
the candidate, retain the 0.50 m gate, and require a measured controlled scene
before any further map-setting experiment.

## Keyframe-distance result and stationary-input diagnostic (2026-12-05)

The valid 0.25 m distance-gate replay rejects denser insertion as a repair for
moving scans.  It published the same 3,348 deskewed scans with zero late
messages and created 45 Karto states instead of 30.  Occupied fragmentation
improved from 267 to 242 components, but occupied cells rose from 1,854 to
2,214, clearance components rose from 34 to 44, and the largest
clearance-connected area fell from 3.10 to 2.965 square metres.  Its final
position was 0.098 m from the origin and moved 0.123 m from the strict result.

The original live-trajectory overlay appeared to lower blocked-route fraction
from 26.67 to 22.52 percent, only a 15.56 percent relative improvement and
short of the predeclared 20 percent gate.  That overlay is also not fully
frame-correct for the candidate because its final map-frame pose moved by
0.123 m.  A new replay-specific audit therefore reads each map's own
`KARTO_SCAN_FINAL` states.  At 0.16 m required center clearance, strict has
four of 18 consecutive path cells blocked while the 0.25 m candidate has
seven of 29 blocked.  Every one is blocked by inflated occupied cells, not
unknown space.  The denser gate is reinforcing near-path occupied geometry,
not merely filling missing free space.  Reject it for moving scans and retain
the 0.50 m gate.

The blocked segments are spatially repeatable.  On the strict live trajectory
they occur on both straight legs once outbound and once on return: near
`x=0.19--0.54 m, y=0`, near `x=1.79 m, y=1.16--1.57 m`, and the same regions
in reverse.  Removing the additional 0.05 m safety margin still leaves 29 of
150 strict cells and 23 of 151 candidate-overlay cells blocked.  This is not
a random turn-only or loop-closure artifact.  Robot-fixed angular returns are
not revived as an explanation: the earlier audit found no persistent return
below 0.5 m and no constant-range contaminated antenna sector.

One same-database stationary-median replay provides the first material positive
lead.  It combined 2,216 stationary revolutions into 20 temporal-median scans,
had zero late messages and no pose-coverage failures, and created 11 Karto
states.  The map is visibly more rectilinear; occupied components fall from
267 to 140, isolated occupied cells from 157 to 75, and replay-specific path
blockage from 22.22 to 11.11 percent.  Its final position is 0.037 m from the
origin.  This supports the hypothesis that moving-input integration creates
much of the duplicated near-path structure.

Do not promote this sparse map.  Its largest clearance-connected area falls
from 3.10 to 2.035 square metres because the original route stopped roughly
0.75--1 m apart.  Replaying the same 20 medians with a 0.25 m insertion gate
produced the identical map, 11 states, and matcher decisions; a gate cannot
synthesize stationary viewpoints absent from the capture.

The next lab gate is therefore a measured stop-and-scan translation test, not
another parameter sweep.  Place the LiDAR parallel to a long flat wall at a
measured offset, mark the LiDAR-center path every 0.25 m for at least 1.5 m,
drive forward and backward without turning, and remain fully stopped for at
least three seconds at every mark in both directions.  Keep people and movable
objects out of the scene and record any lateral drift without steering unless
safety requires it.  Capture raw LiDAR boundaries, wheel translation, Phidget
yaw, and replay data.  Do not run the optional raw RF2O comparator in this
protocol: wheel/IMU is the independent pose source, and an RF2O reference
expiry during LiDAR recovery would otherwise discard valid evidence.  Replay
only stationary medians at
the 0.25 m gate with the 4.0 m range cap and strict 0.05 m correction guard.

Advance stop-and-scan only if every planned stop yields a valid median, the
measured wall offset and outbound/return wall fits agree within 0.05 m, the
map retains at least 0.16 m center clearance along the measured path, and the
clearance-connected area covers the full route.  If stationary medians fail
that measured wall, stop this branch and inspect pose/extrinsic calibration;
if they pass, run one controlled L route with the same 0.25 m stops before any
held-out hallway or navigation test.

## Measured-wall capture preparation (2026-12-05)

The lab capture is now packaged as a pinned runner rather than an informal
teleoperation instruction.  `run_stop_scan_wall_trial.sh` fixes wheel/IMU
odometry, boundary-end LiDAR timestamps, live deskew, the guarded-strict
mapper, a 0.15 drive command, replay recording and the known laser transform.
It refuses conflicting processes, stale tracked source changes, insufficient
RAM/disk and reused output names.  Python bytecode changes are ignored by the
source-cleanliness check because this repository still tracks legacy Python
3.6 bytecode; all source changes remain fatal.

The runner's `wall_stop_scan` protocol performs an independent post-run gate
over `results.json` and `trajectory.csv`.  It verifies 13 planned poses,
0.25 m spacing with bounded tolerance, three-second stationary dwells,
straightness, heading consistency, 1.5 m reach and return closure.  A protocol
failure returns 10 but deliberately preserves both evidence archives.  A
cold-boot preparation script runs the relevant Python 3.6 tests without
rewriting bytecode, builds or verifies the strict RAM overlay, verifies all
three USB devices and prints the sole authorized run command.  The physical
layout, operator sequence, stop rules and evidence notes are fixed in
`STOP_SCAN_WALL_LAB_RUNBOOK.md`.

The wrapper also requires the operator to enter the wall side and measured
wall-to-LiDAR-center offsets at both ends before sensors start.  It rejects a
course whose offsets differ by more than 0.05 m and records accepted values in
the immutable trial manifest, eliminating a separate transcription step for
the later wall-fit gate.

The post-capture replay pair is also frozen before data collection.  One dense
deskewed baseline uses the strict 4.0 m profile; one candidate applies
stationary temporal medians and the 0.25 m insertion distance.  Both consume
the same recorded `/scan_slam`, odometry and TF streams at 0.5x with an
eight-second scheduling lead.  The wrapper refuses reused output names and
conflicting replay processes and requires both replay timing gates to pass.

The first lab attempt reached every preflight gate but ended immediately after
motion because the optional RF2O comparator expired its scan reference during
a 1.50 s LiDAR recovery gap.  Wheel odometry, Phidget yaw, fused odometry,
deskew, SLAM and replay recording were independently healthy.  The follow-up
candidate therefore disables RF2O only for `wall_stop_scan` with
`wheel_imu_yaw`, removes its topic from that protocol's recorder and timing
requirements, and retains the previous behavior everywhere else.  Focused
runner, session, recorder, replay and protocol regressions pass, including a
timing report with no RF2O comparator samples.

The second attempt confirmed the remaining failure was localized to the LiDAR
transport.  One serial pause created a 3,257-byte backlog and a 1.32 s scan
delivery gap; the bounded reader detected the overflow, discarded one partial
scan and recovered successfully.  At the same time, wheel telemetry remained
near 50 Hz with a 0.041 s maximum gap, fused odometry remained qualified and
the recorder reported zero drops.  The 0.35 s motion freshness limit remains
unchanged.  For this measured-wall protocol only, a stale scan now commands an
immediate motor stop and rejects motion without terminating the capture; the
operator must explicitly retry after fresh scans return, so motion is never
resumed automatically.

## Corrected-yaw L-route raw/deskew decision (2026-12-09)

The zero-radian LiDAR extrinsic was validated physically and then used for one
new L-route capture with wheel translation and Phidget yaw. Physical return was
about 0.102 m left of the start; wheel/IMU reported 0.112 m and SLAM reported
0.116 m, independently supporting the motion estimate. A controlled 0.5x
same-database replay compared raw and deskewed `/scan_slam` with zero late
messages. Deskew corrected 2,681 of 2,686 scans and improved the bounded
one-cell keyframe pass-overlap minimum from 91.07 to 92.81 percent. Occupied
cells fell from 723 to 641, but the principal diagonal and triangular false
structures remained. The recorded route is unblocked at 0.16 m centre
clearance in both maps. Deskew is therefore physically functional and useful
as a modest cleanup, but it is not the dominant map-quality repair.

Attribution explains why more turn keyframes are not the next experiment. In
the deskewed map, turning keyframes are the dominant support for 290 occupied
cells versus 175 for translating keyframes, even though the gate accepted only
15 turning and 13 translating scans. The prior 0.25-radian heading candidate
already added inconsistent turn evidence, while the prior 0.25 m distance
replay worsened replay-specific path blockage. Do not repeat either gate sweep.

The remaining controlled transfer test applies the already-qualified 4.0 m
indoor cap to this corrected-yaw, deskewed capture. It changes only maximum
range from the existing 12 m deskew baseline and generates endpoint attribution
plus a recorded-trajectory navigation report. Accept it only with clean timing,
materially reduced outer geometry, no pass-overlap regression, and no blocked
recorded-route cells at the 0.16 m centre-clearance requirement. If it only
crops the map without improving the short-range duplicated geometry, retain it
as bounded indoor hygiene and move to the measured stop-and-scan evidence
rather than further matcher or gate tuning.

A direct read-only audit of all 787,813 valid `/scan_slam` points independently
supports that test. The 4.0 m cap retains 98.42 percent overall, 98.31 percent
outbound and 98.25 percent on return while removing 12,422 long points. This
closely reproduces the earlier capture's 98.24 percent retention. In contrast,
3.5 m retains only 96.25 percent and was already rejected on navigation
evidence. Run only the 4.0 m transfer candidate.

## Corrected-yaw range-4 transfer result (2026-12-09)

The controlled transfer replay passes and qualifies the 4.0 m cap for indoor
mapping. It published all 2,686 deskewed scans at 0.5x with zero late messages.
All 28 sequential scan matches were accepted in both the 12 m and 4 m maps.
The final 4 m Karto pose differs from the 12 m result by only 9.6 mm and 0.4
degrees, so the range cap did not obtain a cleaner map by deforming the route.

The saved map contracts from 8.65 by 12.95 m to 7.05 by 7.15 m. Occupied cells
fall from 641 to 622, occupied components from 46 to 36, isolated occupied
cells from 23 to 19, and clearance components from six to three. The largest
clearance-connected area rises from 9.07 to 9.215 square metres. Mapper-relevant
one-cell keyframe overlap improves from 92.21/94.76 percent outbound/return to
92.86/95.81 percent. Dense symmetric overlap changes only from 71.40 to 71.17
percent while return agreement improves, a negligible trade for removing the
unsupported outer extent.

The recorded route remains completely unblocked at the existing 0.16 m centre
clearance. A conservative circular check using the square chassis's 0.2056 m
circumscribed radius plus margin, rounded outward to five 0.05 m cells, blocks
one trajectory cell in the 12 m map and none in the 4 m map. This is supportive
but does not replace orientation-aware polygon collision checking in Nav2.

Visual review confirms the decision boundary. The cap removes distant outer
rays and preserves the same local L-shaped wall geometry. It does not remove
the short-range free-space fans and diagonal fragments near the corner. Dense
pass attribution shows that several fragments are single-pass observations,
consistent with occlusion or the recorded pedestrian crossings, while the
main walls agree across passes. Stop range, deskew, and keyframe tuning here.
Promote the range-4 guarded-strict configuration as a named, auditable indoor
profile; retain the 12 m profile as the immutable baseline. The next evidence
gate is held-out localization and Nav2 planning with the configured square
footprint, followed only then by supervised low-speed execution.

The frozen configuration, lab priorities, winter work, and advancement gates
are maintained in `INDOOR_NAVIGATION_HANDOFF.md`.
