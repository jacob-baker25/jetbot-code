# Wheel-odometry independent validation

> **Status (2026-12-09): completed qualified evidence.** The validated scale is
> now used by the promoted wheel/IMU stack.

This is the decision gate between raw encoder calibration and implementation
of wheel-translation plus Phidget-yaw odometry.  Do not refit the scale on this
run.  The fixed calibration from `wheel_translation_92b538c_01` is:

```text
-0.007621337662870547 meters per (velocity tick * second)
```

## Physical course

Use a hard, level floor and one straight centerline.  Mark perpendicular lines
at 0 ft, 2 ft, and 5 ft.  Always judge a stop using the center of the LiDAR and
drive axle, not the front of the chassis.  Begin centered at 0 ft and aligned
with the line.  Clear the entire lane and keep the scene stationary.

The path is `0--2--5--2--0 ft`.  Drive forward to 5 ft and backward to zero
without turning.  Set drive command 0.15 by pressing `P` twice before moving.
Do not use `A` or `D`.  At 2 ft outbound, 5 ft, and 2 ft return: press Space,
wait at least five seconds, and press `L` exactly once.  At the final 0 ft:
press Space, wait at least five seconds, and press `Q` without pressing `L`.
The result must contain exactly five checkpoints including automatic start and
final checkpoints.  Record any slip, caster event, contact, correction, or
measurable lateral offset; safety takes precedence over completing a run.

## Capture requirements

Use the existing two-terminal workflow.  Start the receive-only Waveshare
capture before launching the mapping session, wait for
`WAVESHARE_ENCODER_CAPTURE_READY`, and stop it with one Ctrl+C only after the
mapping bundle has been saved.  Preserve all three artifacts:

- normal trial bundle on eMMC;
- replay archive in `/dev/shm`;
- encoder capture archive in `/dev/shm`.

Do not send the Waveshare parameter, PID, or velocity protocol messages and do
not enable its frozen accumulated-pose fields.

## Fixed-scale analysis

Analyze the five checkpoints with:

```bash
python3 ros2_slam/analysis/analyze_wheel_velocity.py \
  RESULTS_JSON \
  ENCODER_FRAMES_JSONL \
  --summary ENCODER_SUMMARY_JSON \
  --expected-positions '0,0.6096,1.524,0.6096,0' \
  --velocity-scale=-0.007621337662870547 \
  --distance-error-per-meter 0.05 \
  --maximum-closure 0.05 \
  --maximum-wheel-disagreement 0.05 \
  --minimum-rate 45 \
  --maximum-gap 0.10 \
  --output WHEEL_VALIDATION_JSON
```

This must run in `validation` mode.  A valid pass requires:

- zero parser/decode errors;
- at least 45 Hz decoded rate;
- no receipt gap above 0.10 seconds;
- no nonzero checkpoint error above 0.05 m per measured meter;
- final closure no greater than 0.05 m;
- left/right integrated disagreement no greater than 0.05 m;
- no intervention that invalidates the taped ground truth.

Do not change the scale or thresholds after seeing the result.  A pass
authorizes the wheel-translation/Phidget-yaw ROS 2 candidate and a pose-only
endpoint-attribution test before mapping.  A failure returns to measurement
and semantics diagnosis; it does not authorize another matcher or map sweep.
