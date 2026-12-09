# Navigation prototype timeline and winter decision

**Planning date:** December 9, 2026

**Last final:** December 10, 2026

**Travel home:** December 11, 2026

## Recommendation

A credible JetBot map-localization-planning prototype, followed by a bounded
wheelchair prototype, is realistic during the spring semester without requiring
winter-break hardware work. Mapping has been the longest uncertainty, and that
layer now has a qualified candidate. The remaining work is substantial but more
conventional: localization launch/configuration, planner integration, a safe
velocity interface, supervised JetBot execution, and wheelchair adaptation.

Do not transport the JetBot home solely because the schedule feels uncertain.
Most high-value winter preparation can be completed from the repository and
saved artifacts without the robot. Taking it home is reasonable only if it can
be transported in a rigid padded container, the owner/instructor permits it,
and there is a specific hardware task that cannot wait until January.

## What “prototype by the end of spring” should mean

Minimum defensible prototype:

1. Load a frozen indoor map after restart.
2. Localize the JetBot at measured positions with recorded error.
3. Generate footprint-clear plans through a straight and one-corner route.
4. Convert bounded `/cmd_vel` commands into safe JetBot motor commands with a
   watchdog and stop conditions.
5. Execute one supervised route on the JetBot.
6. Demonstrate the same architecture on the powered wheelchair at low speed in
   a controlled space, or clearly isolate the remaining platform-interface gap.

Full-building autonomy, production-grade dynamic obstacle avoidance, automatic
global relocalization, and unsupervised wheelchair operation are not required
to call the semester prototype successful.

## December 9-11: close the semester cleanly

- Freeze and push source/documentation commits.
- Preserve the selected map, bundle, replay database, navigation audit, hashes,
  and presentation images on at least two storage locations.
- Do not collect a new map merely because the JetBot is still in the lab.
- If time permits, run only a read-only ROS package/executable inventory. Do not
  start a new integration immediately before travel.
- Decide whether the JetBot remains in the lab based on storage security and
  access, not guilt about optional break work.

## Optional winter work without the JetBot

This is the recommended break scope because it has no transport risk:

The ordered implementation roadmap, evidence gates, and optional final lab
capture are defined in `BREAK_OFFLINE_TESTING_PLAN.md`. Use that document for
execution; the list below is the schedule-level summary.

1. Create a repeatable package and TF inventory/preflight.
2. Prepare one AMCL path and one SLAM Toolbox localization fallback, then select
   based on actual Eloquent availability.
3. Build map-server/localization launch files with motors disabled.
4. Configure the 0.22 m square footprint, unknown-space policy, and 0.05 m
   clearance in planner/costmap files.
5. Add offline tests that load the selected PGM/YAML and reject blocked goals.
6. Implement the `/cmd_vel` bridge core as hardware-independent logic with
   unit tests for scaling, saturation, timeout, and unconditional stop.
7. Prepare one scripted lab procedure and one results form for the three-pose
   localization gate.

Even a few focused days on items 1-4 would materially reduce January setup
time. None of this requires taking the robot home.

## Optional winter work with the JetBot

Only after safe transport and only if desired:

- verify cold-boot package inventory and launch startup;
- run stationary saved-map/map-server checks;
- bench-test the motor bridge with wheels off the floor;
- calibrate very low straight and angular commands in a clear controlled area;
- test watchdog stopping without autonomous goals.

Do not attempt unsupervised navigation, tight home corridors, stairs/landings,
or powered-wheelchair integration over break. The home environment is useful
for software smoke tests, not final safety qualification.

## Spring semester schedule

### Weeks 1-2: saved-map localization

- Inventory packages and choose AMCL or SLAM Toolbox localization.
- Load the frozen map after a clean restart.
- Test at three marked poses and two headings at one pose.
- Record error, convergence time, covariance, and failures.
- Exit gate: <=0.10 m position error, <=5 degrees heading error, fresh TF, and
  no false convergence in the agreed test set.

### Weeks 3-4: plan-only navigation

- Bring up the real Nav2 planner with motors disabled.
- Validate the physical square footprint and clearance.
- Test straight, corner, blocked, unknown-space, and invalid-goal cases.
- Exit gate: repeatable paths remain in known free space and pass
  orientation-aware footprint checks.

### Weeks 5-6: safe JetBot velocity interface

- Implement `/cmd_vel` to motor commands.
- Calibrate low-speed linear and angular response.
- Test saturation, timeout, emergency stop, stale odometry, stale scan, and lost
  localization behavior.
- Exit gate: every injected fault stops commands predictably.

### Weeks 7-8: supervised JetBot navigation

- Execute one straight goal, then obstacle stop, then one corner.
- Repeat after restart and from a second initial pose.
- Preserve logs, map, planner path, localization error, and video.

### Weeks 9-12: wheelchair integration

- Replace only the platform motor interface while preserving map, localization,
  planner, and safety contracts.
- Re-measure the wheelchair footprint, stopping distance, sensor transform, and
  accessible clearances.
- Begin in an open controlled area at the lowest useful speed.
- Demonstrate a bounded route or record the exact remaining interface blocker.

### Remaining weeks: repeatability and presentation

- Repeat successful tests; do not introduce a new SLAM architecture.
- Add recovery tests and improve documentation/video.
- Reserve schedule buffer for Jetson storage, ROS Eloquent compatibility,
  wheelchair electrical integration, and room access.

## Decision rule for bringing the JetBot home

Bring it only if all are true:

- permission and responsibility for off-campus transport are clear;
- a rigid padded transport method is available;
- there is secure, dry, ESD-conscious storage at home;
- a written winter task requires the hardware; and
- losing or damaging the unit would not jeopardize the team.

Otherwise leave it securely in the lab and do the offline winter tasks. The
project does not currently need another physical mapping run, so the expected
technical value of transporting it is lower than it was earlier in the
semester.

## Schedule risk assessment

The spring goal is realistic if localization is addressed immediately and the
team does not return to open-ended map tuning. The largest risks are old ROS
package availability, absence of a safe velocity interface, Jetson storage and
runtime reliability, and the difference between JetBot and wheelchair motor
control. Winter software preparation reduces these risks; winter hardware work
is optional.
