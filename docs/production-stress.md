# Integrated PCB production stress test

This is a supervised engineering proof of concept, separate from Camera Preview
and FR3 Studio. It provides a live camera view, production profile selector,
Initialize, Full cycle, empty-nozzle acknowledgment, End → Manual, STOP, counters
and a compact diagnostic log. Launching it **authorizes startup motion**; it does
not start a pickup cycle until Full cycle is pressed. Default profile: **H89A**.

Close Camera Preview and FR3 Studio normally, clear the cell and launch:

```bash
/home/hotcat/Downloads/fr3robot/PickAndPlaceTilted/production-stress.sh
```

Or select **PCB Production Stress Test / PCB 连续循环测试** in the launcher after
restarting it. The new entry is added to existing launcher configurations while
preserving their values and custom tools. `--profile NAME` selects another saved
production profile. `--smoke-test` creates the UI without opening any camera,
connecting to the controller, moving the robot, or writing outputs.

## Shared configuration and startup

No calibration is copied into a new app-specific recipe. The app reads:

- Robot IP, SDK path and calibration-session path from the existing launcher’s
  FR3 Studio settings, using its defaults when no launcher config exists.
- The exact saved Studio TCP, tool slot, calibrated planes, Cartesian speed and
  travel bounds. The profile’s plane/TCP signatures must match before connecting.
- Camera identity, resolution, exposure, gain, gamma, contrast, mirrors, CAD,
  intrinsics, first-stage OCR, secondary SIFT/anchor recipe, shared planar mapping,
  nozzle offset, fixture heights, checkpoint, route and Lua I/O settings from the
  existing production profile and shared planar selection.

It selects the exact camera serial, applies the profile and checks SDK readback.
It validates the vision assets before opening the robot. It then connects using
Studio’s existing isolated SDK owner, verifies/applies the saved TCP, selects
base workpiece 0, and aligns TCP +Z to the calibrated plane. Existing controller
enable/fault/Manual checks must pass; the app does not clear faults, enable a
disabled robot or replace an unrelated running program.

An empty Lua compatibility preload runs once, followed by BEGIN and a move to
the first planar XY capture pose (the initial vision/yaw-pivot pose). Startup’s
direct return obeys the profile’s vision-return distance limit and Studio’s
geometry/IK checks. If the robot is too far away or cannot align from its current
attitude, reposition it with Studio before launching the stress app.

## Repeated cycle

Full cycle runs the existing production sequence: primary silkscreen vision → combined
3+5 correction → relative pickup descent → configured vacuum ON/confirmation →
ascent → carrying route → secondary vision/correction → seated fixture Z →
vacuum OFF → lifted checkpoint Z. It then rejoins the nominal checkpoint,
follows the taught carrying points **in reverse**, returns to the actual pickup
approach from this cycle, and returns to the initial vision pose.

Return waypoints use exact stops. This makes the return path inspectable and
does not change forward-route blending or the J6 orientation-blend guard. The
reverse route must be physically clear in this cell; waypoint/IK validation is
not obstacle detection. Return segments retain their profile travel caps, and
the final home endpoint must meet 0.10 mm / 0.15° before Run is enabled again.

The existing generated resident Lua receiver is reused, including its cached
carrying route, single-use phase IDs, exact-stop I/O actions and watchdogs. It
stays in Auto across cycle phases, home returns and idle button waits. There is
no per-cycle upload, ProgramRun or Manual transition. CPU vision and guarded
IK/preflight still run on the PC and send complete motion batches; this is not
a port of OpenCV/OCR into controller Lua. The standalone calibration/debug tools
retain their existing behavior.

## Recovery and stopping

Primary vision failure at a verified idle boundary returns to home and permits
another attempt. Secondary vision keeps the existing one-fresh-image retry for
an explicit unsent stale plan. If vision still fails, the robot returns via the
reverse route with **vacuum unchanged** and Lua still running. Because a PCB may
be held, another pickup remains disabled until the operator has cleared it and
pressed **PCB removed / nozzle empty**. This button is an acknowledgment only;
it does not release vacuum. Inspect/unload the part using the cell’s established
procedure. The test app never guesses that a failed detection means no PCB.

Any controller fault, unknown command acceptance, unsafe/stale feedback, changed
session/calibration or failed return verification keeps Run disabled and uses
the existing stop/recovery policy. STOP/Esc cancels immediately and **does not
command home**. End → Manual exits a verified idle program for manual handling;
it leaves vacuum unchanged. Close stops the owned program and cleans up the
camera and SDK workers. Physical stop remains independent of this software.

Camera Preview and standalone Studio entry points reject launch while this app
owns its lock. The app refuses startup while those tools or another Studio bridge
are active. Profile changes are disabled during Auto ownership; use End → Manual,
then select a new profile to initialize it. Settings changes in the calibration
tools require closing/reinitializing the stress app; a running recipe is frozen.

Logs include each vision center/yaw error, timing, planning drift, controller
diagnostics, failure and home verification. They appear in the launcher and in
`~/.local/state/pickplace-workbench/production-stress/` (or `$XDG_STATE_HOME`).
Secondary vision continues to use the fine SIFT/probe-pad detector used to teach
its fixture baseline; the coarse primary OCR recipe is not substituted. Weak
SIFT consensus logs now report the inlier count/total and the unchanged acceptance
requirements (at least 10 inliers and 40%). Rejected vision exposures are saved
under `production-stress/vision-failures/` as native PNG plus JSON with the error,
profile fingerprint and camera readback. These are the failed capture pixels,
not the live view after returning home. Inspect these local artifacts to diagnose
glare, occlusion or reference mismatch; the earlier logs alone cannot distinguish
those causes. Artifact write failures do not alter the robot recovery policy.
Offline tests cover two cycles under one Lua owner, both vision failure stages,
held-PCB rearming, uncertain GO, cancellation, exact camera selection, native
capture, saved-TCP startup and exclusive application ownership. No robot motion
or vacuum output was issued during development verification.
