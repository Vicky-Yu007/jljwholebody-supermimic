> 本文为 20000 步历史记录。22000 步请前往[手柄部署首页](../../../../README.md)和[闭环复测](../../../../offline/stick22000_fixed/README.md)。

# SuperMimic stick_v1

Simulation candidate for the 20000-step forward/stop policy. No hardware qualification.
The ROS node selects this controller only for a schema 2 bundle with controller stick_v1.
Schema 1 keeps the sequential danc path. Do not load concatenated goals as a trajectory.
Leave the original deployment YAML unchanged during validation.

The danc entry sequence and fault handling remain in the node. The joystick input is
the signed and scaled loco forward command. Verify polarity with shadow mode.
Return to neutral for 25 consecutive policy samples, wait at least 250 ticks from
entry and ensure the IMU gate is satisfied before pushing. Push at 0.35 and
release below 0.15. There is no steering, reverse or continuous speed control.
Release schedules a phase-matched stop, not an emergency stop. During braking
a held forward input cannot trigger a restart. Return to neutral and wait for
ready_stopped, then push again. Initial blending requires a 1 s takeover.

## Offline workflow

Use bash launch.sh audit, results, or viewer fixed (also pitch-4, pitch+4, roll-4,
combined-2/+2). Set A00_HOST, A00_JOB (absolute remote training run), A00_OUTPUTS
(local experiment tools and a00_joystick_fast_refs) and ONNXRUNTIME_ROOT (Linux x64).
The private experiment workspace supplies a00_joystick_robust.py,
a00_takeover_pitch_audit.py, export_jlj_walk_14000.py and check_jlj_walk_18000.cpp.
Weights, training data and machine addresses are excluded from this repo.
The launcher copies matching yaml-cpp and ORT libraries and compiles on the GPU host.
MuJoCo Warp uses physical GPU 2. C++ ONNX Runtime uses CPU as on the target.
A verified backup precedes export. The generated export/bundle includes the external
ONNX data, 680-wide goal windows and controller profile.

The test runs 17 trials for 37 simulated seconds. Hold 5 s, push 12 s,
release 6 s, push 8 s, release 6 s. Each run uses the same C++ selector and
SuperMimicPolicy as danc, with simulated joint and IMU feedback. Python emulates
the 1 s target blend. This omits ROS timing, physical joystick, motor transport,
parallel linkage and calibration. A pass checks progress, final steady intervals
and no early termination. Review peak tilt, drift and torque saturation separately.
Axis samples count each ankle axis at each physics substep. Viser buttons emulate
the normalized forward input. No CAN device is opened by these tools.
