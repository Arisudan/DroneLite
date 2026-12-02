v4.9.1-flowframe = v4.9 (velocity mode, telemetry flow in the drone's axes) + the optical flow ROTATED INTO THE EKF'S BODY FRAME. BUILT 2026-12-02, NOT FLASHED, NOT FLOWN.
WHY: Betaflight's body frame (imu.c; board test 2026-12-02: nose down -> accel x negative, right side down -> accel y positive) is x = FORWARD, y = LEFT, z = up. The MTF flow sensor gives X = RIGHT, Y = FORWARD
and was fed unrotated into the filter (flow model h_4 = body x, body y): 90 deg rotated against the IMU prediction. Bench at 0.5 m: EKF damped to 0.17-0.27 x the raw flow and invented sideways speed
(forward move -> right -0.39 m). Harness with the real ekf/kinematic.c (tools_scripts/ekf_host_sim/sim_frames.py): today F +0.68 / R -0.13 for a 0.5 m forward slide; rotated: F +0.45 / R -0.02.
CHANGE (src/kinematic_estimator.c, patch v4.9_to_v4.9.1.patch, 6 lines): flow (forward, left) = (sensor Y, -sensor X) before the gate and the update; kinematicEstimatorGetBodyVelocity: forward = px, right = -py.
Nothing else changed (EKF output frame for the PC / telemetry is still forward, right). The speed loop and position hold were tuned against the old damped speed: expect different dynamics, fly gently.
FLASH only with the owner's go-ahead (FC on USB, battery off, disarmed):
   cd ~/Music/DroneForge && python3 tools_scripts/df.py flash firmware/fc_matek_h743/builds/2026-12-02_fc-hybrid-v4.9.1-flowframe_BUILT_NOT-FLASHED/fc-hybrid-v4.9.1-flowframe_matek-h743_betaflight-4.5.4.bin --debug-hold
ROLLBACK: the same command with builds/2026-11-30_fc-hybrid-v4.9-velocity_BUILT_NOT-FLASHED/*.bin (v4.9 as flown).
AFTER FLASHING (before any flight): disarmed guided bench at ~0.5 m: python3 tools_scripts/ekf_bench_live.py --guided --flow-drone-axes -> expect EKF scale ~1 and small cross terms; then 30 s hover; then a 0.5 m MOVE with tape.
