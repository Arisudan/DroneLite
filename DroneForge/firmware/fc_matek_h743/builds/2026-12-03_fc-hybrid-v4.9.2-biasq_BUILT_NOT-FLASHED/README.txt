v4.9.2-biasq = v4.9.1 (flow rotated into the EKF frame) + PROCESS NOISE ON THE X AND Y ACCEL-BIAS STATES. BUILT 2026-12-03, NOT FLASHED, NOT FLOWN.
WHY: replay of the real EKF code (tools_scripts/ekf_host_sim/replay_real.py, replay_qb.py; report docs/status_logs/ekf_replay_report.md) on the 2026-12-03 hover (LOG00003_053000_2.BFL + hold CSV 20261203_130128):
the FC's EKF read about 0 m/s while the raw flow showed a drift of about -0.04 / -0.03 m/s (back / left). With the real IMU the replay reads only 40% of the flow; synthetic IMU tracks it fully.
Cause found: the accel-bias process noise in Q_fun (ekf/kinematic.c entries 77, 88, 99) is exactly 0 (filter->Q is dead code in this build), so the filter cannot follow a slowly changing accel/attitude residual.
CHANGE (src/kinematic.c, patch v4.9.1_to_v4.9.2.patch, 2 lines): out[77] = out[88] = 3e-4F*dt  ((m/s^2)^2/s). out[99] (Z bias, height hold) stays 0.
Replay at 3e-4: 94-98% of the flow on both axes with the real IMU; synthetic: stationary reads 0.000, true 0.04 and 0.15 m/s track within 1%, a 0.5 s 1 m/s^2 pulse peaks lower than now.
NOT tested: real flight, real flow dropouts, real fast accelerations. The FC read only 7% of the flow in flight against 40% in the zero-noise replay, so the real gain may be smaller.
Build: PATH=~/droneforge/toolchain_x86/gcc-arm-none-eabi-10.3-2021.10/bin:$PATH BETAFLIGHT_CONFIG=~/droneforge/bf_fork_src/config_repo/config make -j8 CONFIG=MATEKH743 hex  (in ~/droneforge/bf_v473R/repo)
FLASH only with the owner's go-ahead (FC on USB, battery off, disarmed, GCS closed):
   cd ~/Music/DroneForge && python3 tools_scripts/df.py flash firmware/fc_matek_h743/builds/2026-12-03_fc-hybrid-v4.9.2-biasq_BUILT_NOT-FLASHED/fc-hybrid-v4.9.2-biasq_matek-h743_betaflight-4.5.4.bin --debug-hold
ROLLBACK (what is on the FC now): the same command with builds/2026-12-02_fc-hybrid-v4.9.1-flowframe_BUILT_NOT-FLASHED/*.bin
