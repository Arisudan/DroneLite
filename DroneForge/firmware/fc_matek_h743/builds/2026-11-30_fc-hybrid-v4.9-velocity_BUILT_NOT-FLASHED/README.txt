v4.9-velocity = v4.8.4 (full) + the FC VELOCITY MODE for EXPLORE. BUILT 2026-11-30, NOT FLASHED, NOT FLOWN. 0 warnings in the changed files.
Flash only with the owner's go-ahead (FC on USB, battery off, disarmed):
   cd <DroneForge> && python3 tools_scripts/df.py flash firmware/fc_matek_h743/builds/2026-11-30_fc-hybrid-v4.9-velocity_BUILT_NOT-FLASHED/fc-hybrid-v4.9-velocity_matek-h743_betaflight-4.5.4.bin --debug-hold
Back: the same command with builds/2026-11-27_fc-hybrid-v4.8.4_BUILT_NOT-FLASHED/*.bin.
WHY: EXPLORE used to switch the FC to ALT HOLD (sideways loop OFF) and send raw tilt sticks (up to 10.9 deg): no speed control at all. Now the PC commands a SPEED and the FC tracks it with the optical-flow speed it already has.
PROTOCOL (nothing changes unless the PC uses it):
   MODE channel CH11 = 1600..1800 us  ->  POS HOLD + velocity commands.  (1100-1400 = ALT HOLD, as before; the GCS sends 1900 / 1200 for POS / ALT.)
   CH12 = forward speed, CH16 = right speed: 1500 us = 0, 1 us = 1 mm/s (1000..2000 valid; anything else = no command). Clamped to +-0.30 m/s in the FC (vel_max).
   |command| < 0.02 m/s on both axes = no command: the normal position hold runs. A command ending = brake first (speed < 0.15 m/s for 0.2 s), then hold where it stopped (xyBrakeThenHold).
   Only in the HOLD phase (never during take-off / landing). Tilt limit unchanged (max_deg 4 deg), runaway guard unchanged. FAILSAFE / no signal = no command.
   debug[2], debug[3] (--debug-hold) = the commanded forward / right speed in mm/s while the velocity mode runs (instead of the VO aid, which is not sent in EXPLORE).
LAW (xyUpdateVel): tilt = -(kv*(speed - command) + ki*integral), kv 5.0 deg/(m/s), + vel_ki 1.0 deg per metre of integrated speed error (gated < 0.20 m/s: learns the level trim in this mode), no position term (the end point is the new hold point).
TESTS (tools_scripts/fc_hold_sim/xy_vel_bench.py + test_v49.py, 4 pass; noisy flow 25 Hz 0.081 m/s, 50 ms delay, tilt lag 0.08 s, drag, +-3 % scale):
   command 0.20 m/s in 4 directions (no level error): speed 0.18-0.19 reached (within 0.03), peak <= 0.22-0.24, 90 % in 2.6-3.4 s, standing still afterwards (0.016 m/s), 0.12-0.15 m travelled past the end point while braking.
   a 0.50 command is clamped (peak 0.31). With a 1 deg level error and 30 s of hold before the command: forward 0.202, uncommanded right 0.026 m/s.
NOT VERIFIED: never flown. The PC side is a separate step (GCS mapping to CH11/CH12/CH16, the explorer, the simulator model). The flow speed estimate has an unexplained scale (the 11-26 bench measured 0.5-1.0 of the true distance): speeds may be off by that factor until checked.
FIRST FLIGHT (when the PC side exists): POS HOLD at 0.5 m, a 0.15 m/s forward command for 3 s, then stop; compare the logged speed (debug[0..3]) with the command; then right, back, left; SAFE (Esc) within reach.

ADDED 2026-11-30 14:50 (rebuilt, stamp Nov 30 2026 14:50): TELEMETRY FLOW IN THE DRONE'S AXES (telemetry/crsf.c, macro NIMBUS_TELEM_FLOW_DRONE_AXES = 1).
   Bench 2026-11-30: the MTF flow axes are swapped against the drone (slide forward -> sensor Y, slide right -> sensor X, both +; corr +0.68 / +0.71 in docs/flights/2026-11-30_144121_real-fc.csv).
   v4.8.x sent them as they come, the PC read flow_x as forward -> the real-drone mapper's Kalman (o4_map_node) and the PC hover flow filter had forward/right exchanged.
   v4.9 sends flow_x = forward (sensor Y), flow_y = right (sensor X) in BOTH telemetry frames (0xD3 and 0xD6). Only the telemetry changed: the EKF, the hold, the VO aid and the velocity mode use opticalflow.velX/velY exactly as before.
   PC: nothing to change for v4.9. With v4.8.x flashed the raw flow on the PC stays swapped. `ekf_bench_live.py --guided --flow-drone-axes` pairs the raw flow correctly for v4.9.
   Check after flashing: guided bench with --flow-drone-axes: raw flow alone should give scale ~1 on the SAME axis as the EKF (forward move -> raw forward +), and the map should follow a straight forward move.
