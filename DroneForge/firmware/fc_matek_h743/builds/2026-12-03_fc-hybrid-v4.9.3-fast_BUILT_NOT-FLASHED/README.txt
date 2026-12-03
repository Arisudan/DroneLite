v4.9.3-fast = v4.9.2 (flow in the EKF frame + accel-bias process noise) + a FASTER VELOCITY MODE. BUILT 2026-12-03, NOT FLASHED, NOT FLOWN.
WHY: the MOVE legs at 0.10-0.25 m/s felt slow ("not like an FPV / Nimbus drone"). The firmware capped the commanded speed at 0.30 m/s (vel_max) and the tilt at 4 deg (max_deg, which limits the acceleration to about 0.7 m/s^2).
Nimbus's waypoint presets: Slow 0.25 m/s / 0.35 m/s^2 / 0.8 m/s^3, Normal 0.35 / 0.55 / 1.25, Fast 0.5 / 0.8 / 2.0.
CHANGE (src/xy_hold_core.c/.h, patch v4.9.2_to_v4.9.3.patch):
  vel_max 0.30 -> 0.50 m/s (the most the CH12/CH16 command can carry: 1 us = 1 mm/s over 1000..2000 us).
  NEW vel_deg = 6.0: the tilt limit of the VELOCITY mode only (xyUpdateVel: output clamp and integrator limit). The position hold keeps max_deg = 4.0.
PC side (same day): MOVE speed limit 0.50 m/s, Slow / Normal / Fast preset buttons in the MOVE card, acceleration/jerk follow the speed (nimbus_core/moves.py limits_for_speed), the depth brake distance grows with speed, mapper VEL_MAX 0.50.
An older FC (v4.9.2) clamps at 0.30 m/s itself, so the new PC limits are safe with either firmware.
NOT tested: any flight above 0.30 m/s. Step up in a large clear space: 0.35, 0.5 m/s, with tape and the leg-accuracy check. Braking from 0.5 m/s needs about 0.4-0.8 m plus the glide.
Build (clean, 449 files, size 809,901 bytes vs v4.9.2 809,869): in ~/droneforge/bf_v473R/repo, after rm -rf obj:
  PATH=~/droneforge/toolchain_x86/gcc-arm-none-eabi-10.3-2021.10/bin:$PATH BETAFLIGHT_CONFIG=~/droneforge/bf_fork_src/config_repo/config make -j8 CONFIG=MATEKH743 OPTIONS="USE_EKF USE_EKF_BARO USE_RANGEFINDER USE_RANGEFINDER_OPTFLOW_MTF USE_OPTICALFLOW NIMBUS_SEND_STATE" hex
  (the toolchain in ~/droneforge/toolchain is aarch64: do not use; an incremental build without OPTIONS fails to link)
FLASH only with the owner's go-ahead (FC on USB replugged after any df.py logs, battery off, disarmed, GCS closed, wait 75 s):
   cd ~/Music/DroneForge && python3 tools_scripts/df.py flash firmware/fc_matek_h743/builds/2026-12-03_fc-hybrid-v4.9.3-fast_BUILT_NOT-FLASHED/fc-hybrid-v4.9.3-fast_matek-h743_betaflight-4.5.4.bin --debug-hold
ROLLBACK (what is on the FC now): the same command with builds/2026-12-03_fc-hybrid-v4.9.2-biasq_BUILT_NOT-FLASHED/*.bin (flashed 2026-12-03).
