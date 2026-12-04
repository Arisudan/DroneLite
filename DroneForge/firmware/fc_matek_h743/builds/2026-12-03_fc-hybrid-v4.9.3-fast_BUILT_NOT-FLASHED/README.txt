v4.9.3-fast = v4.9.2 (flow in the EKF frame + accel-bias process noise) + a FASTER VELOCITY MODE. THE ONE FIRMWARE LINE (owner, 2026-12-03: no more version numbers, this folder is overridden in place).
STATE: this folder holds the OVERRIDDEN build (BUILT 2026-12-03 17:28, NOT FLASHED, NOT FLOWN). The v4.9.3 that was flashed at 16:37 and flown on 12-03 (speed gain kv 5) is backed up in ~/droneforge/backups/v4.9.3_kv5_as_flashed/ (that is the rollback).
CHANGES against v4.9.2 (src/xy_hold_core.c/.h, patch v4.9.2_to_v4.9.3.patch), velocity mode only (xyUpdateVel); the position hold keeps kv 5.0 and max_deg 4.0:
  vel_max 0.30 -> 0.50 m/s (the most the CH12/CH16 command can carry; the PC caps itself at 0.49 because the FC rejects 2001 us).
  vel_deg = 6.0: the tilt limit of the velocity mode.
  vel_kv = 8.0 (NEW in this override): the speed-loop gain (deg of tilt per m/s of speed error). 12-03 tests with kv 5: the measured speed lagged a 0.47 m/s command by about 1.5 s (time constant about 1.2 s), the drone coasted 2-3 s after the command ended. Expected with 8: time constant about 0.75 s.
RISKS (kv 8, untested): speed-loop oscillation with the flow estimate lag, a more restless hover from EKF noise, a stronger reaction to the take-off push. Roll back to the backup if the hover looks worse. glide_s 2.0 on the PC side was set for kv 5 and may be a little long (a few cm of undershoot).
PC side (same day): MOVE speed 0.05-0.49 m/s, Slow 0.25 / Normal 0.35 / Fast 0.48 presets, depth stop grows with speed, a telemetry gap up to 1.0 s keeps the command, closed-loop legs + cross-track correction.
Build (incremental, in ~/droneforge/bf_v473R/repo; a clean build needs rm -rf obj first):
  PATH=~/droneforge/toolchain_x86/gcc-arm-none-eabi-10.3-2021.10/bin:$PATH BETAFLIGHT_CONFIG=~/droneforge/bf_fork_src/config_repo/config make -j8 CONFIG=MATEKH743 OPTIONS="USE_EKF USE_EKF_BARO USE_RANGEFINDER USE_RANGEFINDER_OPTFLOW_MTF USE_OPTICALFLOW NIMBUS_SEND_STATE" hex
  (the toolchain in ~/droneforge/toolchain is aarch64: do not use)
FLASH (FC on USB, REPLUGGED after any df.py logs, battery off, disarmed, GCS and monitors closed, wait 75 s):
   cd ~/Music/DroneForge && python3 tools_scripts/df.py flash firmware/fc_matek_h743/builds/2026-12-03_fc-hybrid-v4.9.3-fast_BUILT_NOT-FLASHED/fc-hybrid-v4.9.3-fast_matek-h743_betaflight-4.5.4.bin --debug-hold
   The tool prints "Build date/time/rev" at the end: it must read Dec 3 2026 17:28:xx for this override (16:37 = the old kv 5 one).
ROLLBACK: the same command with ~/droneforge/backups/v4.9.3_kv5_as_flashed/fc-hybrid-v4.9.3-fast_matek-h743_betaflight-4.5.4.bin
