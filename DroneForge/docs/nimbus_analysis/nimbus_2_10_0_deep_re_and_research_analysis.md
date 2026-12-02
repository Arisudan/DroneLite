# Deep Reverse-Engineering & Research Analysis: NimbusOS 2.10.0-beta & Droneforge Ecosystem

**Date:** 2026-12-02  
**Artifacts Analyzed:**
- `/home/htic/Downloads/NimbusOS-2.10.0-beta-amd64.deb` (`nimbusos-ui` v2.10.0~beta, built `2026-08-19`, `1.6 GB`)
- `https://github.com/droneforge/NimbusOS-Desktop` & `https://github.com/droneforge/yolov11-UAV-finetune`
- `https://thedroneforge.com/` (landing, `/journey`, `/community/changelog/{230,220,214,200,1010}`, `/community/examples/may-2026`, `/community/research/airdreamer-generalist-drone-navigation`, `/community/research/cosfly-track-uav-visual-tracking-dataset`)

---

## 1. What Changed in NimbusOS 2.10.0-beta (vs 2.9.0)

Extraction of `NimbusOS-2.10.0-beta-amd64.deb` (`/opt/NimbusOS/resources/`) reveals a major architectural leap from 2.9.0 in **state estimation**, **trajectory generation**, **automated flight diagnostics**, **LLM vision-action agents**, and **hardware support**:

### 1.1 Next-Gen State Estimation (`DfKalman2Predictor`, `KalmanKinPredictor`, `libvertKin.so`)
- **Multi-Estimator Architecture (`stateEstimator.js`, `StateSelectorLoop`):**
  NimbusOS 2.10.0-beta runs four selectable estimators in parallel (`kalman_kin`, `df_kalman`, `df_kalman_2`, `gps_baro`):
  - **`df_kalman_2` (`DfKalman2Predictor`):** Brand-new 2nd-generation estimator with **delayed-command pseudo-measurements** (`applyDelayedCommandPseudoMeasurement`), an IMU sample ring buffer (`FusionImuSample`, `FusionEvent`, `FusionSnapshot`), **barometer bias & NIS gating** (`baro_bias_m`, `baro_innovation_sigma_m`, `baro_nis`), **accelerometer bias** (`accel_bias_mps2`), and **terrain absorption** (`absorb_range_surface`, `covariance_after_terrain`).
  - **`kalman_kin` + `libvertKin.so`:** Compiled C vertical/kinematic EKF (`vertKin_predict`, `vertKin_update_2`, `vertKin_update_3`, `ekf_get`) with `NIMBUS_KALMAN_PROFILE` selection and `fallbackHoverThrottle01()`.
  - **`gps_baro`:** Outdoor GPS + Baro fusion state estimator (`gps_baro_state`).
- **Why this matters for our DroneForge:** Our `v4.9` flight logs (`20261201_183204_hold.csv`) showed the FC EKF under-reading forward speed (`+0.068 m/s` vs `+0.15 m/s` commanded) and vertical bobbing (`0.30–0.72 m`). NimbusOS 2.10.0-beta solves both by fusing **delayed command pseudo-measurements** + **IMU fusion events** + **surface-aware range gating** (`absorb_range_surface`)!

### 1.2 Time-Optimal Jerk-Limited Control (`Ruckig` + `DfLqrController` + `df_1_1_lqr_controller`)
- **Ruckig Trajectory Generator:** `nimbus_core` links **Ruckig** (`ruckig::VelocityThirdOrderStep1/2`, `VelocitySecondOrderStep1/2`, `CalculateRuckigTrajectory`, `SampleRuckigTrajectory`) to generate smooth 3-axis jerk-limited reference windows (`waypoint_desired_trajectory_window`, `DesiredTrajectorySample`) instead of simple 1D ramps.
- **LQR + Hover Calibration:** `DfLqrController::SetHoverThrottle01(float)` + `df_1_1_lqr_controller.cpp` + `dataops::calibration::fitMain` (`HoverCalibrationResult`, `baseline_throttle`, `accel_to_throttle_gain`).

### 1.3 Automated Post-Flight Critic & Health Engine (`dataops::critic`)
- **New `DataOpsOperation` (`FlightScore`, `TelemetryHealth`):**
  - **`OptrangePayloadFlatlineMeasurement`:** Detects frozen/flatlined MTF-02P optical-flow or range payloads after throttle crosses the flight threshold (`Optrange distance strength`).
  - **`MeasureDfLqrTransparency`:** Measures reference vs measured state, tracking error, update interval, and passive stability coherence.
  - **`SelectedStateHoverThrottleMeasurement` & `EvaluatePlantHealth`:** Compares configured hover throttle against fitted neutral throttle and computes `Velocity reference/response coherence`.

### 1.4 Built-In Vision-Action LLM Agents (`gpt56Sol.js`, `gptRealtime.js`)
- NimbusOS 2.10.0-beta ships two structured LLM control loops (`choose_drone_action` tool) that consume `camera`, `selected_state`, `depth_preview`, `depth_occupancy`, and `battery`:
  - **Actions:** `continue`, `start`, `takeoff`, `hold_position`, `move_forward`, `set_relative_waypoint`, `turn`, `land`, `stop`.
  - **Topics:** `gpt_realtime_decision`, `gpt_5_6_sol_decision`, `gpt_realtime_depth_occupancy_enabled`.

### 1.5 Hardware, Firmware & Models Bundled in 2.10.0-beta
- **Betaflight Binaries (`flash-utils/betaflight/bin/`):** `axis.bin`, `betafpv.bin`, `betafpv-v2.bin` (`BETAFPVG473_V2`, `Air75V2`), `lionbee.bin` (`rx_spi_protocol = EXPRESSLRS`, `serial 4 262144` MTF-02P).
- **ELRS (`flash-utils/elrs/`):** `drone/firmware.bin` and `nimbus/v1/{bootloader,partitions,boot_app0,firmware}.bin`.
- **Autonomy & Safety FlatBuffers (`AutonomyRequestType`):** `Takeoff`, `Land`, `RelativeWaypoint`, `ReturnHome`, `LandPerimeterBreach`.
- **On-disk Vision Model:** `assets/models/yolo/yolov12n-face.onnx` (`11 MB`, person-head detection gated by stationary/mobile tracking).
- **CRSF / Hardware Layer:** `droneforge-crsf-service` (open-source CMake C++ service in `droneforge/NimbusOS-Desktop`), plus `ResolveVideoReceiverChannelForVtxConfig` and `BetaflightPassthrough` flashing.

---

## 2. Website, Changelogs & Research Synthesis

### 2.1 `thedroneforge.com` Changelogs & SDK (`NimbusOS-Desktop`)
- **Platform Evolution:**
  - `v2.1.4`: Direct Python SDK (`telemetry`, `video`, `autonomy` stack access).
  - `v2.2.0` + Python SDK `v0.1.9`: Inference drawing in SDK, improved state estimation, 7-day recording retention.
  - `v2.3.0`: Stronger tilt/upside-down auto-stop, `ReturnHome` preservation after state resets, drift-tolerant waypoint continuation (doesn't restart route on brief threshold exits), automatic `Air75 2` & VRX channel detection.
- **`NimbusOS-Desktop` (`README.md`):** Visual node-graph agent builder + expression engine (`roll`, `pitch`, `yaw`, `throttle`, `aux1`, `aux2` in CRSF `172..1811`) + `droneforge-crsf-service` C++ source.

### 2.2 `droneforge/yolov11-UAV-finetune`
- Lightweight **YOLO11n** (`640×640` RGB, `.pt` + `.onnx`) trained on `6,877` train / `1,966` val / `985` test images + synthetic drone swarm simulator (`synthetic_drone_swarm_sim/`), achieving **`96.8% mAP50`** (`dj-air3`) and **`80.1% mAP50`** (`uav`) for edge UAV detection/chasing.

### 2.3 Research Notes (`AirDreamer` & `CosFly-Track`)
- **`AirDreamer` (arXiv:2606.03252v1):** Goal-directed navigation from **monocular onboard depth + low-dim state alone** (no pre-built map). Uses a Dreamer latent world model + sparse-reward RL policy outputting **body-frame velocity + yaw commands** (`59.3 ± 15.8%` success in XTDrone, `+5.3 pp` over DepthNav) — validates our `v4.9` body-velocity control interface!
- **`CosFly-Track` (arXiv:2605.17776v2):** `12,000` trajectories (`2.4M` timesteps) for moving-target tracking via **MuCO** (continuous 3D multi-constraint optimization, `22×` faster than A\*). Key takeaway: **paired clean + perturbed trajectories** (DAgger-style recovery from noisy pose/drift) dramatically improve yaw and tracking robustness (`78.3%–95.6% SR@1m`).

---

## 3. Breakthroughs & Concrete Upgrades for Our DroneForge

| Area | What NimbusOS 2.10.0-beta / Research Does | What We Can Apply Next in Our DroneForge |
|---|---|---|
| **1. `MOVE` & EKF Speed Coherence** | `DfKalman2Predictor` fuses **delayed command pseudo-measurements** + checks `Velocity reference/response coherence`. | Log/monitor `sent_vel` vs `fc_vfwd/vright` coherence in `hold_report.py`; keep our new `cmd_dist` bound so an under-reading EKF never causes runaway. |
| **2. Hover Throttle Calibration** | `HoverCalibration::fitMain` fits **neutral throttle** & `accel_to_throttle_gain` from flight logs (`SelectedStateHoverThrottleMeasurement`). | Auto-fit `thr_hover0` from our `.BFL` logs (today's logs showed lift-off at `0.66–0.72` vs configured `0.6598`). |
| **3. Trajectory Smoothing** | Uses **Ruckig** 3-axis jerk-limited trajectories (`desired_trajectory_window`). | Upgrade `moves.py` / `roam.py` from 1D `SpeedProfile` to 2D/3D coupled jerk-limited trajectories (or Python `ruckig` / `toppra` if needed). |
| **4. Surface-Aware Range Gating** | `absorb_range_surface` + `OptrangePayloadFlatlineMeasurement` + `baro_bias_m` in `DfKalman2`. | Complement our new `ceiling_jump_m` guard with flatline detection in `safety.py` / `hold_report.py`. |
| **5. Vision & Autonomy** | `choose_drone_action` LLM loop (`camera` + `selected_state` + `depth_occupancy`) + `AirDreamer`-style body-velocity + yaw commands. | Our `v4.9` FC velocity mode + `DEPTH` + `MOVE`/`EXPLORE` already matches the `AirDreamer` / `gptRealtime` action interface (`move_forward`, `set_relative_waypoint`, `turn`, `land`). |

---

## 4. Verification notes (Claude, 2026-12-02): comparison of the two .deb files, 2.9.0 vs 2.10.0-beta
Method: `nimbus_core`, `nimbus_schema.bfbs` and `app.asar` of both packages extracted and compared (string counts, schema names, asar file lists).
- **The core is almost unchanged** (9,421,088 -> 9,466,264 bytes). Every estimation / control / diagnostics item that section 1 calls new in 2.10.0-beta is ALREADY in 2.9.0 with identical string counts: `DfKalman2` (87 / 87), `applyDelayedCommandPseudoMeasurement` (2 / 2), `ruckig` (109 / 109), `OptrangePayloadFlatline` (1 / 1), `MeasureDfLqrTransparency` (10 / 10), `HoverCalibration` (3 / 3), `libvertKin` (1 / 1), `NIMBUS_KALMAN_PROFILE` (2 / 2). Reports 03 / 04 / 05 (2026-11-06) already describe them. Section 1.1-1.3 is therefore NOT a "leap from 2.9.0".
- **What is really new in 2.10.0-beta:** schema +74 names, nothing removed: gamepad profiles / calibration (`GamepadArmProfile`, axes, devices, throttle output profile), `GPT56SolDecisionMessage` + token / cost fields (new `gpt56Sol.js`, `GPT56SolManager.js`; the older GPT realtime pilot was already in 2.9.0), `MspVtxConfigMessage` (VTX table / power). The asar gains 16 files (gamepad, GPT-5.6 Sol, VTX); `yaw-turn-command-message.js` changed (the `hold` field).
- **Not found in either core:** `df_esekf_state` (the topic the Python SDK 0.1.13 subscribes to, so that SDK targets a newer build than both packages), `msp_tx_request`; `choose_drone_action` lives in the UI JavaScript, not in the core.
- **Row 1 of section 3 is unsupported.** Nothing shows that 2.10.0-beta fixes an EKF under-read, and our under-read is not a filter problem: the real `ekf/kinematic.c` driven on the PC (tools_scripts/ekf_host_sim, HANDOFF 6aa) tracks 0.15 m/s within 2 % for accel bias, attitude error and flow variance up to x20; a flow SENSOR reading 0.25 x the truth reproduces the flights. Fusing the commanded speed into the PC odometry would hide such a fault, not fix it.
- Web-page and arXiv claims (changelogs, AirDreamer, CosFly-Track, the YOLO11 numbers) were not re-checked.
