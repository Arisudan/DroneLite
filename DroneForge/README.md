# DroneLite

Autonomous indoor camera-based drone stack (inspired by NimbusOS) running on a 3-inch quadcopter (`Matek H743` + custom Betaflight `v4.9-velocity` + `MTF-02P` range/optical-flow + `DJI O4 Pro` + `ELRS 2.4 GHz`) with a PyQt6 ground control station and a Gazebo Harmonic + ROS 2 Jazzy simulator.

> [!NOTE]
> Read [`START_HERE.md`](START_HERE.md) for standing safety rules and [`HANDOFF.md`](HANDOFF.md) for the chronological engineering log.

## Architecture

```text
 LAPTOP (Python 3.12)                                               DRONE (3-inch quad)
 ┌──────────────────────────────────────────────┐        ┌───────────────────────────────────┐
 │ nimbus_gcs (PyQt6 UI: FLY, VIDEO, SETUP, ...)│        │ Matek H743 (Betaflight 4.5.4+DF)  │
 │ nimbus_core (Qt-free director, moves, safety)│  CRSF  │  height_hold + xy_hold + vel mode │
 │ nimbus_pc (CRSF/MSP codec, 100 Hz 16-ch TX)  ├─2.4GHz►│  MTF-02P range+flow (UART3)       │
 │   telemetry 0xD6 + MSP probes  ◄─────────────┼─ELRS───┤  GEPRC ELRS 2.4 GHz RX (4.1.0)    │
 │ vision_engine (DA3 Depth, SP+LG VO, YOLO)    │        └───────────────────────────────────┘
 │ realmap (ROS 2 Jazzy, RTAB-Map, real_explore)│   DJI O4 Pro ──► CosmoStreamer ──► udp://0.0.0.0:3000
 └──────────────────────────────────────────────┘
```

- **Uplink (100 Hz, 16-ch CRSF, ELRS `100Hz Full`, `Telem Ratio 1:2`, `Switch Mode 16ch Rate/2`):** CH1–4 sticks, CH5 ARM, CH9 target height (`0–2.5 m` / LAND), CH10 hover-reference throttle, CH11 mode (`ALT HOLD` / `POS HOLD` / `v4.9` velocity), CH12 & CH16 body-velocity commands (`vfwd`, `vright`), CH13–15 VO position aid.
- **Downlink:** Compact `0xD6` state frame (range, flow, EKF velocity, attitude), battery, flight-mode text, link stats, and MSP-over-CRSF probes (`104`, `105`, `150`).

## Current Status

- **Verified on hardware (`v4.9-velocity`):** 100 Hz 16-ch ELRS link, EKF telemetry, `SAFE`/disarm, hold CSV logging (`range_age_s` + `steer_senders`), `ceiling_jump_m` range-spike guard, `±0.15 m/s` velocity steps, `VO` aid reaching FC `DF_HOLD` (32–62%), and live `EXPLORE` steering (`21.0 Hz`) on the RTX 5090 laptop.
- **Ground control & tooling:** Redesigned **FLY** tab (top telemetry bar, full Video/Map click-to-swap PiP, inline `PRE-FLIGHT | MOVE` stack, breathable `VISION` bar with `MAP` toggle), `hold_report.py` flight critic, and `hover_fit.py` `.BFL` hover-throttle fitter.
- **In progress:** Verifying `MOVE` (`cmd_dist` bound + auto-`DEPTH` `< 0.80 m` obstacle brake) on the RTX 5090 laptop, applying fitted `thr_hover0` (`0.7741` vs `0.6598`), and full Gazebo + real-room `EXPLORE` tuning.

## Quick Start

```bash
# 1. Check/install ROS 2 Jazzy, Gazebo Harmonic, RTAB-Map, Python deps, and ~1.4 GB models
./setup_new_laptop.sh [--install]

# 2. Launch the PyQt6 Ground Control Station
cd software/pc && python3 -m nimbus_gcs --port /dev/serial/by-id/usb-Silicon_Labs_CP2102*-port0 --connect

# 3. Full Gazebo house simulator (RTX GPU recommended for Depth Anything 3)
DF_FW=v49 ./sim.sh start            # ./sim.sh stop | status

# 4. Headless light Gazebo move test (CPU-friendly)
gazebo/run_light_sim.sh start       # python3 tools_scripts/sim_move_test.py

# 5. Post-flight logs & analysis (FC on USB, disarmed, battery OFF, >= 60 s)
python3 tools_scripts/df.py logs --free
python3 tools_scripts/hold_report.py
python3 tools_scripts/hover_fit.py docs/fc_logs/20261201/*.BFL

# 6. Run tests & dry-run GitHub sync
python3 tools_scripts/df.py test
bash ~/Music/publish_dronelite.sh --dry-run
```

## Project Layout

| Path | Purpose |
|---|---|
| `software/pc/nimbus_core/` | Qt-free flight logic: `core.py`, `director.py`, `autonomy.py`, `moves.py`, `safety.py`, `roam.py`, `steering.py`, `hold_log.py`, `kalman.py`, `rectify.py`, `simsession.py`, `settings.py` |
| `software/pc/nimbus_gcs/` | PyQt6 GCS: `fly_page.py`, `move_card.py`, `video_page.py`, `vision_bar.py`, `vision_engine.py`, `rviz_map_view.py`, `map_feed.py`, `bfl.py`, setup/analyze/settings tabs |
| `software/pc/nimbus_pc/` | Pure-Python CRSF/MSP codec, 100 Hz `sender.py`, `session.py`, `doctor.py`, `live.py`, `gamepad.py`, `watchdog.py`, `emulator.py` |
| `software/pc/realmap/` | `o4_map_node.py` (Depth Anything 3 + FC odometry → RTAB-Map) and `real_explore.py` (frontier explorer) |
| `gazebo/` | Gazebo Harmonic + ROS 2 Jazzy simulator (`droneforge_house.sdf`, `fc_v4_5_bridge.py`, `sim_radio.py`, `libhh_*.so`, `depth_server.py`) |
| `firmware/fc_matek_h743/` | Matek H743 Betaflight 4.5.4 custom builds (`v4.3` → `v4.9-velocity`), patches, config backups |
| `firmware/tx_dongle/` | Local-only DIY ESP32-C3 + E28 ELRS 4.1.0 TX builds, schematics, and bring-up checklists |
| `tools_scripts/` | `df.py`, `hold_report.py`, `hover_fit.py`, `get_models.py`, bench/sensor scripts |
| `config/` | `flight_settings.json` and `moves.json` |
| `docs/`, `archive/`, `reference/` | Local-only flight logs (`.BFL`, `*_hold.csv`), specs, NimbusOS RE notes, and historical archives |

## Hardware & Radio Reference

> [!IMPORTANT]
> **Matek H743 quirks:** Always exit Betaflight CLI with `save` (not `exit`, which drops USB until power-cycle); unplug FC USB before arming; serial port 2 baud is `262144`.

- **Airframe:** 3-inch quad (`160 mm` tip-to-tip, `177 mm` motor-to-motor, T-Motor F1404 KV2900, Tattu R-Line v5 850 mAh 4S, Matek H743, MTF-02P on UART3, DJI O4 Pro).
- **ELRS:** Binding phrase: `<BINDING_PHRASE>` (UID `<BINDING_UID>`; kept out of the public repository). ELRS 4.1.0 on both TX and RX.
- **DIY TX pin map (ESP32-C3 + E28):** NRESET GPIO1, BUSY GPIO2, DIO1 GPIO3, SCK GPIO4, MISO GPIO5, MOSI GPIO6, NSS GPIO7, RXEN GPIO8, TXEN GPIO9, CRSF RX/TX GPIO20/21 (USB is power-only; CRSF runs at `115200` on GPIO20/21).
