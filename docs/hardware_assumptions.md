# NIDAR RescueSwarm: Hardware Engineering Assumptions & Specifications

**Document Version:** 2.0 (Synced with `NIDAR_BOM_AND_SYSTEM_SPECIFICATION.md` / `Final Ordered BOM.xlsx` + Phase-1 Configuration)  
**Project:** NIDAR Autonomous Multi-UAV Search & Rescue Swarm  
**Target Full Fleet Configuration:** 2-Quadcopter Swarm, 10 Packages (`0.200 kg` each, `[5, 5]` allocation)  
**Active Build Step:** Phase 1 — Single-drone baseline flight tests (no companion computer, camera, LiDAR, RTK, or payload rack)

> **Provenance Tags:**
> - `[DATASHEET]`: Direct manufacturer specification sheet or certified test data.
> - `[SIMULATION_DERIVED]`: Calculated dynamically via interpolation (`MOTOR_TEST_DATA`) or simulation models.
> - `[ESTIMATE]`: Engineering estimate pending scale/bench measurement.
> - `[NEEDS_PHYSICAL_MEASUREMENT]`: Placeholder value that must be weighed or measured on the real aircraft before flight sign-off.

---

## 1. Full System Configuration (Phase 2 / Competition — `NIDAR_PROFILE=full`)

Synced directly from [`NIDAR_BOM_AND_SYSTEM_SPECIFICATION.md`](../NIDAR_BOM_AND_SYSTEM_SPECIFICATION.md) and [`simulation/hardware/config.py`](../simulation/hardware/config.py).

| Metric | Target Limit | Modeled Value | Provenance / Status |
| :--- | :--- | :--- | :--- |
| **Fleet Size** | 2 Quadcopters | 2 Quadcopters (980 mm wheelbase) | Ordered BOM |
| **Total Packages** | 10 × 200 g | 10 (D1: 5, D2: 5) = `2.000 kg` | Organizer-supplied |
| **Airframe** | Custom 3K CF folding | 3 mm CF deck + 2 mm octagons + 4× 25×21×500 mm tubes + Z25 folding joints + 780 mm track CF skids | Ordered BOM |
| **Propulsion** | 4× integrated FOC | 4× Hobbywing X6-SE 280KV (30A cont / 60A burst FOC ESC) + 22×7.0 (2270) folding props (`24.0 kgf` total peak) | `[DATASHEET]` |
| **Flight Controller & Nav** | Pixhawk 6C + RTK + LiDAR | Think Robotics Pixhawk Pro 6C kit (M9N GNSS, V6 433 MHz) + GenX ZED-F9P RTK GNSS + Benewake TFmini Plus LiDAR | Ordered BOM |
| **Companion & Vision** | Jetson + HQ camera | NVIDIA Jetson Orin Nano Super (8 GB, 67 TOPS) + 256 GB NVMe + Arducam IMX477 HQ IR-Cut (6 mm CS, 63° HFOV) | Ordered BOM |
| **Battery** | 6S LiPo | Tattu 22,000 mAh 6S 25C LiPo (`22.2 V`, `488.4 Wh` nominal, `390.72 Wh` usable 80%, `97.68 Wh` reserve 20%, `2.650 kg`) | `[DATASHEET]` |
| **Payload Release** | 5-slot rack | PETG/CF 5-slot drop rack (`0.180 kg`) + 5× MG90S metal-gear servos (`0.067 kg`) | `simulation/hardware/config.py` |
| **Drone 1 / Drone 2 Dry Mass** | — | `7.1479 kg` (D1) / `7.1488 kg` (D2) | Reconciled BOM sum (`[ESTIMATE]` on printed parts) |
| **Drone 1 / Drone 2 Loaded AUW** | — | `8.1479 kg` (D1) / `8.1488 kg` (D2) | + 5 × 0.200 kg kits |
| **Combined Fleet AUW** | ≤ 25.0 kg | `16.297 kg` (34.8% margin) | Compliant |
| **Thrust-to-Weight (`T/W`)** | ≥ 1.50:1 | `2.95:1` (loaded) / `3.36:1` (dry) | `[SIMULATION_DERIVED]` |
| **Avionics Power Draw (Full)** | — | `30.0 W` (Jetson + SSD + cam + FC + RTK + LiDAR + RC + servos) | `[ESTIMATE]` |
| **Safety Pilot RC** | Dual-link / mesh | Skydroid T12 (D1) + FlySky FS-i6 / FS-iA6B (D2) + ALFA AWUS036ACM 802.11s mesh | Ordered BOM |

> **Reconciliation Note:** The raw `Final Ordered BOM.xlsx` sheet sums to `7,809.8 g` dry because it counts the full `987 g` Anycubic PETG filament spool (instead of `~340 g` printed canopy + drop rack parts) and sums both RC receivers on a single row.

---

## 2. Phase-1 Hardware Configuration (`NIDAR_PROFILE=phase1`)

Phase 1 flies **one stripped-down airframe** running PX4 Mission mode directly from QGroundControl — no companion computer, no camera, no LiDAR, no RTK, no payload rack/servos.

### What Is Fitted (Per Drone)
- Pixhawk 6C running PX4 (same version as `simulation/imported/PX4-Autopilot`)
- Standard M9N GNSS/compass from the Pixhawk 6C kit (RTK ZED-F9P **not** fitted)
- Custom 3K CF 980 mm wheelbase folding frame (Z25 joints), landing gear, dampers, canopy/mounts, wiring, fasteners, SwiftWing PDB-6S
- 4× Hobbywing X6-SE 280KV integrated motor/FOC ESC + 4× 22×7.0 folding props
- Tattu 22,000 mAh 6S 25C LiPo (`2.650 kg`, `488.4 Wh`)
- **SIYI HM30** air unit: RC (S.BUS into Pixhawk `RC IN`) + MAVLink telemetry (air-unit UART into Pixhawk `TELEM1`) to QGroundControl

### What Is NOT Fitted in Phase 1 (Removed From Full D1 Dry Mass)

| Component | Mass Delta (kg) | Provenance | Notes |
| :--- | :---: | :--- | :--- |
| `jetson_orin_nano` | `-0.1760` | `[DATASHEET]` | Companion computer not fitted |
| `storage` (NVMe SSD) | `-0.0070` | `[DATASHEET]` | Belongs to Jetson |
| `camera` (Arducam IMX477) | `-0.0530` | `[DATASHEET]` | Search camera not fitted |
| `payload_drop_rack_4slot` | `-0.2470` | `[DATASHEET]` | 5-slot rack ribs (`0.180 kg`) + 5× MG90S servos (`0.067 kg`) |
| `dcdc_converters` | `-0.0400` | `[DATASHEET]` | Hobbywing 10A HV UBEC for servos (`0.035 kg`) + Matek BEC12S-PRO for Jetson (`0.005 kg`) |
| `lidar` (Benewake TFmini Plus) | `-0.0200` | `[DATASHEET]` | Not fitted in Phase 1 |
| `rtk_gnss_rover` (ZED-F9P + helix) | `-0.0740` | `[DATASHEET]` | Standard M9N GNSS used instead |
| `telemetry_radio` (V6 433 MHz) | `-0.0250` | `[DATASHEET]` | Replaced by SIYI HM30 on `TELEM1` |
| `rc_receiver_d1` (Skydroid T12 RX) | `-0.0140` | `[DATASHEET]` | Replaced by SIYI HM30 S.BUS |
| `pca9685` | `0.0000` | Note | Not a separate line item in `HARDWARE_BOM` |
| Packages (5 × 0.200 kg) | `-1.0000` | — | Removed vs loaded AUW |
| **Added:** `siyi_hm30_air_unit` | `+0.0740` | `[DATASHEET]` | Official SIYI HM30 spec (fan incl., antennas excl.) |
| **Added:** `siyi_hm30_antennas_and_cables` | `+0.0300` | `[NEEDS_PHYSICAL_MEASUREMENT]` | Placeholder: 2× omni antennas + pigtails + mounts + GH1.25 cables |

### Phase-1 Performance Summary (`python3 -m simulation.hardware.config`)

| Metric | Formula / Inputs | Value | Provenance |
| :--- | :--- | :--- | :--- |
| **Phase-1 AUW** | `7.1479 - 0.6560 + 0.1040` (0 packages) | **`6.5959 kg`** | `[ESTIMATE / NEEDS_PHYSICAL_MEASUREMENT]` |
| **Thrust / Motor** | `6.5959 / 4` | `1.6490 kgf` | `[SIMULATION_DERIVED]` |
| **Thrust-to-Weight** | `24.00 / 6.5959` | **`3.639:1`** | `[SIMULATION_DERIVED]` |
| **Hover Throttle (Bench Curve)** | 1D linear interp of `MOTOR_TEST_DATA` | **`52.36%`** | `[SIMULATION_DERIVED]` |
| **Hover Throttle (SITL cmd `u`)** | `(sqrt(F/k) - 150) / 850` | `0.4403` | `[SIMULATION_DERIVED]` |
| **Propulsion Hover Power** | `4 × 133.28 W` (1D interp) | `533.11 W` | `[SIMULATION_DERIVED]` |
| **Avionics Power (Phase 1)** | Pixhawk 6C + M9N + SIYI HM30 placeholder | `10.00 W` | `[NEEDS_PHYSICAL_MEASUREMENT]` |
| **Total Hover Power** | `533.11 + 10.00` | `543.11 W` | `[SIMULATION_DERIVED / ESTIMATE]` |
| **Usable Energy (80%)** | `0.80 × 488.4 Wh` | `390.72 Wh` | `[DATASHEET / POLICY]` |
| **Hover Endurance (80% usable)** | `(390.72 / 543.11) × 60` | **`43.16 min` (`2589.9 s`)** | `[SIMULATION_DERIVED / ESTIMATE]` |

---

## 3. Propulsion Model (`Hobbywing X6-SE 280KV + 22×7.0 Props, 6S 22.2 V`)

Defined as the single source of truth in `simulation/hardware/config.py` (`MOTOR_TEST_DATA`):

- Peak thrust per motor: `6.000 kgf` (`24.0 kgf` / `235.4 N` total for 4 motors) `[DATASHEET]`
- Integrated FOC ESC ratings: `30 A` continuous / `60 A` peak burst (10 s) `[DATASHEET]`
- Main connector: Amass XT90-S (`90 A` cont / `120 A` peak) `[DATASHEET]`
- Main wiring: 10 AWG silicone (`140 A` rating `< 30 cm`) `[DATASHEET]`
- Motor wiring: 16 AWG silicone (`35 A` rating) `[DATASHEET]`

---

## 4. Battery Energy & 30-Minute Rule

- **Pack:** Tattu 22,000 mAh 6S 25C LiPo (`22.2 V` nominal, `25.2 V` max, `19.8 V` cutoff under load) `[DATASHEET]`
- **Nominal Energy:** `22.2 V × 22.0 Ah = 488.4 Wh` `[DATASHEET]`
- **80% Usable Energy:** `390.72 Wh` `[POLICY]`
- **20% Hard Emergency Reserve:** `97.68 Wh` `[POLICY]`
- **Note:** `Final Ordered BOM.xlsx` Sheet1 / Col J also notes the Revogreen 22.8 V 22,000 mAh solid-state pack (`1.430 kg`) as an alternate lightweight pack (not primary ordered).
- **Competition Rule:** Actual mission duration must satisfy `mission_duration ≤ battery_supported_duration` **AND** `mission_duration ≤ 30 min (1800 s)`.

---

## 5. Items Requiring Physical Measurement Before Flight Sign-Off

1. `siyi_hm30_antennas_and_cables` (`0.030 kg` placeholder) — weigh both omni antennas, RF pigtails, mount brackets, and GH1.25 UART/S.BUS harnesses.
2. `printed_parts` (`0.160 kg` `[ESTIMATE]`) — weigh actual printed PETG canopy, GNSS mast, and mounts for Phase 1.
3. `PHASE1_AVIONICS_POWER_W` (`10.0 W` placeholder) — measure Pixhawk 6C + M9N GNSS + SIYI HM30 air-unit idle/transmit current draw on a bench power supply.
4. Full Phase-1 airframe dry mass, battery-loaded AUW, and CG location on a calibrated scale.
5. Real hover throttle, hover current/min, cruise current/min, and voltage sag under load from Stage 2/3 `.ulg` flight logs (see [`docs/phase1_flight_test_plan.md`](phase1_flight_test_plan.md)).
6. Phase-2 items when installed: 5-slot drop rack + servos, soldered power harness, IMX477 camera mount, TFmini Plus bracket, ZED-F9P rover + helix mast.
