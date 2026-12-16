"""Authoritative Hardware Configuration and Single Source of Truth for NIDAR RescueSwarm.

All component masses, motor thrust curves, ESC ratings, battery parameters,
electrical limits, network topology, and payload distributions are defined here.
No constants should be duplicated in other simulation modules.
"""

from dataclasses import dataclass, field
from enum import Enum
from typing import Dict, List, Tuple


class DataSource(Enum):
    DATASHEET = "DATASHEET"
    SIMULATION_DERIVED = "SIMULATION_DERIVED"
    ESTIMATE = "ESTIMATE"
    NEEDS_PHYSICAL_MEASUREMENT = "NEEDS_PHYSICAL_MEASUREMENT"


@dataclass(frozen=True)
class ComponentSpec:
    name: str
    mass_kg: float
    source: DataSource
    description: str


# ============================================================================
# COMPONENT-LEVEL MASS MODEL (BOM) PER DRONE - Final Ordered BOM.xlsx
# ============================================================================
# Reconciliation notes against Final Ordered BOM.xlsx:
# - Sheet 'BOM' Row 8 lists the full 1 kg Anycubic PETG spool (987 g); on-drone
#   printed PETG parts are modeled realistically as 0.160 kg (canopy/mounts) +
#   0.180 kg (5-slot drop rack ribs) = 0.340 kg. (Raw sheet sum w/ full spool
#   and both RC receivers is 7,809.8 g dry / 8,809.8 g loaded.)
# - Battery is Tattu 22,000 mAh 6S 25C LiPo (2.650 kg, 22.2V, 488.4 Wh) per
#   BOM sheet rows 15 & 34 (Revogreen 22.8V 22Ah 1.430 kg solid-state is noted
#   in Sheet1 / Col J as an alternate lightweight pack).
# - Benewake TFmini Plus LiDAR (0.020 kg) is included per BOM row 11.

HARDWARE_BOM: Dict[str, ComponentSpec] = {
    "frame": ComponentSpec(
        name="Custom 3K Carbon Fiber Folding Frame (22-Inch Props)",
        mass_kg=1.5558,
        source=DataSource.DATASHEET,
        description=(
            "3mm 3K CF cross-beam/payload deck & sensor boom (0.498kg) + "
            "2mm CF top/middle octagons & battery tray (0.335kg) + "
            "4x 25x21x500mm CF arm tubes (0.3828kg) + 4x Z25 CNC folding joints (0.340kg)"
        ),
    ),
    "landing_gear": ComponentSpec(
        name="Carbon Fiber Landing Gear (780mm track)",
        mass_kg=0.1776,
        source=DataSource.DATASHEET,
        description="3x 16x14x1000mm 3K CF tubes cut into 4 struts (318mm) + 2 skids (620mm)",
    ),
    "printed_parts": ComponentSpec(
        name="PETG 3D-Printed Canopy & Mounts",
        mass_kg=0.160,
        source=DataSource.ESTIMATE,
        description="Canopy, RTK antenna mast, camera & LiDAR mounts (printed from 987g Anycubic PETG spool)",
    ),
    "dampers": ComponentSpec(
        name="Anti-Vibration Damper Balls Set",
        mass_kg=0.024,
        source=DataSource.DATASHEET,
        description="Glass-fibre anti-vibration plate with silicone damper balls",
    ),
    "motors": ComponentSpec(
        name="4x Hobbywing X6-SE 280KV + Integrated 30A/60A FOC ESC",
        mass_kg=1.228,
        source=DataSource.DATASHEET,
        description="Hobbywing X6-SE 280KV motor with integrated FOC ESC (307g per motor+ESC without prop)",
    ),
    "propellers": ComponentSpec(
        name="4x Hobbywing 2270 (22x7.0in) Folding Propellers",
        mass_kg=0.264,
        source=DataSource.DATASHEET,
        description="2x CW and 2x CCW 22x7.0 folding propellers (66g each; 1.492kg total propulsion)",
    ),
    "pixhawk": ComponentSpec(
        name="Think Robotics Pixhawk Pro 6C Kit (FC + PM + M9N GPS)",
        mass_kg=0.0835,
        source=DataSource.DATASHEET,
        description="Pixhawk 6C Pro FC, power module, M9N GPS, cables (108.5g total kit incl. 433MHz telemetry)",
    ),
    "telemetry_radio": ComponentSpec(
        name="V6 433 MHz 100 mW Telemetry Radio",
        mass_kg=0.025,
        source=DataSource.DATASHEET,
        description="433 MHz MAVLink telemetry air unit included in Think Robotics Pixhawk Pro 6C Kit",
    ),
    "lidar": ComponentSpec(
        name="Benewake TFmini Plus LiDAR (0.1-12 m, 100 Hz, IP65)",
        mass_kg=0.020,
        source=DataSource.DATASHEET,
        description="Downward laser altimeter for terrain-relative delivery altitude hold",
    ),
    "rtk_gnss_rover": ComponentSpec(
        name="GenX Ublox ZED-F9P RTK GNSS Receiver + Helix Antenna",
        mass_kg=0.074,
        source=DataSource.DATASHEET,
        description="Multi-band L1+L2+L5 RTK receiver (24g) + GENX rover helix antenna (50g, RoboKits India)",
    ),
    "rc_receiver_d1": ComponentSpec(
        name="Skydroid T12 2.4 GHz RC + Digital Video Receiver (Drone 1)",
        mass_kg=0.014,
        source=DataSource.DATASHEET,
        description="Drone 1 safety-pilot RC & camera receiver unit",
    ),
    "rc_receiver_d2": ComponentSpec(
        name="FlySky FS-iA6B 2.4 GHz 6CH RC Receiver (Drone 2)",
        mass_kg=0.0149,
        source=DataSource.DATASHEET,
        description="Drone 2 safety-pilot RC receiver unit",
    ),
    "pdb": ComponentSpec(
        name="SwiftWing PDB-6S (12V & 5V Buck)",
        mass_kg=0.016,
        source=DataSource.DATASHEET,
        description="Power distribution board with 12V & 5V buck rails (Matek FCHUB-6S 184A alternate in Sheet1)",
    ),
    "dcdc_converters": ComponentSpec(
        name="Hobbywing UBEC-10A HV (6V) + Matek BEC12S-PRO (15V)",
        mass_kg=0.040,
        source=DataSource.DATASHEET,
        description="Hobbywing 10A HV UBEC for 5x MG90S servos (35g) + Matek BEC12S-PRO 5A for Jetson (5g)",
    ),
    "jetson_orin_nano": ComponentSpec(
        name="NVIDIA Jetson Orin Nano Super Developer Kit",
        mass_kg=0.176,
        source=DataSource.DATASHEET,
        description="8 GB, 67 TOPS companion computer with onboard Wi-Fi card",
    ),
    "storage": ComponentSpec(
        name="NVMe SSD 256 GB M.2 2280 (Hikvision E3000)",
        mass_kg=0.007,
        source=DataSource.DATASHEET,
        description="256 GB PCIe Gen3 x4 M.2 2280 SSD for OS, models, and mission logging",
    ),
    "camera": ComponentSpec(
        name="Arducam IMX477 HQ IR-Cut Camera, 6mm CS Lens",
        mass_kg=0.053,
        source=DataSource.DATASHEET,
        description="12.3MP 1/2.3-inch Sony IMX477 camera with 6mm CS lens (63 deg HFOV, Robu)",
    ),
    "payload_drop_rack_4slot": ComponentSpec(
        name="5-Slot Drop Rack with 5x MG90S Servos",
        mass_kg=0.247,
        source=DataSource.DATASHEET,
        description="PETG/CF 5-slot rack ribs (0.180kg) + 5x MG90S metal gear servos (13.4g x 5 = 0.067kg)",
    ),
    "payload_drop_rack_5slot": ComponentSpec(
        name="5-Slot Drop Rack with 5x MG90S Servos",
        mass_kg=0.247,
        source=DataSource.DATASHEET,
        description="PETG/CF 5-slot rack ribs (0.180kg) + 5x MG90S metal gear servos (13.4g x 5 = 0.067kg)",
    ),
    "payload_drop_rack_2slot": ComponentSpec(
        name="2-Slot Mechanical Release Rack",
        mass_kg=0.140,
        source=DataSource.ESTIMATE,
        description="Compact 2-bay package release rack with MG90S servos for auxiliary operations",
    ),
    "wiring": ComponentSpec(
        name="10 AWG Silicone Power Harness + Amass XT90-S",
        mass_kg=0.160,
        source=DataSource.DATASHEET,
        description="Amass XT90-S anti-spark connector (10g) + 2x 10 AWG silicone power leads (150g)",
    ),
    "fasteners": ComponentSpec(
        name="M3 Fastener Kits, Nylon Spacers, Nyloc Nuts & Velcro Ties",
        mass_kg=0.173,
        source=DataSource.DATASHEET,
        description="4x M3x15mm sets (112g) + M3x20mm nylon spacers (18g) + M3x30mm bolts (26g) + nyloc nuts (12g) + velcro ties (5g)",
    ),
    "battery": ComponentSpec(
        name="Tattu 22000 mAh 6S 25C LiPo (XT90-S)",
        mass_kg=2.650,
        source=DataSource.DATASHEET,
        description="22.2V nominal (6S), 488.4 Wh, 25C continuous, 200x91x64mm, XT90-S (Revogreen 1.430kg alternate on Sheet1)",
    ),
}


# ============================================================================
# PROPULSION MODEL (Hobbywing X6-SE 280KV + 2270 Propeller Combo on 6S 22.2V)
# ============================================================================
# Hobbywing X6-SE 280KV with integrated 30A/60A FOC ESC and 22x7.0 (2270) folding props.
# Max thrust: 6.00 kgf per axis (24.0 kgf total for 4 motors), recommended load 2.0-2.5 kg/axis.
# Columns: Throttle fraction [0..1], Thrust per motor (kgf), Current per motor (A), Power (W)
MOTOR_TEST_DATA: List[Tuple[float, float, float, float]] = [
    # (throttle, thrust_kgf, current_a, power_w)
    (0.35, 0.735, 1.8, 40.0),
    (0.40, 0.960, 2.7, 59.9),
    (0.50, 1.500, 5.2, 115.4),
    (0.55, 1.815, 6.9, 153.2),
    (0.60, 2.160, 9.0, 199.8),
    (0.65, 2.535, 11.4, 253.1),
    (0.70, 2.940, 14.2, 315.2),
    (0.75, 3.375, 17.5, 388.5),
    (0.80, 3.840, 21.3, 472.9),
    (0.85, 4.335, 25.5, 566.1),
    (0.90, 4.860, 30.2, 670.4),
    (1.00, 6.000, 41.5, 921.3),
]

# Physical propulsion limits per drone (4 motors)
MOTORS_PER_DRONE: int = 4
MAX_THRUST_PER_MOTOR_KGF: float = 6.000  # DATASHEET: 6.0-6.2 kgf per motor
MAX_CURRENT_PER_MOTOR_A: float = 41.5    # SIMULATION_DERIVED (100% full throttle)
MAX_TOTAL_THRUST_KGF: float = MOTORS_PER_DRONE * MAX_THRUST_PER_MOTOR_KGF  # 24.0 kgf (~235.4 N)
MAX_PROPULSION_CURRENT_A: float = MOTORS_PER_DRONE * MAX_CURRENT_PER_MOTOR_A  # 166.0 A
MIN_TW_RATIO_REQUIRED: float = 1.50      # Validation threshold


# ============================================================================
# ELECTRICAL & POWER SYSTEM SPECIFICATIONS
# ============================================================================

@dataclass(frozen=True)
class ElectricalLimits:
    esc_continuous_current_a: float = 30.0   # DATASHEET: Hobbywing X6-SE integrated FOC ESC 30A cont (hover is ~8.2A)
    esc_burst_current_a: float = 60.0        # DATASHEET: Hobbywing X6-SE 60A peak burst (10s)
    pdb_continuous_current_a: float = 184.0  # DATASHEET: Matek FCHUB-6S 184A / SwiftWing PDB-6S high-current bus
    connector_continuous_a: float = 90.0     # DATASHEET: Amass XT90-S 90A cont / 120A peak
    main_wire_10awg_rating_a: float = 140.0  # DATASHEET: 10 AWG silicone <30cm
    motor_wire_16awg_rating_a: float = 35.0  # DATASHEET: 16 AWG silicone chassis
    avionics_power_nominal_w: float = 30.0   # Jetson+SSD+cam (24.5W via Matek BEC12S-PRO) + Pixhawk+RTK+LiDAR+RC (5.0W) + servos (0.5W)
    nominal_voltage_v: float = 22.2          # 6S LiPo nominal voltage (6 x 3.7V)


ELECTRICAL_LIMITS = ElectricalLimits()


# ============================================================================
# BATTERY SPECIFICATIONS (Tattu 22,000 mAh 6S 25C LiPo)
# ============================================================================

@dataclass(frozen=True)
class BatterySpecs:
    nominal_voltage_v: float = 22.2          # DATASHEET: 22.2V (6 x 3.7V)
    max_voltage_v: float = 25.2              # DATASHEET: 25.2V (4.2V/cell)
    cutoff_voltage_v: float = 19.8           # DATASHEET: 19.8V (3.3V/cell under load)
    capacity_mah: float = 22000.0            # DATASHEET: 22,000 mAh
    capacity_ah: float = 22.0                # DATASHEET: 22.0 Ah
    nominal_energy_wh: float = 488.4         # 22.2V * 22.0Ah = 488.4 Wh
    usable_fraction: float = 0.80            # 80% usable energy
    reserve_fraction: float = 0.20           # 20% hard emergency reserve
    usable_energy_wh: float = 390.72         # 0.80 * 488.4 Wh
    reserve_energy_wh: float = 97.68         # 0.20 * 488.4 Wh
    max_continuous_discharge_c: float = 25.0 # DATASHEET: 25C continuous (550 A)
    max_peak_discharge_c: float = 50.0       # DATASHEET: 50C burst
    battery_mass_kg: float = 2.650           # Final Ordered BOM.xlsx Row 27: 2,650 g (2.650 kg)


BATTERY_SPECS = BatterySpecs()


# ============================================================================
# FLEET, PAYLOAD & MISSION CONSTRAINTS
# ============================================================================

FLEET_SIZE: int = 2
TOTAL_PACKAGES: int = 10
PACKAGE_MASS_KG: float = 0.200               # 200 grams each
PAYLOAD_ALLOCATION: Tuple[int, ...] = (5, 5)     # Drone 1 = 5, Drone 2 = 5
TOTAL_PAYLOAD_MASS_KG: float = TOTAL_PACKAGES * PACKAGE_MASS_KG  # 2.000 kg

MAX_FLEET_AUW_KG: float = 25.0               # Maximum combined fleet AUW
MAX_MISSION_TIME_SEC: float = 30 * 60.0      # 30 minutes MAXIMUM mission duration (1800 s)


# ============================================================================
# PRIVATE LOCAL NETWORK SPECIFICATIONS (Offline, Zero Internet)
# ============================================================================

@dataclass(frozen=True)
class NetworkTopology:
    subnet: str = "10.42.0.0/24"
    gcs_ip: str = "10.42.0.1"
    drone_ips: Dict[int, str] = field(
        default_factory=lambda: {
            1: "10.42.0.11",
            2: "10.42.0.12",
            3: "10.42.0.13",
        }
    )
    rfd_frequency_mhz: float = 868.0
    rfd_mode: str = "Point-to-Multipoint TDMA"
    wifi_band: str = "5 GHz 802.11ac/ax Private Local WPA3 LAN"
    internet_required: bool = False
    lte_gsm_5g_required: bool = False
    cloud_required: bool = False


NETWORK_SPECS = NetworkTopology()


# ============================================================================
# HELPER FUNCTIONS TO ACCESS BOM MASSES
# ============================================================================

def get_drone_dry_mass_kg(drone_id: int) -> float:
    """Compute dry mass (including battery, zero payload) for a specific drone."""
    total = 0.0
    for key, item in HARDWARE_BOM.items():
        if key == "payload_drop_rack_5slot":
            continue  # Alias for payload_drop_rack_4slot to avoid double counting
        elif key == "payload_drop_rack_4slot":
            if drone_id in (0, 1):  # Drone 1 and Drone 2 carry 5-slot racks
                total += item.mass_kg
        elif key == "payload_drop_rack_2slot":
            if drone_id == 2:       # Drone 3 carries 2-slot rack
                total += item.mass_kg
        elif key == "rc_receiver_d1":
            if drone_id != 1:
                total += item.mass_kg
        elif key == "rc_receiver_d2":
            if drone_id == 1:
                total += item.mass_kg
        else:
            total += item.mass_kg
    return round(total, 4)


def get_drone_initial_auw_kg(drone_id: int) -> float:
    """Compute initial AUW with all designated packages onboard."""
    dry_mass = get_drone_dry_mass_kg(drone_id)
    packages_count = PAYLOAD_ALLOCATION[drone_id]
    payload_mass = packages_count * PACKAGE_MASS_KG
    return round(dry_mass + payload_mass, 4)


def get_fleet_initial_auw_kg() -> float:
    """Compute total combined fleet AUW across all drones."""
    return sum(get_drone_initial_auw_kg(i) for i in range(FLEET_SIZE))
