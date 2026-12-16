# NIDAR RescueSwarm - Judge Demo Summary

*Synced with [`Final Ordered BOM.xlsx`](../Final%20Ordered%20BOM.xlsx) (`simulation/hardware/config.py`).*

**PROJECT:** NIDAR RescueSwarm  
**ARCHITECTURE:** 2 drones, 5+5 packages (`10 × 0.200 kg = 2.000 kg`)  
**MISSION:** takeoff -> transit -> search -> detect -> approach -> descend -> release -> ascend -> RTL -> land  
**TARGET WIND TOLERANCE:** 5 m/s continuous crosswind  

**KEY NUMBERS (FINAL ORDERED BOM):**
- **Airframe:** Custom CNC-cut 3K carbon fiber frame with Z25 folding arms (`980 mm` diagonal wheelbase)
- **Propulsion:** 4× Hobbywing X6-SE 280KV + 22×7.0 (2270) folding props (`24.0 kgf` peak thrust / drone, `134 mm` prop-tip clearance)
- **Landing Gear:** 16×14 mm CF tubes, `780 mm` landing track width
- **Mass (Reconciled On-Drone):** `7.148 kg` dry / `8.148 kg` loaded per drone (`16.297 kg` fleet AUW ≤ `25.0 kg` limit)
- **Mass (Raw Spreadsheet w/ Full 987 g PETG Spool):** `7.810 kg` dry / `8.810 kg` loaded per drone (`17.620 kg` fleet AUW)
- **Thrust-to-Weight Ratio:** `2.95:1` loaded / `3.36:1` dry
- **Battery:** Tattu 22,000 mAh 6S 25C LiPo (`22.2 V`, `488.4 Wh` nominal, `390.72 Wh` usable, `97.68 Wh` 20% hard reserve; Revogreen 1,430 g solid-state noted as lightweight alternate)
- **Vision & Sensors:** NVIDIA Jetson Orin Nano Super + Arducam IMX477 12.3MP (`63°` HFOV) + Benewake TFmini Plus LiDAR (`0.1–12 m`, 100 Hz) + GenX ZED-F9P RTK GNSS
- **Procurement Cost:** ₹608,077 (`Final Ordered BOM.xlsx`)

**PAYLOAD RELEASE MECHANISM:**
Each drone carries a 5-slot underslung carbon/PETG drop rack driven by 5× MG90S metal-gear servos (one dedicated servo latch per 200 g relief canister). In Gazebo SITL, each slot is coupled via a `DetachableJoint` plugin that physically detaches the 0.200 kg canister on command while the rack and servos remain onboard.
