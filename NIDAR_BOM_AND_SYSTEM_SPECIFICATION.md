# NIDAR RescueSwarm — Master Bill of Materials (BOM) & System Specification

**Official Competition & Final Ordered Procurement Document (Synced from `Final Ordered BOM.xlsx`)**

- **Project:** NIDAR Autonomous Multi-UAV Search & Rescue Swarm
- **Airframe Architecture:** Custom CNC-Cut 3K Carbon Fiber Quadcopter with Z25 CNC Folding Arms (980 mm Wheelbase, 22-Inch Props)
- **Airframe Plates & Tubes:** 3 mm CF cross-beam/payload deck (480×480 mm, 110 mm arms) + sensor boom (52×165 mm), 2 mm CF octagon plates (240×240 mm) & battery tray (220×110 mm), 4× 25×21×500 mm CF arm tubes + Z25 folding joints, 16×14 mm CF landing gear (780 mm track)
- **Fleet Configuration:** 2-Drone Autonomous Coordinated Search & Precision Humanitarian Delivery Swarm
- **Payload Delivery Architecture:** 5-Slot Underslung Quick-Release Drop Rack with 5× MG90S Metal Gear Servos
- **Payload Provision:** 10× 200 g cylindrical humanitarian aid kits (5 per drone, organizer-supplied on-site at ₹0 procurement cost)
- **Navigation & Altitude Sensors:** GenX Ublox ZED-F9P Multi-Band L1+L2+L5 RTK GNSS Receiver + GENX Rover Helix Antenna + Ground CORS Survey Base Station + **Benewake TFmini Plus LiDAR** (0.1–12 m, 100 Hz, IP65)
- **Propulsion System:** 4× Hobbywing X6-SE 280KV Motor & 22×7.0 (2270) Folding Propeller Combo with Integrated 30A/60A FOC ESC (24.0 kgf peak thrust per drone)
- **Energy Storage (Ordered Primary):** Tattu 22,000 mAh 6S 25C LiPo (22.2 V, 488.4 Wh nominal, 390.72 Wh usable / 97.68 Wh 20% reserve, 2,650 g) *(Note: Revogreen 22.8 V 22,000 mAh Solid-State 1,430 g pack is noted in `Sheet1`/Col J as a lightweight alternate)*
- **AI Compute & Vision:** NVIDIA Jetson Orin Nano Super Dev Kit (8 GB, 67 TOPS, onboard Wi-Fi) + 256 GB NVMe M.2 2280 SSD (Hikvision E3000) + **Arducam IMX477 HQ IR-Cut 12.3MP Camera (6 mm CS Lens, 63° HFOV)**
- **Safety Pilot RC & Mesh Network:** Skydroid T12 2.4 GHz (Drone 1) + FlySky FS-i6 2.4 GHz (Drone 2) + ALFA AWUS036ACM 802.11s mesh node (ground + spare)
- **Reconciled Aircraft Mass (`simulation/hardware/config.py`):**
  - Single Drone Dry Mass: **7,147.9 g (7.148 kg)** (Drone 1) / **7,148.8 g (7.149 kg)** (Drone 2)
  - Single Drone Loaded AUW (incl. 5 × 200 g kits): **8,147.9 g (8.148 kg)** (Drone 1) / **8,148.8 g (8.149 kg)** (Drone 2)
  - 2-Drone Fleet Loaded AUW: **16.297 kg** — strictly within the 25.0 kg competition limit (34.8% margin)
  - *(Note: Raw `Final Ordered BOM.xlsx` sheet sum is **7,809.8 g** dry / **8,809.8 g** loaded because Row 8 counts the full 987 g Anycubic PETG spool rather than ~340 g printed parts and sums both RC receivers.)*
- **Thrust-to-Weight Ratio:** **2.95:1 (Loaded AUW)** / **3.36:1 (Dry Mass)**
- **Total Procurement Cost (`Final Ordered BOM.xlsx`):** **₹608,077**

---

## Final Ordered Bill of Materials Schedule

| Item # | Equipment Name | Description | Qty | Unit Cost (₹) | Total Cost (₹) | Unit Wt (g) | Wt on Drone (g) | Link |
| :---: | :--- | :--- | :---: | :---: | :---: | :---: | :---: | :--- |
| | **A. Frame & structure** | | | | | | | |
| 1 | 3K Twill CF Sheet 3 mm | 3K twill CF sheet 3 mm - payload deck / cross-beam 480x480 (110 mm arms) + sensor boom 52x165 (one sheet per drone) | 2 | ₹15,000 | ₹30,000 | 498.0 | 498.0 | [Link](https://thinkrobotics.com/products/high-quality-3k-twill-roll-wrapped-carbon-fibre-plate-sheet?variant=44430259093821) |
| — | Carbon fibre sheet 500x500x2 mm | 3K CF sheet 2 mm - top plate 240x240 octagon + middle plate 240x240 octagon + battery tray 220x110 (one sheet per drone) | 2 | ₹11,119 | ₹22,238 | 335.0 | 335.0 | — |
| 2 | Carbon fibre tube 25x21x500 mm | Pro-Range glossy 3K roll-wrapped CF tube | 8 | ₹1,517 | ₹12,136 | 95.7 | 382.8 | [Link](https://robu.in/product/prorange-25mmod21mmid500mml-glossy-carbon-fiber-hollow-tube-3k-roll-wrapped/) |
| 3 | Z25 CNC folding arm joint | Aluminium tube joint for 25 mm tube | 8 | ₹1,539 | ₹12,312 | 85.0 | 340.0 | [Link](https://robu.in/product/z25-aluminum-folding-arm-tube-joint/) |
| 4 | Carbon fibre tube 16x14x1000 mm | 3K roll-wrapped CF tube 4 struts 318 mm + 2 skids 620 mm, 780 mm | 6 | ₹1,259 | ₹7,554 | 59.2 | 177.6 | [Link](https://robu.in/product/3k-roll-wrapped-carbon-fibre-tube-hollow-16mmod-14mmid-1000mml/) |
| 5 | PETG filament 1 kg | Anycubic PETG 1.75 mm, black | 2 | ₹949 | ₹1,898 | 987.0 | 987.0 | [Link](https://robocraze.com/products/anycubic-petg-black-1kg-1-75mm-petg-3d-printer-filament) |
| 6 | Anti-vibration damper balls set | Glass-fibre anti-vibration plate with damper balls | 2 | ₹153 | ₹306 | 24.0 | 24.0 | [Link](https://robu.in/product/glass-fiber-flight-controller-anti-vibration-set-shock-absorber-apmkkmwc/) |
| 7 | Fastener kit | EasyMech M3 x 15 mm bolt + nut + washer set, 20 pcs (buy 4 sets per drone; add M3x10/M3x25 as needed) | 8 | ₹78 | ₹624 | 28.0 | 112.0 | [Link](https://robu.in/product/easymech-m3-x-15mm-chhd-bolt-nut-and-washer-set-20-pcs/) |
| 8 | Battery strap 40 cm (pack of 8) | EFT 20 x 400 mm hook-and-loop strap, 8 pcs (2 per drone + 4 spare) | 1 | ₹474 | ₹474 | — | — | [Link](https://zbotic.in/product/eft-battery-strap-240-8pcs-compatible-with-all-drone-frames/) |
| | **Subtotal — A. Frame & structure** | | | | **₹87,542** | | **2856.4** | |
| | **B. Propulsion** | | | | | | | |
| 9 | HobBywing X6-SE Integrated Propulsion System | 280KV, MFP 22x7.0 props | 8 | ₹10,727 | ₹85,816 | 373.0 | 1492.0 | [Link](https://zbotic.in/product/hobbywing-x6-se-280kv-motor-and-2270-propeller-combo-kits-ccw/) |
| | **Subtotal — B. Propulsion** | | | | **₹85,816** | | **1492.0** | |
| | **C. Flight control & navigation** | | | | | | | |
| 10 | Think Robotics Pixhawk Pro 6C Kit | Telementary package m9n gps , V6 433 mHz, 100m | 2 | ₹37,700 | ₹75,400 | 108.5 | 108.5 | [Link](https://thinkrobotics.com/products/pixhawk-kit-online) |
| 11 | Benewake TFmini Plus LiDAR | 0.1-12 m, 100 Hz, IP65 | 2 | ₹5,326 | ₹10,652 | 20.0 | 20.0 | [Link](https://robu.in/product/tfmini-plus-lidar-distance-sensor-for-drones-uav-uas-robots-12m/) |
| 12 | GenX Ublox ZED-F9P RTK GNSS receiver Rover/Base module | best drop accuracy, also have the drone centre itself over the detected person | 3 | ₹15,688 | ₹47,064 | 24.0 | 24.0 | [Link](https://robokits.co.in/multirotor-spare-parts/genx-uav-product/genx-ublox-zed-f9p-rtk-gnss-receiver-rover-base-module) |
| 13 | RTK GPS Base Station Survey Grade CORS High Precision Industrial L1+L2+L5 Antenna | RTK GPS Base Station Survey Grade CORS High Precision Industrial L1+L2+L5 Antenna | 1 | ₹7,194 | ₹7,194 | — | — | [Link](https://robokits.co.in/multirotor-spare-parts/gps-sensors/rtk-gps-base-station-survey-grade-cors-high-precision-industrial-l1-l2-l5-antenna) |
| 14 | GENX RTK GPS Rover GNSS High Gain Multi band L1+L2+L5 Helix Antenna | mounted on the GPS mast above the canopy. It’s light and receives well when the drone tilts | 2 | ₹2,139 | ₹4,278 | 50.0 | 50.0 | [Link](https://robokits.co.in/multirotor-spare-parts/gps-sensors/rtk-gps-rover-gnss-multi-band-l1-l2-l5-helix-antenna) |
| | **Subtotal — C. Flight control & navigation** | | | | **₹144,588** | | **202.5** | |
| | **D. Power system** | | | | | | | |
| 15 | Tattu 22000 mAh 6S 25C LiPo | 22.2 V, 488 Wh, XT90-S, 200 x 91 x 64 mm, ~2.49 kg | 2 | ₹21,206 | ₹42,412 | 2650.0 | 2650.0 | [Link](https://zbotic.in/product/tattu-22000mah-25c-22-2v-6s1p-xt90-s/) |
| 16 | SwiftWing PDB-6S | Power Distribution Board with 12V &amp; 5V Buck | 2 | ₹1,900 | ₹3,800 | 16.0 | 16.0 | [Link](https://zbotic.in/product/swiftwing-pdb-6s-power-distribution-board-with-12v-5v-buck/) |
| 17 | Hobbywing UBEC- 10A HV | 6.0 V, for the 5 MG90S | 2 | ₹3,409 | ₹6,818 | 35.0 | 35.0 | [Link](https://www.technobotix.in/products/hobbywing-ubec-10a-hv/1781252000014129141) |
| 18 | Matek BEC12S-PRO | 5 A continuous, set to 15 V | 2 | ₹3,431 | ₹6,862 | 5.0 | 5.0 | [Link](https://robu.in/product/rts-mateksys-12s-pro-bec-9-55v-to-5v-8v-12v-5a/) |
| 19 | Amass XT90-S anti-spark connector | XT90S female/male | 2 | ₹159 | ₹318 | 10.0 | 10.0 | [Link](https://robu.in/product/xt90-s-anti-spark-connector-with-housing-female/) |
| 20 | 10 AWG silicone wire (red / black) | High-flex silicone wire | 4 | ₹116 | ₹464 | 75.0 | 150.0 | [Link](https://robu.in/product/10awg-high-voltage-silicone-wire-3000v-red/) |
| | **Subtotal — D. Power system** | | | | **₹60,674** | | **2866.0** | |
| | **E. AI search & video (both drones)** | | | | | | | |
| 21 | NVIDIA Jetson Orin Nano Super Developer Kit | 8 GB, 67 TOPS, Wi-Fi card included | 2 | ₹54,999 | ₹109,998 | 176.0 | 176.0 | [Link](https://varietyinfotech.com/product/nvidia-jetson-orin-nano-super-developer-kit/) |
| 22 | NVMe SSD 256 GB M.2 2280 | Hikvision E3000 256 GB NVMe M.2 2280 (PCIe Gen3 x4) | 2 | ₹4,829 | ₹9,658 | 7.0 | 7.0 | [Link](https://www.amazon.in/dp/B09ML2YBRF) |
| 23 | Arducam High Quality IR-CUT Camera for Jetson, 12.3MP 1/2.3" IMX477, with 6mm CS lens | Survivor search camera feeding /nidar/camera/image_raw | 2 | ₹8,359 | ₹16,718 | 53.0 | 53.0 | [Link](https://robu.in/product/arducam-high-quality-ir-cut-camera-for-jetson-nano-xavier-nx-12-3mp-1-2-3-inch-imx477-hq-camera-module-with-6mm-cs-lens/) |
| | **Subtotal — E. AI search & video (both drones)** | | | | **₹136,374** | | **236.0** | |
| | **G. Payload release (kit drop)** | | | | | | | |
| 24 | MG90S metal gear | 2.2 kg-cm at 6 V | 10 | ₹269 | ₹2,690 | 13.4 | 67.0 | [Link](https://robu.in/product/mg90s-9g-servo-metal-gear/) |
| | **Subtotal — G. Payload release (kit drop)** | | | | **₹2,690** | | **67.0** | |
| | **H. Ground control station** | | | | | | | |
| 25 | 9 ft (2.7 m) heavy-duty light stand mast | Boosty heavy-duty 9 ft light stand | 1 | ₹762 | ₹762 | — | — | [Link](https://www.amazon.in/Boosty-Light-Stans-Stand/dp/B08G1JYDZ6) |
| | **Subtotal — H. Ground control station** | | | | **₹762** | | **** | |
| | **H2. Private mesh network (drone-to-drone + GCS)** | | | | | | | |
| 26 | SKYDROID T12 2.4GHz 12CH Remote Control With Camera | Safety-pilot controller for Drone 1 during testing  with camera feed | 1 | ₹21,330 | ₹21,330 | 14.0 | 14.0 | [Link](https://robocraze.com/products/skydroid-t12-2-4ghz-12ch-remote-control-with-camera?_pos=1&_psq=skydroid+t&_psid=239720dbb&_ss=e) |
| 27 | FlySky FS-i6 2.4GHz 6 Channel RC Transmitter With FS-iA6B receiver | Safety-pilot controller for Drone 2 during two-drone tests. | 1 | ₹5,694 | ₹5,694 | 14.9 | 14.9 | [Link](https://robocraze.com/products/flysky-fsi6-2-4ghz-6-channel-rc-transmitter) |
| 28 | ALFA AWUS036ACM (ground mesh node) | Same adapter as the drones | 1 | ₹10,341 | ₹10,341 | — | — | [Link](https://www.amazon.in/Long-Range-Dual-Band-Adapter-External-Antennas/dp/B08BJS8FXD) |
| 29 | Storite 5 m active USB 3.0 extension | USB 3.0 repeater cable | 1 | ₹1,609 | ₹1,609 | — | — | [Link](https://www.amazon.in/Storite-Active-USB-Extension-Cable/dp/B0BVBJVVF6) |
| 30 | Spare ALFA AWUS036ACM | Mesh spare (drop or failure on a drone) | 1 | ₹10,341 | ₹10,341 | — | — | [Link](https://www.amazon.in/Long-Range-Dual-Band-Adapter-External-Antennas/dp/B08BJS8FXD) |
| | **Subtotal — H2. Private mesh network (drone-to-drone + GCS)** | | | | **₹49,315** | | **28.9** | |
| | **I. Charging & battery safety** | | | | | | | |
| 31 | SkyRC PC1080 Neo dual-channel charger (AC mains) | 1080 W, 2 x 540 W, 1-20 A per channel, 6S LiPo/LiHV, 100-240 V AC built-in supply | 1 | ₹19,399 | ₹19,399 | — | — | [Link](https://zbotic.in/product/skyrc-pc1080-neo-1080w-dual-channel-balance-battery-charger/) |
| 32 | LiPo fire-resistant bag (large) | 26x18x13 cm | 3 | ₹859 | ₹2,577 | — | — | [Link](https://robu.in/product/large-space-fire-and-water-resistant-lipo-battery-bag/) |
| 33 | BX100 LiPo voltage checker | 1-8S with alarm | 2 | ₹209 | ₹418 | — | — | [Link](https://robu.in/product/bx100-1-8s-lipo-battery-voltage-tester-low-voltage-buzzer-alarm-battery-voltage-checker-with-dual-speakers/) |
| | **Subtotal — I. Charging & battery safety** | | | | **₹22,394** | | **** | |
| | **K. Spares** | | | | | | | |
| 34 | Spare Tattu Plus 22000 mAh 6S | Same as D1 | 1 | ₹21,206 | ₹21,206 | — | — | [Link](https://zbotic.in/product/tattu-22000mah-25c-22-2v-6s1p-xt90-s/) |
| 35 | Spare Propulsion kit | HobBywing X6-SE Integrated Propulsion System | 1 | ₹9,646 | ₹9,646 | — | — | [Link](https://zbotic.in/product/hobbywing-x6-se-280kv-motor-and-2270-propeller-combo-kits-cw/) |
| | **Subtotal — K. Spares** | | | | **₹30,852** | | **** | |
| | **L. Tools & services** | | | | | | | |
| 36 | CNC / waterjet cutting of CF plates | Per drone set, from project DXF/STL | 2 | ₹2,500 | ₹5,000 | — | — | — |
| 37 | Hex driver set + JST/XT crimp tool | Taparia KM9V Allen key set 1.5-10 mm 239 rupees + 1800-pc crimp terminal kit with pliers 1,559 rupees | 1 | ₹1,798 | ₹1,798 | — | — | [Link](https://robu.in/product/taparia-km9v-allen-key-set-1-5-10mm/) |
| 38 | Heat gun | Stanley SXH1800-IN 1800 W 2-speed | 1 | ₹1,999 | ₹1,999 | — | — | [Link](https://robu.in/product/stanley-sxh1800-in-1800w-2-speed-corded-heat-gun-with-dual-adjustable-temperature-modes-ergonomic-handle/) |
| 39 | Nylon hex spacer M3 x 20 mm, male-female, 10 pcs | M3 x 20 mm nylon standoffs | 2 | ₹79 | ₹158 | 18.0 | 18.0 | [Link](https://robu.in/product/m320mm-male-to-female-nylon-hex-spacer-10pcs/) |
| 40 | M3 x 30 mm socket bolt + nut set, 12 pcs | EasyMech M3 x 30 mm | 2 | ₹179 | ₹358 | 26.0 | 26.0 | [Link](https://robu.in/product/easymech-set-m3-x-30mm-socket-head-cap-allen-bolt-nut-12-pcs/) |
| 41 | M3 x 16 mm SS socket bolt, 25 pcs | EasyMech SS304 M3 x 16 mm | 2 | ₹70 | ₹140 | — | — | [Link](https://robu.in/product/easymech-ss304-m3-x-16-mm-socket-head-cap-allen-bolt-25-pcs/) |
| 42 | M3 nylon-insert (nyloc) nut, 25 pcs | EasyMech M3 MS nyloc nut | 2 | ₹78 | ₹156 | 12.0 | 12.0 | [Link](https://robu.in/product/easymech-set-m3-ms-nyloc-nut-25pcs/) |
| 43 | Dupont jumper wires female-female 20 cm, 40 pcs | ACEBOTT 40-pin F-F | 2 | ₹175 | ₹350 | — | — | [Link](https://robu.in/product/acebott-20cm-dupont-wire-40pin-female-to-female/) |
| 44 | Nylon cable ties 200 mm, 100 pcs | White nylon zip ties | 1 | ₹72 | ₹72 | — | — | [Link](https://robu.in/product/nylon-cable-zip-ties-200-mm-white-100pcs/) |
| 45 | Reusable reverse-velcro ties 20 x 220 mm | Silicone reusable ties | 2 | ₹99 | ₹198 | 5.0 | 5.0 | [Link](https://robu.in/product/20220mm-reverse-velcro-zip-ties-with-silicone/) |
| 46 | Double-sided heavy-duty tape 20 mm x 3 m | AmiciTools weatherproof tape | 1 | ₹499 | ₹499 | — | — | [Link](https://robu.in/product/amicitools-double-sided-transparent-adhesive-tape-heavy-duty-glue-weatherproof-20mm-x-3mtr/) |
| 47 | Solder wire 0.8 mm, 50 g | Lead-based 0.8 mm | 1 | ₹289 | ₹289 | — | — | [Link](https://robu.in/product/solder-wire-0-8mm50g/) |
| 48 | USB Type-C cable 1 m | ACEBOTT-style white Type-C cable | 1 | ₹51 | ₹51 | — | — | [Link](https://robu.in/product/white-type-c-cable-1m-for-arduino-nano-v3-0/) |
| 49 | Measuring tape 5 m | Stanley STHT36127-812 | 1 | ₹179 | ₹179 | — | — | [Link](https://robu.in/product/stanley-5m-measuring-tape/) |
| 50 | Jetson 19 V DC barrel plug lead | Cut the plug off the AC adapter that comes in the Jetson kit | 2 | ₹0 | ₹0 | — | — | — |
| 51 | Wire stripper + cutter 130 mm | Stanley 130 mm wire stripper / cutter | 1 | ₹369 | ₹369 | — | — | [Link](https://robu.in/product/stanley-wire-stripper-cutter-130mm/) |
| 52 | Needle-nose pliers, long mini | Taparia 1408 long needle-nose mini plier | 1 | ₹190 | ₹190 | — | — | [Link](https://robu.in/product/taparia-1408-long-needle-nose-mini-plier-silver-brown/) |
| 53 | Soldering flux paste 10 g | Noel flux paste | 1 | ₹20 | ₹20 | — | — | [Link](https://robu.in/product/noel-flux-soldering-paste-10g/) |
| | **Subtotal — L. Tools & services** | | | | **₹11,826** | | **61.0** | |
| | **Total price ** | | | | **₹608,077** | | **** | |
| | **Total weight per drone (without payload)** | | | | **** | | **7809.8** | |
| | **Total weight per drone with 5 x 200 g kits** | | | | **** | | **8905.6** | |
| | **Total weight, 2 drones (without payload)** | | | | **** | | **15811.2** | |
