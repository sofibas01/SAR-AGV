# SAR AGV – Hardware (L2: electronics, power and PCB)

Two-layer PCB shield for the ESP32-S3-DevKitC-1 (N16R8) that powers and connects every subsystem of the SAR AGV: battery input with E-Stop and 5 A fuse, 6.0 V servo rail (XL4016), 5.0 V / 3.3 V logic rail (MP1584 + AMS1117), MDD3A motor driver, wheel encoders, six servo headers and the ToF sensor connectors. See Section 3 of the final report for the full description.

| Folder | Contents |
| --- | --- |
| `kicad/` | KiCad 9 project: schematic (`.kicad_sch`), PCB layout (`.kicad_pcb`) and project file (`.kicad_pro`) |
| `schematic/` | Schematic exported to PDF |
| `gerbers/` | Gerber and drill files (ZIP) for fabrication, exported 2026-11-05 |
| `3d/` | 3D model of the assembled board (STEP) |
| `power/` | Power budget and battery endurance workbook (estimate per subsystem and the 20-minute endurance test) |
| `fabrication/` | Fabrication invoice from JLCPCB (personal data removed) |

## Board summary

- 2 layers: signals and power on top copper, continuous ground plane on bottom copper.
- Power path: 3S LiPo (XT60, J1) → E-Stop (J2) → 5 A fast-blow fuse (F1) → servo rail and logic rail; motors run directly from the protected battery bus.
- Test points: TP1 battery, TP2 servo rail (6.0 V), TP3 5 V, TP4 3.3 V, TP5 GND.
- Voltage sensing: battery on GPIO1 (100 kΩ / 22 kΩ), servo rail on GPIO2 (10 kΩ / 6.8 kΩ).

## Known issue (rev 1.0)

The silkscreen of the XT60 footprint is reversed: the connector must be soldered rotated 180° (positive terminal on pad 1). Check the polarity with a multimeter before the first power-up. To be fixed in the next revision.

## Fabrication

Ordered from JLCPCB on 2026-11-09 (invoice 14038322A2026110608068896): 5 two-layer bare PCBs made from `gerbers/sar_agv_pcb_gerbers_2026-11-05.zip` (file name on the order: `grb_robotica (2)`).

| Item | Cost (USD) |
| --- | --- |
| 5 × 2-layer PCB (USD 1.82 each) | 9.10 |
| Shipping (FedEx International Packet) | 32.44 |
| Shipping discount | −10.00 |
| **Total** | **31.54** |

To reorder, upload the Gerber ZIP directly to the JLCPCB quote page.
