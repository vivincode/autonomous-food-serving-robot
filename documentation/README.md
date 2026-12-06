# Food-Serving Robot (ESP32-S3) Documentation

This directory holds the hardware, software, calibration, protocol, logging, and testing documentation for the ESP-32-S3-N16R8 autonomous food-serving robot prototype.

## Index
- [hardware_list.md](hardware_list.md) — Hardware inventory, verification status, and missing parts
- [power_architecture.md](power_architecture.md) — Motor rail, logic rail, grounding, and E-stop wiring rules
- [pin_mapping.md](pin_mapping.md) — ESP-32-S3-N16R8 GPIO assignments and verification notes
- [calibration.md](calibration.md) — Physical measurement and sensor calibration procedures
- [tray_item_detection.md](tray_item_detection.md) — MH IR tray sensor principle, wiring, logic, limitations, and return-home workflow
- [protocol.md](protocol.md) — WebSocket JSON messages and command schemas
- [log_format.md](log_format.md) — JSONL log stream format and `ir_tray` specification
- [testing.md](testing.md) — Host unit test and hardware verification procedures
- [troubleshooting.md](troubleshooting.md) — Common faults and diagnostics
- [laptop_network_setup.md](laptop_network_setup.md) — Windows 11 USB-tether + robot WiFi dual-routing guide

## Project Status
- **Phase 1 (Environment & Structure):** Skeleton initialized (`NEEDS HARDWARE` verification items remain).
