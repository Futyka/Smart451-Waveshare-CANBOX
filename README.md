# Smart451 Waveshare CANBOX

Open-source experimental CAN-to-UART bridge for the Smart Fortwo 451 and Waveshare ESP32-S3, developed to integrate vehicle information with compatible Android head units without replacing the vehicle's original CAN network.

**Development status: experimental / vehicle-specific.** Initial target: Smart Fortwo 451 0.8 CDI (2010). Head-unit testing focuses on Ainavi H6 and selected Raise-compatible profiles. This is not an OEM CAN database, universal plug-and-play decoder, or safety-certified product.

## What is available

- Passive 500 kbit/s CAN reception using ESP32 TWAI.
- Raise-style UART output at 38400 baud, 8N1; separate configuration for selected message groups.
- Live browser monitor, CAN snapshot logging, phone GPS speed (where supported by the browser), CSV export and calibration controls.
- Experimental vehicle signals: engine RPM, road speed, fuel level and rate, temperatures, voltage, odometer, steering angle, gears, doors, lights, indicators, brake and seatbelt.
- Research sketches for signal calibration and isolated head-unit bench testing.

## Repository layout

| Path | Purpose |
| --- | --- |
| [firmware/](firmware/) | Main bridge, historical Final v1.1 source |
| [test-tools/](test-tools/) | Four independent Arduino laboratory sketches |
| [docs/](docs/) | Technical reference, known limitations and validation plan |
| [can-database/](can-database/) | Machine-readable provisional signal register |
| [protocols/](protocols/) | UART framing and command research |
| [hardware/](hardware/) | Pin assignments and installation precautions |
| [logs/](logs/) | Empty results template and capture guidelines |

## Getting started

1. Read [hardware notes](hardware/README.md) and [safety notes](docs/SAFETY.md). Identify the exact Waveshare ESP32-S3 board and CAN transceiver before wiring anything.
2. Install Arduino IDE and the Espressif ESP32 Arduino board package. Select the board and flash/PSRAM configuration matching your actual module. The source uses the ESP32 core's WiFi, WebServer, Preferences, FreeRTOS and TWAI APIs; no third-party Arduino libraries are specified.
3. Open [Smart451_CANBOX_Final_v1_1.ino](firmware/Smart451_CANBOX_Final_v1_1/Smart451_CANBOX_Final_v1_1.ino) as an independent sketch. Verify compilation for your board and check the default AP credentials in source; change them to unique credentials before deployment. No toolchain version or successful build is asserted for this import.
4. Start on an isolated bench. Do not connect to the vehicle or head unit until the electrical interface has been checked. The bridge starts UART automatically with default flags; use STOP UART before experimenting.
5. Connect to the device Wi-Fi AP and open its IP address printed in the serial monitor (115200 baud). Inspect raw CAN frames and configuration. The original firmware web interfaces still contain Romanian labels; repository documentation is English.
6. Follow [the validation plan](docs/VALIDATION.md). Do not treat unverified display values or transmitted fields as calibrated or safe.

The main bridge is CAN listen-only and does not issue OBD requests. The separate CAN Values Lab includes explicitly armed diagnostic transmission; it is **not** strictly passive when that feature is used. Use that sketch only in a controlled stationary/bench environment. The UART bench tester is for an isolated head unit only.

## Documentation

- [CAN technical reference](docs/CAN_REFERENCE.md)
- [Raise UART protocol](protocols/RAISE_UART.md)
- [Signal register CSV](can-database/signals.csv)
- [Known issues and roadmap](docs/ROADMAP.md)
- [Contributing](CONTRIBUTING.md)

Community contributions are welcome, especially timestamped raw captures and independently measured reference values from other 451 variants. Do not publish VINs, personal routes, credentials or proprietary dumps. Please distinguish observed behavior from inferred mapping.

MIT license for project-owned material; see [LICENSE](LICENSE). Third-party sources are linked for attribution, not redistributed or relicensed. Smart, Waveshare, Ainavi and Raise are referenced for compatibility only; this is an independent community project.
