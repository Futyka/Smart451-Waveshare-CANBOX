# Hardware and pin assignments

The imported firmware targets a Waveshare ESP32-S3 board with a CAN transceiver. The exact product SKU and connector pinout have not been verified in this repository. GPIO numbers below are firmware settings, not connector pin numbers.

| Interface | Firmware setting |
| --- | --- |
| CAN controller TX | GPIO15 |
| CAN controller RX | GPIO16 |
| CAN bit rate | 500 kbit/s |
| Head-unit UART TX | GPIO1 |
| Head-unit UART RX | GPIO2 |
| Head-unit UART | 38400 baud, 8 data bits, no parity, 1 stop bit |
| USB serial debug | 115200 baud |

CAN H/L must connect through the correct CAN transceiver, never directly to MCU GPIOs. Confirm the vehicle's bus and connector using vehicle-specific wiring information. Do not add termination to an already terminated vehicle bus. Verify grounding and use suitable protected automotive power regulation, fusing and transient protection; never feed 12 V into a logic or USB pin.

For UART, confirm logic voltage, direction, signal ground and whether level shifting is needed. Cross TX/RX only after identifying the head-unit connector. Do not assume a CANBOX port uses 3.3 V TTL, 5 V TTL, RS-232 or any other interface without measurement. A Pioneer decoder with discrete reverse/illumination lines is a different interface from the Raise serial link.

The original project leaves reverse and illumination on the existing Pioneer interface. No official head-unit or vehicle connector diagram is provided here. Bench-test first.
