# Hardware and pin assignments

The imported firmware targets the **Waveshare ESP32-S3-RS485-CAN** module shown in the project owner's reference screenshots. The manufacturer documents the onboard-antenna version as SKU 32154 and the external-antenna version as SKU 34781. The specific SKU and physical board revision installed in the vehicle have not been independently verified. GPIO numbers below are firmware settings, not connector pin numbers.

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

## Manufacturer hardware reference

**Module and external terminals**

![Waveshare ESP32-S3-RS485-CAN enclosure and terminal identification](https://docs.waveshare.com/assets/images/ESP32-S3-RS485-CAN-details-17-71d142600aa395b69d0d87cebbf7e2c1.webp)

**Internal GPIO header and pin assignments**

![Waveshare ESP32-S3-RS485-CAN GPIO pinout](https://docs.waveshare.com/assets/images/ESP32-S3-RS485-CAN-details-15-fe6da0d67c80c836de0d45629b84dea6.webp)

| Hardware connection | Manufacturer designation |
| --- | --- |
| DC input | 7–36 V DC, VCC and GND |
| CAN terminals | H and L |
| CAN controller | GPIO15 TX, GPIO16 RX |
| SH1.0 connector | GND, 3V3, GPIO2, GPIO1 |
| RS485 terminals | A+ and B− |
| RS485 controller | GPIO17 TX, GPIO18 RX, GPIO21 enable |
| Internal serial header | GPIO43 TXD, GPIO44 RXD |
| USB-C | Power, programming and communication |

The firmware uses GPIO1 and GPIO2 for the head-unit UART, rather than the separate GPIO43/44 header or the RS485 interface. The manufacturer lists the CAN termination resistor as disconnected by default; verify the jumper on the physical unit. The DC input rating alone does not establish automotive transient qualification.

Images are linked directly from Waveshare's documentation rather than copied into the repository; the project does not claim ownership of them.

Sources: [Official Waveshare hardware documentation](https://docs.waveshare.com/ESP32-S3-RS485-CAN), [product photographs and specifications](https://www.waveshare.com/ESP32-S3-RS485-CAN.htm).
