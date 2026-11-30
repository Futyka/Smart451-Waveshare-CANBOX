# Validation plan

Use a CANable adapter in listen-only mode at 500 kbit/s. Preserve timestamp, ID, DLC, raw payload and capture settings. Use a passenger to operate equipment during any necessary legal road test. Do not transmit test CAN frames onto a vehicle network.

| Test | What to capture | Acceptance |
| --- | --- | --- |
| T01 | 0x608 D0/D1 cold and warm engine | Compare coolant and intake with independent diagnostic readings |
| T02 | 0x210 D2 over pedal travel, stationary | Check range, scale, invalid values |
| T03 | 0x212 D2/D3 stopped, idle, steady RPM | Compare with independent RPM |
| T04 | 0x328 and 0x23A raw words, GPS/OBD reference at several steady speeds | Determine ID, endian, factor, offset and error; no one-point calibration claim |
| T05 | 0x418 N/R/auto/manual gears | Capture each raw code and distinguish actual gear from selector |
| T06 | 0x0C2 centre and left/right angles | Determine representation, sign, scale, zero and wrap |
| T07 | 0x408 tank at known additions, level surface and settled reading | Fit level calibration, quantify hysteresis and saturation |
| T08 | 0x412 D2–D5 with measured distance and changing voltage | Separate voltage and odometer bytes, check unit |
| T09 | 0x608 fuel raw stopped/idle/load/overrun | Identify quantity versus rate; compare with independent measurements |
| T10 | 0x308 D5/D6 and independent oil temperature | Establish measured versus calculated temperature; leave candidate if no reference |
| T11 | 0x423, 0x200, 0x1E1, 0x328, 0x443 toggles, repeated cycles | Confirm exact ID, byte, mask, polarity, multiplexing; exclude rolling counters |
| T12 | 0x408 D4 across known ambient temperatures | Verify offset, scale, unavailable codes |
| T13 | UART 26, 7D and 41 on isolated Ainavi H6 or other head unit | Log profile, prefix, packet, response, repeatability and actual UI field |
| T14 | Stationary recovery and missing data | Test stale frames, STOP UART, restart, Wi-Fi interruption and no unintended CAN TX |

The optional Values Lab diagnostic comparison is a separate controlled stationary procedure, not a required road test. No raw test results are published in this import. Add reviewed observations to [results.csv](../logs/results.csv). Record conditions, independent reference, uncertainty and exact firmware revision. A report without raw evidence remains REPORTED, not VALIDATED.
