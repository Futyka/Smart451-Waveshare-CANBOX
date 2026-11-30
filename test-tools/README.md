# Independent laboratory sketches

Each subfolder is a standalone Arduino sketch, not a library to compile into the main bridge.

| Sketch | Purpose |
| --- | --- |
| Smart451_CAN_Values_Lab_v1 | Nine CAN IDs, raw and candidate values, CSV; optional active diagnostic experiment. Use passive mode by default. |
| Smart451_Speed_Calibration_v1 | Passive 0x23A calibration comparison; historical candidate only. |
| Smart451_Steering_UART_v1 | Passive CAN steering extraction and separate manual/live UART output; isolated bench or stationary validation only. |
| Raise_TT_Bench_v3 | UART packet exploration and TX/RX logging. No CAN driver; isolated head unit only. |

Original UI text and code logic are retained. See [safety notes](../docs/SAFETY.md). No compilation or physical testing was performed during repository import.
