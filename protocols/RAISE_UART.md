# Raise-style serial protocol research

This is the framing implemented in Final v1.1 and the independent bench tools. It is not an official Raise/OUDI specification. Compatibility differs across CANBOX and head-unit profiles.

UART: 38400 baud, 8N1. Optional 0xA5 prefix, then 0x2E, command, payload length, payload, checksum. Checksum is the one's complement of the low 8 bits of the sum of command + length + payload bytes; the prefix and 0x2E are excluded. Thus the sum including checksum is 0xFF modulo 256. For example, a zero steering-angle payload is encoded as 2E 26 02 00 00 D7. This is a computed example, not a captured packet.

| Command / subcommand | Payload implemented | Status / timing |
| --- | --- | --- |
| 0x26 | Two-byte little-endian signed steering angle, integer degrees | Source reports steering reaction tested; no A5; nominal 100 ms, only fresh steering |
| 0x7D / 0x01 | [01, flags]; right indicator 0x08, left 0x10, high beam 0x20, low beam 0x40, position 0x80 | Source reports indicator/camera reactions; default A5; nominal 100 ms; others require confirmation |
| 0x41 / 0x01 | [01, flags]; doors 0x01/02, trunk 0x10, handbrake 0x20, seatbelt warning 0x80 | Derived PQ layout, TT compatibility to test; optional independent A5, door swap, handbrake inversion |
| 0x41 / 0x02 | 13 bytes: subtype; RPM BE16; speed ×100 BE16; battery voltage in centivolts BE16; ambient ×10 signed BE16; odometer BE24; rounded fuel litres u8 | PQ test layout reported by source, TT compatibility uncertain; independent A5 enabled by default; nominal 250 ms |
| 0x41 / 0x03 | [03, 0x80 if tank raw <=10 else 0] | Optional low-fuel experiment, 5 L candidate threshold |
| 0x7D / 0x0A | [0A, RPM×4 LE16] | Optional Toyota-derived experiment, disabled by default |
| 0x7D / 0x03 | [03, speed×100 LE16, 00, 00] | Optional Toyota-derived experiment, disabled by default |

0x22, 0x23, 0x24, 0x25 and other command IDs examined by the bench tester are **not** established mappings. Dedicated reverse, illumination and 0x40 packets are not sent by Final v1.1. Existing Pioneer discrete signals remain separate. No promise of working RPM/speed on the head-unit instrument cluster: the source specifically labels 0x41/02 as PQ-tested with TT compatibility pending. Ambient placeholder zero when the ambient option is disabled must not be treated as a measured temperature.

The UART bench tool and manual steering tool must be used on an isolated head unit; do not send arbitrary frames while driving. Record exact profile, menu/interface mode, direction, timestamps, full packet and observable reaction in the test journal. A camera page appearing does not prove valid video or correct protocol semantics.

Source: [Final v1.1](../firmware/Smart451_CANBOX_Final_v1_1/Smart451_CANBOX_Final_v1_1.ino), txRaise and bridgeTask; [Raise TT Bench v3](../test-tools/Raise_TT_Bench_v3/Raise_TT_Bench_v3.ino); [Steering UART v1](../test-tools/Smart451_Steering_UART_v1/Smart451_Steering_UART_v1.ino).
