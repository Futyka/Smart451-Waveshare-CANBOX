# Smart Fortwo 451 CAN technical reference

Revision 1 — 30 November 2026. This reference distinguishes the historical CAN Values Lab from Final v1.1. The firmware source is evidence of what is implemented, not independent evidence that a physical signal is correct. No raw captures are included in this import.

## Conventions and confidence

All CAN identifiers are hexadecimal, standard 11-bit IDs. D0 is the first payload byte; b0 is the least significant bit. BE16(i) = 256 × Di + D(i+1); LE16(i) = Di + 256 × D(i+1). Minimum DLC is the number of required bytes. Status: CODE = implemented; CANDIDATE = uncalibrated hypothesis; REPORTED = prior project observation or test claimed in source comments, raw trace not included; DOCUMENTED = explicitly described in a cited forum source (not OEM documentation). Do not mark anything VALIDATED until a reproducible raw trace and independent reference are supplied.

## Final v1.1: current implementation register

| CAN ID | Signal | Field / decoding | Confidence |
| --- | --- | --- | --- |
| 0x0C2 | Steering angle | D0–D1 LE, sign magnitude; magnitude × 0.04375 degrees; configurable centre, inversion and gain; output limited to ±540° | Candidate scale/direction |
| 0x328 | Speed | D0–D1 BE × configurable factor (default 0.0625 km/h/count) | Candidate calibration |
| 0x328 | Brake pedal | D5 mask 0xE0: 0xA0 pressed, 0xC0 released; other values unknown | Code |
| 0x212 | RPM | D2–D3 BE, rpm | Code |
| 0x608 | Coolant / intake | D0 / D1 minus 40 °C | Code |
| 0x608 | Fuel rate | D5–D6 BE × configurable factor (default 0.003120192 L/h/count) | Candidate |
| 0x308 | Oil temperature | D5 minus 40 °C | Candidate; no independent sensor evidence |
| 0x412 | Odometer | D2–D4 BE24, presumed km | Candidate |
| 0x412 | Battery voltage | D5 × 0.1 V | Code |
| 0x412 | Reverse | D6 bit 5 (0x20) | Code; displayed, not a dedicated UART reverse output |
| 0x408 | Tank level | D0 × 0.5 L | Candidate calibration |
| 0x408 | Outside temperature | D4 × 0.5 − 40 °C | Candidate; source comment reports 68/69 corresponds to 12/12.5 °C; check raw value notation and actual temperature |
| 0x418 | Gear | D0: 0x01–05 A1–A5; 0x31–35 M1–M5; ASCII N (0x4E), R (0x52) | Code |
| 0x423 | Turn indicators / high beam | D1 b0 right, b1 left, b2 high beam | Code |
| 0x423 | Doors and trunk | D2 b0 right, b1 left, b2 trunk | Code; optional UART left/right swap |
| 0x423 | Wipers | D2 b3 intermittent/first state, b4 high state | Code |
| 0x423 | Position / low beam | D3 b1 position; D3 & 0x03 == 0x03 low | Code |
| 0x200 | Parking brake | D0 == 0x02 applied, 0x00 released in live view; UART inversion configurable and enabled by default | Polarity must be verified |
| 0x1E1 | Seatbelt | D3 b2 clear = buckled, set = unbuckled in live view | Code; validate exact CAN ID and polarity |
| 0x210 | Accelerator pedal | D2 × 0.4%, capped at 100% | Code |
| 0x443 | Fan | D0 b7 | Code |
| 0x23A, 0x208, 0x7E8 | Additional tracked IDs | Present in usedIds; no additional live decoding in Final v1.1 | Raw only |

Reference: [Final v1.1 source](../firmware/Smart451_CANBOX_Final_v1_1/Smart451_CANBOX_Final_v1_1.ino), usedIds, sendLive, bridgeTask and helper functions. Final v1.1 uses 0x328 for speed, unlike the older lab. Do not combine their candidate factors or assume the IDs are interchangeable.

## Historical CAN Values Lab v1

| ID | Fields | Implementation / candidate |
| --- | --- | --- |
| 0x608 | D0, D1, D5–D6 BE | Coolant/intake −40; raw fuel count; raw × 0.003120192 or × 0.0144 L/h |
| 0x308 | D5 and D6 | Two separate oil candidates, each −40 °C |
| 0x210 | D2 | Pedal raw and ×0.4% (not capped in lab) |
| 0x212 | D2–D3 BE | RPM |
| 0x23A | D0–D1 BE and LE | Both raw words, BE ×0.036 candidate km/h |
| 0x418 | D0 | Gear mapping above |
| 0x0C2 | D0–D1 LE | Sign magnitude and two's complement ×0.04375° as alternatives |
| 0x412 | D3–D5 BE24 | Historical odometer candidate, differs from Final v1.1 D2–D4 |
| 0x408 | D0 | ×0.5 L |

[Values Lab source](../test-tools/Smart451_CAN_Values_Lab_v1/Smart451_CAN_Values_Lab_v1.ino). The separate [Speed Calibration sketch](../test-tools/Smart451_Speed_Calibration_v1/Smart451_Speed_Calibration_v1.ino) compares historical 0.036 with initial 0.018 on 0x23A. Neither is a validated replacement for 0x328. Capture both simultaneously with GPS and/or independent OBD speed.

## Fuel rate and OBD

The 0.003120192 factor is an experimental constant; no derivation or calibration trace is available. The alternative factor 0.0144 applies **only** if a count represents 1 microlitre per 250 ms: 3600 / 0.25 × 0.000001 = 0.0144 L/h/count. CAN publication interval may not equal the accumulation window. Determine whether the raw word is a rate, interval quantity or cumulative counter first.

Instantaneous consumption = 100 × rate (L/h) / speed (km/h), for nonzero speed; firmware hides the value below 1 km/h. Trip totals integrate rate and speed over time when sources are fresh. These remain estimates until calibrated against measured volume and distance. Do not force fuel rate to zero based only on accelerator position.

The optional historical Values Lab diagnostic uses physical request 0x7E0, response 0x7E8, single-frame requests for 01 5E (fuel rate, BE response bytes A/B ×0.05 L/h), 01 0D (speed, A km/h), and 21 28 (raw only). First frames of multiframe responses are logged, not reassembled. Support on this vehicle and fuel-rate accuracy during overrun are unconfirmed. See safety notes; the main bridge never sends these requests.

## Documentary sources and scope

The original review used four PDF printouts of the Smart Additional Display topic (topic pages 1–4, 14/18/12/14 PDF pages) and a 17-page Fuel cut-off printout (topic page 1). These are community discussions, not a manufacturer database. Links below identify the originals, not a license to redistribute them.

- [Smart Additional Display, topic page 1](https://www.smart-forum.de/topic/153261-smart-zusatzdisplay/) — printout p.2: author reports calculated oil temperature, fuel level in half litres, coolant, consumption and speed on a 451 CDI prototype; no complete 451 byte-level specification. p.12: 450 fuel level 0x515, “Byte 7”, factor 0.5 L; byte indexing not explicit. pp.5–6: 450 gear 0x300, fourth octet, high nibble preselected gear and low nibble actual gear; 0x190 cluster symbol.
- [Topic page 2](https://www.smart-forum.de/topic/153261-smart-zusatzdisplay/page/2/) — printout pp.3–4: author corrects the 450 ID mix-up (0x515 fuel level, 0x300 gear, 0x190 symbol). Do not reuse 450 mappings on 451 without evidence.
- [Topic page 3](https://www.smart-forum.de/topic/153261-smart-zusatzdisplay/page/3/) — pp.2–3: author reports individual gears in automatic mode and correct speed; clarifies the remaining-fuel display still has problems.
- [Topic page 4](https://www.smart-forum.de/topic/153261-smart-zusatzdisplay/page/4/) — pp.1–2 and 9–12: additional oil sensors and discussion of 450 CDI injection, rail pressure and diagnostic research; no exact 451 mapping for oil, boost or rail pressure.
- [Fuel cut-off on the 451 vs. fuel consumption](https://www.smart-forum.de/topic/122346-schubabschaltung-beim-451-vs-spritverbrauch/) — pp.1–4, 11–16: 2008 CDI owner reports nonzero fuel-rate readings during engine braking, including approximately 2 L/h around 2500 rpm; PID 01 5E is reported. The thread does not establish an exact cutoff threshold or a 0x608 scale.
- [Steering CAN decoding discussion](https://www.smart-forum.de/topic/148489-can-bus-nachrichten-decodieren/) — referenced by Steering UART v1 source header; original thread has not been independently reviewed for this import.

The CAN Dump, topic page 5 and earlier raw CAN/UART test logs referenced in firmware comments were not included in the supplied reference documents. They should be added as attributable links or sanitized reproducible evidence when available.
