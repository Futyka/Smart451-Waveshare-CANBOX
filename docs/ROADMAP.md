# Known issues and roadmap

The original sketches are retained as experimental baseline sources, not a newly tested release.

- [ ] Verify exact hardware SKU, transceiver and Arduino ESP32 board configuration; compile each sketch independently and record the core version.
- [ ] Translate original browser UI labels to English in a separate revision.
- [ ] Review AP credentials, authentication and fail-safe behavior. Main firmware enables UART by default. Configuration rejects movement only if a fresh speed sample is available; missing speed is not a stationary interlock.
- [ ] Verify 0x328 speed factor and reconcile historical 0x23A candidate; compare multiple GPS/OBD reference points.
- [ ] Verify 0x412 D2–D4 versus historical D3–D5 odometer; test voltage D5 separately.
- [ ] Verify handbrake inversion, door swap, seatbelt polarity and exact CAN ID, including variant differences.
- [ ] Resolve head-unit RPM, speed and outside-temperature display under Audi TT/Raise and the selected multimedia interface. Do not claim cross-profile compatibility from PQ tests alone.
- [ ] Validate fuel raw semantics, tank calibration, oil candidates and ambient candidate. Avoid using the ambient placeholder as a measurement.
- [ ] Review stale-data behavior: snapshot logging is sampled latest-frame state, not a complete timestamped bus dump. Telemetry may be suppressed if any required source is missing.
- [ ] Separate diagnostic experiments from production bridge and review active diagnostic recovery on a bench.
- [ ] Add sanitized raw capture fixtures and reproducible unit tests before publishing a verified DBC or claiming a stable release.
- [ ] Investigate CAN IDs for AC, recirculation, injection quantity, rail pressure and boost only when source evidence or captures are available.

Do not infer validation from an attractive live display or from a name such as “Final.” No raw historical vehicle captures, private notes or third-party PDF copies were published.
