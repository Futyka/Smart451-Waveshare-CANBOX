# Signal database

signals.csv contains 32 code-derived definitions and historical alternatives. This is deliberately not a DBC because physical scaling, polarity, invalid values and variant applicability remain under validation. Byte indices are zero-based; for single bytes bits are LSB-first, and for multi-byte fields the bit range describes the decoded word. Status CODE means only implemented, CANDIDATE means unverified interpretation. See [CAN reference](../docs/CAN_REFERENCE.md). Do not merge historical alternatives into the current bridge without a test.
