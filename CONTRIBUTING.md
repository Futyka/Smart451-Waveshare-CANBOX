# Contributing

Please open an issue or pull request with the vehicle year, engine, board model, firmware commit, CAN bit rate and head-unit model/profile relevant to the observation. Include an anonymized raw frame excerpt before and after the event, exact byte/bit indexing, endian, formula, unit and independent reference.

For new mappings, use the confidence levels in [CAN reference](docs/CAN_REFERENCE.md). Keep experimental candidates separate from validated mappings. Do not mix Smart 450 and 451 without proof. Do not publish credentials, vehicle identifiers, personal routes, original proprietary firmware or third-party copyrighted documents. Link to sources and confirm that you have permission to license contributed code under MIT. Use English for documentation and issue descriptions.

Keep firmware changes focused; document testing and failure modes. No unreviewed active CAN transmission or safety-critical vehicle control is in scope.
