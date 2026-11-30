# Safety and security

- Experimental informational display only. Do not use this project for braking, steering, propulsion, gear selection, airbag functions or as a replacement for the instrument cluster or direct observation.
- Main firmware uses TWAI listen-only and no CAN TX queue. UART still transmits to the head unit by default. Disconnect UART and verify behavior on an isolated bench before connecting it.
- CAN Values Lab starts in listen-only, but its optional diagnostic mode temporarily switches CAN to normal mode. The browser confirmation does not enforce stationary operation, and recovery can fail. Do not arm diagnostics on a moving vehicle; prefer passive capture and an independent diagnostic tool.
- Raise TT Bench and Steering UART manual output can cause unexpected UI or camera changes. Use only with an isolated head unit or stationary controlled setup. Do not rely on a camera overlay for safe maneuvering.
- The original sketches expose an HTTP control interface over a Wi-Fi AP with a publicly known development password. They do not implement application-layer authentication. Replace the default password before flashing, restrict physical/network access, never bridge this AP to the internet, and disconnect power when not testing.
- Browser controls must be operated by a passenger or while stationary. GPS availability depends on browser permission and secure-context policies; an HTTP AP page may not have GPS access.
- Unknown, stale or invalid CAN data must not be interpreted as zero. Candidate speed, fuel and temperature are not authoritative. Do not use the displayed data for maintenance decisions without independent verification.
- No build, electrical validation, vehicle safety certification or universal compatibility is claimed by the initial repository import.
