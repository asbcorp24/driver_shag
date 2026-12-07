# Arduino Nano ATmega328PB + DM556

PlatformIO, Arduino framework, 16 MHz. Build: `pio run`; upload: `pio run -t upload`. If bootloader uses 57600 baud, change upload_speed. USB FT232 uses UART0.

| Nano | Connection |
|---|---|
| D2 | RC PWM signal |
| GND | RC ground and switch |
| D4 | Switch to GND (position mode); open (rotation mode) |
| D9 | PUL+ (STEP) |
| D8 | DIR+ |
| GND | PUL- and DIR- (common cathode) |
| D7 | Reserved EN; leave disconnected |

ENA disconnected for standard DM556; confirm driver input voltage/current and use a suitable buffer if needed. Use 5 V input setting, if present. Set 1600 pulses/rev on driver and rated motor current. Motor supply separate. Do not connect motor while energized.

Rotation: 800–1399 reverse; 1400–1600 hold; 1601–2000 forward. Invalid or missing pulse for 100 ms stops pulses. Neutral required to arm rotation after boot, mode change or loss of signal. Position: 1000–2000 us maps to 0–360 degrees; other values hold. Position mode may move automatically on valid input. Zero is startup shaft position, not absolute measured angle. Switching from rotation to position may unwind multiple turns. No encoder: missed steps are not detected. Configure receiver failsafe to an invalid pulse or no pulse (held-last signal cannot be detected). Test unloaded. Independent emergency stop required for hazardous machinery. Speed 60 rpm, acceleration 3200 steps/s², configurable in src/main.cpp. Abrupt stop can lose steps. Firmware not hardware tested.
