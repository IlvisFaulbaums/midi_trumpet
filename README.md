# midi_trumpet

Arduino IDE skice Raspberry Pi Pico un KY-037/KY-038/LM393 skanas sensora
modulim, lai noteiktu tikai pasreiz skanosu, pietiekami skalu un tonalu
frekvenci/noti.

Skice: [`pico_lm393_note_detector/pico_lm393_note_detector.ino`](pico_lm393_note_detector/pico_lm393_note_detector.ino)

## Pieslegums

- Sensora `AO` -> Pico `GP26` / `ADC0`
- Sensora `GND` -> Pico `GND`
- Sensora `VCC` -> Pico `3V3`

Neizmanto `DO` frekvences noteiksanai, jo LM393 digitala izeja dod tikai
slieksna impulsus. Nebaro moduli ar 5 V, ja analoga izeja iet uz Pico ADC.

## Regulesana

Ja klusuma drukajas nejausas notis, skice palielini:

- `MIN_RMS_GATE`
- `NOISE_GATE_MULTIPLIER`
- vai samazini modula potenciometra jutibu.

Ja loti klusa skana netiek uztverta, samazini `MIN_RMS_GATE`, bet dari to
pakapeniski.
