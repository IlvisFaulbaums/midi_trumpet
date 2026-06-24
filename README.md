# midi_trumpet

Arduino IDE skice Raspberry Pi Pico un KY-037/KY-038/LM393 skanas sensora
modulim, lai ar mono FFT noteiktu pasreiz skanosu, pietiekami skalu
Casio Casiotone CT-S300 sintezatora noti/frekvenci.

Skice: [`pico_lm393_note_detector/pico_lm393_note_detector.ino`](pico_lm393_note_detector/pico_lm393_note_detector.ino)

## Pieslegums

- Sensora `AO` -> Pico `GP26` / `ADC0`
- Sensora `GND` -> Pico `GND`
- Sensora `VCC` -> Pico `3V3`

Neizmanto `DO` frekvences noteiksanai, jo LM393 digitala izeja dod tikai
slieksna impulsus. Nebaro moduli ar 5 V, ja analoga izeja iet uz Pico ADC.

## CT-S300 tests

- Spele tikai vienu taustinu vienlaikus.
- Izsledz akordus, auto-accompaniment un ritmus.
- Sakuma izmanto vienkarsu tembru, piemeram organ/flute/sine-like pad.
- Turi sensora mikrofonu pie skalruna un uzliec videju vai augstaku skalumu.
- Skice mekle apmeram 60..2200 Hz diapazonu, kas der 61 taustinu klaviaturai.

## Regulesana

Ja klusuma drukajas nejausas notis, skice palielini:

- `MIN_RMS_GATE`
- `NOISE_GATE_MULTIPLIER`
- `SCORE_TO_NOISE_MIN`
- vai samazini modula potenciometra jutibu.

Ja loti klusa skana netiek uztverta, samazini `MIN_RMS_GATE`, bet dari to
pakapeniski.
