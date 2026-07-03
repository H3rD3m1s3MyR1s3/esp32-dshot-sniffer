# Bidirectional DShot bench tooling

Tools used to develop + validate the bidirectional-DShot (ESC eRPM telemetry) path of
the AP_HAL_ESP32 DShot backend, without a real bidir ESC.

## `bdshot_decode_test.cpp` — host round-trip decode test
Encodes every 12-bit eRPM word to a GCR waveform and decodes it back with the exact
decoder used in the firmware. Proves the GCR + inverted-CRC decode matches the reference.
```
g++ -O2 -o t bdshot_decode_test.cpp && ./t   # -> round-trip 4096/4096 PASS
```
It also dumps the RMT symbol waveform for a chosen eRPM word — that waveform is what the
emulator below replays.

## `esc_emulator.c` — ESP32-C3 ESC-telemetry emulator
Continuously replays the GCR reply for a known eRPM (word 100 → eRPM 6000) on the shared
DShot wire, so the flight controller's bidir RX/decode path can be validated end-to-end.
Build as an esp-idf app (target esp32c3), wire C3 GPIO4 ↔ FC DShot pad + common GND.

**Result:** the FC captured the reply and `get_erpm` returned 6000 (the injected value).

Bench gotchas (emulator only): drive push-pull (a weak open-drain pull-up distorts the run
lengths) and idle the inter-frame gap HIGH (else the low gap merges with the frame's first
low run and misaligns capture by one bit-run).
