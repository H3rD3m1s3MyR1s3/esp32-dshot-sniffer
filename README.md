# DShot600 sniffer (ESP32-C3)

Bench tool to validate the AP_HAL_ESP32 DShot RCOutput backend without a real
ESC/motor. Decodes each DShot600 frame and checks the CRC.

## Wiring
- S3 DShot pad (e.g. ch3 -> **GPIO8**) --> C3 **GPIO4**
- **Common GND** between the S3 and the C3 (mandatory)
- Both boards powered over their own USB

## Build + flash (uses the PINNED esp-idf v5.3)
```bash
cd /path/to/ardupilot && source ./modules/esp_idf/export.sh   # pinned esp-idf v5.3
cd /path/to/dshot-c3-sniffer
idf.py set-target esp32c3        # first time only
idf.py build
idf.py -p /dev/ttyACM1 flash monitor   # C3's own USB-JTAG node (NOT the S3's ttyACM0)
```

## What a PASS looks like
On the C3 monitor, once the S3 is streaming DShot (MOT_PWM_TYPE=6, motor test):
```
I dshot: frame=0x0602 value=  48 telem=0 crc=OK      # armed / min throttle
I dshot: frame=0x0C85 value= 100 telem=0 crc=OK      # value changes as you ramp DO_MOTOR_TEST
I dshot: [hb] 1000 frames/s, CRC ok 1000/1000
```
- `value` 48..2047 = throttle, 0..47 = special command (arm/beep/etc.)
- `crc=OK` on every frame proves create_dshot_packet() is correct
- ~1000 frames/s proves the periodic rcout task streams continuously

`SILENT` = no signal (check wiring / MOT_PWM_TYPE / that DShot mode actually engaged).
