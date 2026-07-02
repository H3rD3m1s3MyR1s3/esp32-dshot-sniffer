#!/usr/bin/env python3
"""Drive the ArduPilot DShot output via MAVLink DO_MOTOR_TEST and read the
decoded frames back from the ESP32-C3 sniffer (dshot_sniffer.c).

Bench validation of the AP_HAL_ESP32 DShot RCOutput backend WITHOUT a real
ESC or motor: the C3 sniffs the DShot line on GPIO8 and prints the decoded
throttle value + CRC status.

Setup:
  - S3 flight controller flashed with the DShot backend, MOT_PWM_TYPE=6,
    BRD_SAFETYENABLE=0. MAVLink on SERIAL3 (UART1, GPIO9/10).
  - USB-serial (CH340) on the MAVLink UART        -> MAVLINK_PORT
  - ESP32-C3 running dshot_sniffer.c, GPIO4 <- S3 GPIO8 (motor-2 / RCOUT ch1),
    common GND                                    -> C3_PORT
  - NOTE: DO_MOTOR_TEST motor #3 maps to the GPIO8 output (test-order index,
    not the output-channel index).

Usage:  python3 dshot_motor_test.py [mavlink_port] [c3_port]
"""
import sys, time, re, threading
import serial
from pymavlink import mavutil

MAVLINK_PORT = sys.argv[1] if len(sys.argv) > 1 else '/dev/ttyUSB0'
C3_PORT      = sys.argv[2] if len(sys.argv) > 2 else '/dev/ttyACM0'
MOTOR        = 3            # DO_MOTOR_TEST index that maps to GPIO8
STEPS        = (0, 10, 25, 50, 75, 100)   # throttle percents to sweep


def read_c3(dur, bag):
    s = serial.Serial()
    s.port = C3_PORT; s.baudrate = 115200; s.timeout = 0.2
    s.dtr = True; s.rts = False            # keep USB-JTAG console alive, no reset
    s.open()
    t = time.time()
    while time.time() - t < dur:
        line = s.readline().decode('utf-8', 'replace')
        m = re.search(r'value=\s*(\d+)', line)
        if m:
            bag.append(int(m.group(1)))
    s.close()


def main():
    m = mavutil.mavlink_connection(MAVLINK_PORT, baud=115200)
    print('waiting for heartbeat...')
    if not m.wait_heartbeat(timeout=10):
        print('no heartbeat — check CH340 wiring (adapter RX <- S3 GPIO10 TX) / baud / GND')
        return
    print('link up: sys=%d' % m.target_system)

    def motor_test(motor, thr, timeout_s):
        m.mav.command_long_send(
            m.target_system, m.target_component,
            mavutil.mavlink.MAV_CMD_DO_MOTOR_TEST, 0,
            motor, 0, thr, timeout_s, 0, 0, 0)   # param2=0 -> throttle as percent
        ack = m.recv_match(type='COMMAND_ACK', blocking=True, timeout=3)
        return ack.result if ack else None

    print('\nthrottle%   expected   decoded (C3)')
    for thr in STEPS:
        expected = round(48 + thr / 100 * (2047 - 48))
        bag = []
        th = threading.Thread(target=read_c3, args=(4, bag)); th.start()
        time.sleep(0.4)
        motor_test(MOTOR, thr, 3)
        th.join()
        driven = [v for v in bag if v != 48]
        got = max(driven) if driven else (48 if bag else None)
        print('   %3d       %5d      %s' % (thr, expected, got))


if __name__ == '__main__':
    main()
