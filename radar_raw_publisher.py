#!/usr/bin/env python3
"""Read an RPLIDAR A1 standard scan and publish sensor_msgs/LaserScan."""

import math
import struct
import time

import rospy
import serial
from sensor_msgs.msg import LaserScan


SERIAL_PORT = "/dev/ttyUSB0"
BAUDRATE = 115200
SCAN_HEADER = bytes.fromhex("a55a0500004081")
RESET = bytes.fromhex("a540")
SET_MOTOR_PWM_660 = bytes.fromhex("a5f09402")
START_SCAN = bytes.fromhex("a520")
BIN_COUNT = 720
RANGE_MIN = 0.15
RANGE_MAX = 12.0


def publish_scan(publisher, ranges, qualities):
    msg = LaserScan()
    msg.header.stamp = rospy.Time.now()
    msg.header.frame_id = "laser"
    msg.angle_min = 0.0
    msg.angle_increment = 2.0 * math.pi / BIN_COUNT
    msg.angle_max = 2.0 * math.pi - msg.angle_increment
    msg.time_increment = 0.0
    msg.scan_time = 0.1
    msg.range_min = RANGE_MIN
    msg.range_max = RANGE_MAX
    msg.ranges = list(ranges)
    msg.intensities = list(qualities)
    publisher.publish(msg)


def main():
    rospy.init_node("rplidar_a1_raw")
    publisher = rospy.Publisher("/scan", LaserScan, queue_size=1)

    port = serial.Serial(SERIAL_PORT, BAUDRATE, timeout=0.05)
    port.dtr = False
    port.rts = False

    # This A1 firmware needs RESET followed by a PWM command before scanning.
    port.write(RESET)
    time.sleep(2.0)
    port.reset_input_buffer()
    port.write(SET_MOTOR_PWM_660)
    time.sleep(5.0)
    port.reset_input_buffer()
    port.write(START_SCAN)
    time.sleep(0.2)
    rospy.sleep(0.5)

    buffer = bytearray()
    ranges = [float("inf")] * BIN_COUNT
    qualities = [0.0] * BIN_COUNT
    have_scan_data = False
    last_publish = time.monotonic()
    synchronized = False

    while not rospy.is_shutdown():
        chunk = port.read(512)
        if chunk:
            buffer.extend(chunk)

        if not synchronized:
            header_at = buffer.find(SCAN_HEADER)
            if header_at < 0:
                if len(buffer) > len(SCAN_HEADER):
                    del buffer[:-len(SCAN_HEADER)]
                continue
            del buffer[:header_at + len(SCAN_HEADER)]
            synchronized = True

        while len(buffer) >= 5:
            sample = buffer[:5]
            del buffer[:5]

            quality = sample[0] >> 2
            angle_q6 = ((sample[2] & 0x7F) << 7) | (sample[1] >> 1)
            angle_deg = angle_q6 / 64.0
            # This chassis mounts the RPLIDAR backward, and its raw angle
            # increases opposite to ROS LaserScan (positive = left).
            published_angle_deg = (180.0 - angle_deg) % 360.0
            distance_mm_q2 = sample[4] * 256 + sample[3]
            distance_m = distance_mm_q2 / 4000.0

            index = int(round(published_angle_deg * BIN_COUNT / 360.0)) % BIN_COUNT
            if quality > 0 and RANGE_MIN <= distance_m <= RANGE_MAX:
                ranges[index] = distance_m
                qualities[index] = float(quality)
                have_scan_data = True
            elif have_scan_data:
                ranges[index] = float("inf")
                qualities[index] = float(quality)

            now = time.monotonic()
            is_new_scan = bool(sample[0] & 0x01)
            if have_scan_data and (is_new_scan or now - last_publish >= 0.2):
                publish_scan(publisher, ranges, qualities)
                ranges = [float("inf")] * BIN_COUNT
                qualities = [0.0] * BIN_COUNT
                have_scan_data = False
                last_publish = now

    port.close()


if __name__ == "__main__":
    main()
