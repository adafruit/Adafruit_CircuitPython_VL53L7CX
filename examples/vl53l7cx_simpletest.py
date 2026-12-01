# SPDX-FileCopyrightText: Copyright (c) 2026 Liz Clark for Adafruit Industries
#
# SPDX-License-Identifier: MIT

"""
Simple test for the VL53L7CX.
Print an 8x8 grid of distances in millimeters.
Zones without a valid target are shown as a dash.
"""

import time

import board

from adafruit_vl53l7cx.vl53l7cx import RESOLUTION_8X8, VL53L7CX

i2c = board.I2C()  # uses board.SCL and board.SDA

# The firmware upload is about 84KB, so it will take a few seconds
print("Uploading firmware...")
sensor = VL53L7CX(i2c)
print("Firmware uploaded!")
sensor.resolution = RESOLUTION_8X8
sensor.ranging_frequency = 15
print("Starting measurements:")
sensor.start_ranging()

while True:
    if sensor.data_ready:
        data = sensor.ranging_data
        for row in range(8):
            zones = range(row * 8, row * 8 + 8)
            print(
                " ".join(
                    f"{data.distance[z]:5d}" if data.target_status[z] in {5, 9} else "    -"
                    for z in zones
                )
            )
        print()
    time.sleep(0.005)
