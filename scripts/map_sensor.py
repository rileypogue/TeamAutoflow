# MAP sensor calibration, shared by main_gui.py and analyze_run.py.
#
# Sensor: Bosch 0 261 230 133 (absolute manifold pressure, 5 V supply, analog out).
# Read by the ESP32-C6 on GPIO1 through a divider (3.1k sensor->pin, 5.5k pin->GND). The firmware
# undoes the divider (MAP_DIV in PID_controller.ino), so "map_v" in esp.csv is the sensor's real volts.
#
# CALIBRATION IS NOT VERIFIED: no datasheet found for this part number. The sensor is linear,
# so two (volts, kPa abs) points define it. Replace the points below with measured ones:
#   point 1: engine stopped, MAP port open to the room -> sensor volts vs. BMP280 amb_P
#   point 2: hand vacuum pump with gauge on the MAP port (kPa abs = ambient - gauge vacuum)
# Then run: python map_sensor.py <v1> <kpa1> <v2> <kpa2>  to check the fit.
import sys

import numpy as np

MAP_CAL_V = (0.5, 4.5)          # sensor volts at the two calibration points  (PLACEHOLDER)
MAP_CAL_KPA = (10.0, 105.0)     # kPa absolute at those points                 (PLACEHOLDER)

MAP_LJ_CHANNEL = "AIN4"         # old runs only: MAP was logged on the LabJack before it moved to the ESP32


def volts_to_map_kpa(v):
    """Sensor volts (scalar or array) -> kPa absolute, linear through the two cal points."""
    (v0, v1), (k0, k1) = MAP_CAL_V, MAP_CAL_KPA
    return k0 + (np.asarray(v, dtype=float) - v0) * (k1 - k0) / (v1 - v0)


if __name__ == "__main__":
    if len(sys.argv) != 5:
        sys.exit("usage: python map_sensor.py <volts1> <kpa1> <volts2> <kpa2>")
    v1, k1, v2, k2 = map(float, sys.argv[1:])
    slope = (k2 - k1) / (v2 - v1)
    print(f"slope {slope:.2f} kPa/V, offset {k1 - slope * v1:.2f} kPa")
    print(f"0.5 V -> {k1 + slope * (0.5 - v1):.1f} kPa, 4.5 V -> {k1 + slope * (4.5 - v1):.1f} kPa")
    print(f"paste into map_sensor.py:\nMAP_CAL_V = ({v1}, {v2})\nMAP_CAL_KPA = ({k1}, {k2})")
