# Every reading from the Propeller board, unchanged, for diagnosing sensors.
# The order of each list is the order of the sensors in the firmware's
# per_robot_settings_for_propeller_c_code.h.
builtin_interfaces/Time stamp
uint8[] ping     # cm
uint8[] ir       # cm
uint8[] floor    # 0 means an obstacle
uint8[] buttons  # 1 if pressed since the last report
uint8[] leds     # 1 if on
