import _thread
import time

from pololu_3pi_2040_robot import robot

calibration_speed = 1000
calibration_count = 100
max_speed = 4000
follow_black = True

bump_sensors = robot.BumpSensors()
display = robot.Display()
motors = robot.Motors()

bump_sensors.calibrate()
line_sensors = robot.LineSensors()

BLACK_T = 700  # above this = black
RED_MIN = 250  # tune!
RED_MAX = 700  # between RED_MIN and BLACK_T
FLOOR_MAX = 250  # below this = bright floor

while True:
    bump_sensors.read()
    if bump_sensors.left_is_pressed() or bump_sensors.right_is_pressed():
        motors.set_speeds(-1000, -1000)
        time.sleep_ms(300)
        motors.set_speeds(1000, -1000)
        time.sleep_ms(300)
        break

while True:
    bump_sensors.read()
    if not (bump_sensors.left_is_pressed() or bump_sensors.right_is_pressed()):
        display.fill(0)
        display.text("Released!", 0, 0)
        display.show()
        break
