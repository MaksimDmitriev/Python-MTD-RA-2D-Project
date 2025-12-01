from pololu_3pi_2040_robot import robot

bump_sensors = robot.BumpSensors()
display = robot.Display()

bump_sensors.calibrate()


while True:
    bump_sensors.read()

    if bump_sensors.left_is_pressed():
        display.text("Left", 0, 0)
        display.show()

    if bump_sensors.right_is_pressed():
        display.text("Right", 88, 0)
        display.show()

