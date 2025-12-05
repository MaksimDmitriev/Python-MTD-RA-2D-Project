# PID line follower demo.
#
# Place the robot on the line and press A to calibrate, then press A
# again to start it following the line.  You can also press A later
# to stop the motors.
#
# This demo shows how to use the _thread library to run a fast main
# loop on one core of the RP2040.  The other core is free to run
# slower functions like updating the display without impacting the
# speed of the main loop.

from pololu_3pi_2040_robot import robot
from pololu_3pi_2040_robot.extras import editions
import time
import _thread

display = robot.Display()
motors = robot.Motors()
line_sensors = robot.LineSensors()

# Note: It's not safe to use Button B in a
# multi-core program.
button_a = robot.ButtonA()

edition = editions.select()
if edition == "Standard":
    max_speed = 3800
    calibration_speed = 1000
    calibration_count = 100
elif edition == "Turtle":
    max_speed = 6000
    calibration_speed = 3000
    calibration_count = 100
elif edition == "Hyper":
    max_speed = 2000
    calibration_speed = 1000
    calibration_count = 100
    motors.flip_left(True)
    motors.flip_right(True)

display.fill(0)
display.text("Line Follower", 0, 0)
display.text("Place on line", 0, 20)
display.text("and press A to", 0, 30)
display.text("calibrate.", 0, 40)
display.show()

while not button_a.check():
    pass

display.fill(0)
display.show()
time.sleep_ms(500)

motors.set_speeds(calibration_speed, -calibration_speed)
for i in range(calibration_count / 4):
    line_sensors.calibrate()

motors.off()
time.sleep_ms(200)

motors.set_speeds(-calibration_speed, calibration_speed)
for i in range(calibration_count / 2):
    line_sensors.calibrate()

motors.off()
time.sleep_ms(200)

motors.set_speeds(calibration_speed, -calibration_speed)
for i in range(calibration_count / 4):
    line_sensors.calibrate()

motors.off()

t1 = 0
t2 = time.ticks_us()
p = 0
line = []
starting = False
run_motors = False
last_update_ms = 0


def update_display():
    display.fill(0)
    display.text("Line Follower", 0, 0)
    if starting:
        display.text("Press A to stop", 0, 10)
    else:
        display.text("Press A to start", 0, 10)

    ms = (t2 - t1) / 1000
    display.text(f"Main loop: {ms:.1f}ms", 0, 20)
    display.text('p = ' + str(p), 0, 30)

    # 64-40 = 24
    scale = 24 / 1000

    print(line)
    display.text(str(line[0:3]), 0, 40)
    display.text(str(line[3:]), 0, 50)
    display.show()

    L2, L1, C, R1, R2 = line
    if True:
        L2_cond = L2 <= 1000 and L2 >= 760
        L1_cond = L1 <= 300 and L1 >= 0
        C_cond = C <= 850 and C >= 600
        R1_cond = R1 <= 1000 and R1 >= 750
        R2_cond = R2 <= 1000 and R2 >= 700
        if L2_cond and L1_cond and C_cond and R1_cond and R2_cond:
            display.text("red!", 0, 60)
            display.show()


def follow_line(follow_black: bool = True):
    last_p = 0
    global p, ir, t1, t2, line, max_speed, run_motors
    while True:
        # save a COPY of the line sensor data in a global variable
        # to allow the other thread to read it safely.
        # line = line_sensors.read_calibrated()[:]
        if follow_black:
            line = line_sensors.read_calibrated()[:]
        else:
            raw = line_sensors.read_calibrated()[:]
            line = [1000 - v for v in raw]

        line_sensors.start_read()
        t1 = t2
        t2 = time.ticks_us()

        # postive p means robot is to left of line
        if line[1] < 700 and line[2] < 700 and line[3] < 700:
            if p < 0:
                l = 0
            else:
                l = 4000
        else:
            # estimate line position
            l = (1000 * line[1] + 2000 * line[2] + 3000 * line[3] + 4000 * line[4]) // \
                sum(line)

        p = l - 2000
        d = p - last_p
        last_p = p
        pid = p * 90 + d * 2000

        min_speed = 0
        left = max(min_speed, min(max_speed, max_speed + pid))
        right = max(min_speed, min(max_speed, max_speed - pid))

        if run_motors:
            motors.set_speeds(left, right)
        else:
            motors.off()


_thread.start_new_thread(follow_line, (False,))

while True:
    t = time.ticks_ms()

    if time.ticks_diff(t, last_update_ms) > 100:
        last_update_ms = t
        update_display()

    if button_a.check():
        if not starting:
            starting = True
            start_ms = t
        else:
            starting = False
            run_motors = False

    if starting and time.ticks_diff(t, start_ms) > 1000:
        run_motors = True