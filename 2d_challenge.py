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

# print the initial values of read_calibrated
vals = line_sensors.read_calibrated()
L2, L1, C, R1, R2 = vals
display.fill(0)
display.text(f"L1={L1}", 0, 0)
display.text(f"L2={L2}", 0, 10)
display.text(f"C={C}", 0, 20)
display.text(f"R1={R1}", 0, 30)
display.text(f"R2={R2}", 0, 40)
display.show()

while True:
    bump_sensors.read()
    if bump_sensors.left_is_pressed() or bump_sensors.right_is_pressed():
        display.fill(0)
        display.text("Bump!", 0, 0)
        display.show()
        break

while True:
    bump_sensors.read()
    if not (bump_sensors.left_is_pressed() or bump_sensors.right_is_pressed()):
        display.fill(0)
        display.text("Released!", 0, 0)
        display.show()
        break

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

t1 = 0
t2 = time.ticks_us()
p = 0
line = []
starting = False
run_motors = False
last_update_ms = 0

motors.set_speeds(calibration_speed, -calibration_speed)
for i in range(calibration_count / 4):
    line_sensors.calibrate()

motors.off()
time.sleep_ms(200)

run_motors = True


def follow_line2():
    try:
        last_p = 0
        global p, ir, t1, t2, line, max_speed, run_motors
        global follow_black
        while True:
            # auto switch to following a lane after a bump
            bump_sensors.read()
            if bump_sensors.left_is_pressed() or bump_sensors.right_is_pressed():
                motors.set_speeds(-1000, -1000)
                time.sleep_ms(300)
                motors.set_speeds(1000, -1000)
                time.sleep_ms(100)
                follow_black = False
            # save a COPY of the line sensor data in a global variable
            # to allow the other thread to read it safely.
            # line = line_sensors.read_calibrated()[:]

            vals = line_sensors.read_calibrated()
            L2, L1, C, R1, R2 = vals

            center_is_black = C > BLACK_T
            left_is_redish = RED_MIN < L1 < RED_MAX
            right_is_redish = RED_MIN < R1 < RED_MAX
            outer_are_floor = (L2 < FLOOR_MAX) and (R2 < FLOOR_MAX)
            if not follow_black and center_is_black and left_is_redish and right_is_redish and outer_are_floor:
                display.fill(0)
                display.text("red!", 0, 0)
                display.show()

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
    except Exception as e:
        # Show just the first line of the error on display
        display.fill(0)
        display.text(type(e).__name__, 0, 0)
        display.text(str(e)[:16], 0, 10)  # clip to width
        display.show()
        motors.off()


_thread.start_new_thread(follow_line2, ())
