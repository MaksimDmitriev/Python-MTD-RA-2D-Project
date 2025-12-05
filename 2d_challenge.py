import _thread
import time

from pololu_3pi_2040_robot import robot

red_pattern_seen = False
calibration_speed = 1000
calibration_count = 100
max_speed_2d_challenge = 4000
follow_black = True
slow_speed = 2500                  # <- whatever “slow” you found
current_max_speed = max_speed_2d_challenge
mode = "normal"

song = (
    "t120 l8 o5 ms "
    # Phrase 1
    "e d c d e e e2 "
    # Phrase 2
    "d d d2 "
    # Phrase 3
    "e g g2 "
    # Repeat Phrase 1
    "e d c d e e e2 "
    # Phrase 4 (variation)
    "d d e d c2 "
)

bump_sensors = robot.BumpSensors()
display = robot.Display()
motors = robot.Motors()
buzzer = robot.Buzzer()

bump_sensors.calibrate()
line_sensors = robot.LineSensors()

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
        global p, ir, t1, t2, line, max_speed_2d_challenge, run_motors
        global follow_black, song, current_max_speed, red_pattern_seen, mode
        while True:
            if not buzzer.is_playing():
                buzzer.play_in_background(song)
            # auto switch to following a lane after a bump

            if mode == "normal":
                current_max_speed = max_speed_2d_challenge
            else:  # "slow"
                current_max_speed = slow_speed
            bump_sensors.read()
            if bump_sensors.left_is_pressed() or bump_sensors.right_is_pressed():
                if follow_black:
                    display.fill(0)
                    display.text("Obstacle!", 0, 0)
                    display.show()
                    motors.set_speeds(1000, -1000)
                    time.sleep_ms(150)
                    mode = "slow"
                    follow_black = False
                    while True:
                        bump_sensors.read()
                        if not (bump_sensors.left_is_pressed() or bump_sensors.right_is_pressed()):
                            break
                else:
                    motors.set_speeds(-1000, 1000)
                    time.sleep_ms(150)
                    while True:
                        bump_sensors.read()
                        if not (bump_sensors.left_is_pressed() or bump_sensors.right_is_pressed()):
                            break

            # save a COPY of the line sensor data in a global variable
            # to allow the other thread to read it safely.
            # line = line_sensors.read_calibrated()[:]

            if follow_black:
                line = line_sensors.read_calibrated()[:]
            else:
                raw = line_sensors.read_calibrated()[:]
                line = [1000 - v for v in raw]


            L2, L1, C, R1, R2 = line
            if not follow_black:
                L2_cond = L2 <= 1000 and L2 >= 760
                L1_cond = L1 <= 300 and L1 >= 0
                C_cond = C <= 850 and C >= 600
                R1_cond = R1 <= 1000 and R1 >= 750
                R2_cond = R2 <= 1000 and R2 >= 700
                red_now = L2_cond and L1_cond and C_cond and R1_cond and R2_cond
                if red_now and not red_pattern_seen:
                    red_pattern_seen = True
                    display.fill(0)
                    display.text("red!", 0, 0)
                    display.show()
                    # --- turn left 90° ---
                    turn_speed = 2000  # adjust as needed
                    turn_time_ms = 350  # adjust until it's ~90°
                    motors.set_speeds(-turn_speed, turn_speed)  # left turn
                    time.sleep_ms(turn_time_ms)

                    motors.off()
                    time.sleep_ms(100)

                    # back to normal line-following + normal speed
                    mode = "normal"

                elif not red_now:
                    # left the red area, allow future red detections again
                    red_pattern_seen = False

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

            left = max(min_speed, min(current_max_speed, current_max_speed + pid))
            right = max(min_speed, min(current_max_speed, current_max_speed - pid))

            display.fill(0)
            display.text("M:" + mode, 0, 0)
            display.text("V:" + str(current_max_speed), 0, 10)
            display.show()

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
