"""Mission 3 state transitions for TaskLine."""
import utime
import math

(MISSION3_REVERSE_TO_LINE, MISSION3_TURN_CW, MISSION3_REACQUIRE_LINE,
 MISSION3_REVERSE_FOLLOW, MISSION3_TURN_CCW, MISSION3_CUP_LINE_FOLLOW,
MISSION3_CUP_REACQUIRE, MISSION3_CUP_APPROACH,
MISSION3_PUSH_TEST, MISSION3_RETURN_CROSS,
MISSION3_TURN_TO_CP3, MISSION3_CP3_ADVANCE,
MISSION3_CP3_SECOND_TURN, MISSION4_LINE_FOLLOW,
MISSION4_GAP_CROSS) = range(13, 28)

MISSION4_LOOP_FOLLOW = 28
MISSION4_EXIT_FOLLOW = 29
MISSION4_EXIT_SEARCH = 30
MISSION4_RIGHT_SEARCH = 31
MISSION4_FINISH_REVERSE = 32
MISSION4_LOOP_ACQUIRE = 33
MISSION4_CP7_TURN = 34

print("mission3_compiled v4 loaded")

# Extra travel toward the garage wall before the first turn, so Romi clears
# the pillar on the way out. One grid square = 1 inch.
MISSION3_GARAGE_EXTRA_M = 0.0254

# Loop exit heading, measured clockwise from the heading used to approach CP4A.
# 2*pi = leave the loop when Romi is parallel to the exit line again.
# If Romi still travels past CP4A, lower this; if it stops short, raise it.
MISSION4_LOOP_EXIT_RAD = 2.0 * math.pi

# CP5 -> CP7 line following. The squiggle bends very tightly (about 77 mm
# radius), so the inner wheel must be able to stop or reverse slightly.
MISSION4_FOLLOW_SPEED = 6.0      # wheel rad/s
MISSION4_FOLLOW_GAIN = 1.5       # multiplies line_kp
MISSION4_FOLLOW_MAX_CORR = 4.0   # wheel rad/s

# Travel from where the CP5 line is picked up to CP7, from the track drawing.
MISSION4_CP7_DISTANCE_M = 1.82
# Over the last part, ignore the merging CP8 branch and drive straight.
MISSION4_CP7_STRAIGHT_M = 0.15

# Line-loss recovery: sweep this far each side of the heading where it was lost.
MISSION4_SEARCH_SWEEP_RAD = 1.31  # 75 degrees


def clamp(value, lower, upper):
    return max(lower, min(upper, value))

def wrap_angle(angle):
    while angle >= math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle
def clockwise_turn_step(self, now, start_heading, started_ms,
                        target_rad=1.30, speed=10, timeout_ms=12000):
    """Run one nonblocking update of a clockwise turn."""
    heading = self.imu.heading_rad(self.yaw_sign)
    turned = wrap_angle(heading - start_heading)

    if turned <= -target_rad:
        self._set_wheels(0.0, 0.0)
        return "COMPLETE"

    if turned > 0.20:
        self._set_wheels(0.0, 0.0)
        return "WRONG_DIRECTION"

    if utime.ticks_diff(now, started_ms) >= timeout_ms:
        self._set_wheels(0.0, 0.0)
        return "TIMEOUT"

    self._set_wheels(speed, -speed)
    return "RUNNING"
def mission3_step(self, now, centroid, total_weight): 
    if self.state == MISSION3_REVERSE_TO_LINE:
        if not (self.left["active"] and self.right["active"]):
            self._set_wheels(0.0, 0.0)
            if utime.ticks_diff(now, self.mission3_started_ms) >= self.mission3_timeout_ms:
                self._finish("MISSION3_MOTOR_START_TIMEOUT")

        else:
            self._set_wheels(0.0, 0.0)
            self.mission3_turn_start_heading = self.imu.heading_rad(
                self.yaw_sign
            )
            self.mission3_turn_started_ms = now
            self.state = MISSION3_TURN_CW
            print("Mission 3: starting 90-degree counterclockwise turn.")

    elif self.state == MISSION3_TURN_CW:
        heading = self.imu.heading_rad(self.yaw_sign)
        turned = wrap_angle(
            heading - self.mission3_turn_start_heading
        )

        if turned >= 1.5708:  # 90 degrees counterclockwise
            self._set_wheels(0.0, 0.0)

            self.mission3_reacquire_left = self.left["position_rad"]
            self.mission3_reacquire_right = self.right["position_rad"]
            self.mission3_reacquire_started_ms = now
            self.garage_right_start_heading = heading

            self.state = MISSION3_REACQUIRE_LINE
            print("Mission 3: counterclockwise turn complete; reversing.")

        elif turned < -0.20:
            self._finish("MISSION3_TURN_WRONG_DIRECTION")

        elif utime.ticks_diff(now, self.mission3_turn_started_ms) >= 10000:
            print("Mission 3 turn radians:", turned)
            self._finish("MISSION3_TURN_TIMEOUT")

        else:
            self._set_wheels(-4.0, 4.0)
    elif self.state == MISSION3_REACQUIRE_LINE:
        # Reverse a fixed distance after the first clockwise turn.
        # No line detection is required during this phase.
        left_delta = (
            self.left["position_rad"] -
            self.mission3_reacquire_left
        )
        right_delta = (
            self.right["position_rad"] -
            self.mission3_reacquire_right
        )

        # Average wheel travel; positive means reverse.
        reverse_m = self.wheel_radius * (
            left_delta + right_delta
        ) / 2.0

        if utime.ticks_diff(now, self.mission3_reacquire_started_ms) >= 25000:
            print("Reverse distance at timeout (m):", reverse_m)
            self._finish("MISSION3_REVERSE_DISTANCE_TIMEOUT")

        elif not (self.left["active"] and self.right["active"]):
            self._finish("MISSION3_REVERSE_MOTOR_STOPPED")

        elif reverse_m >= 0.2728:  # meters; about 3 squares
            self._set_wheels(0.0, 0.0)
            self.mission3_turn_start_heading = self.imu.heading_rad(
                self.yaw_sign
            )
            self.mission3_turn_started_ms = now

            # Reuse existing fields to track heading across the ±pi wrap.
            self.cup_approach_left = self.mission3_turn_start_heading
            self.cup_approach_right = 0.0

            self.state = MISSION3_TURN_CCW
            print("Mission 3: reverse distance reached; starting next turn.")

        else:
            heading = self.imu.heading_rad(self.yaw_sign)
            heading_error = wrap_angle(
                self.garage_right_start_heading - heading
            )

            # Small correction to hold the heading during reverse.
            correction = clamp(2.0 * heading_error, -1.0, 1.0)

            self._set_wheels(
                5.0 - correction,
                5.0 + correction
            )

    elif self.state == MISSION3_REVERSE_FOLLOW:
        left_delta = (
            self.left["position_rad"] -
            self.mission3_follow_left
        )
        right_delta = (
            self.right["position_rad"] -
            self.mission3_follow_right
        )
        reverse_m = -self.wheel_radius * (
            left_delta + right_delta
        ) / 2.0

        if utime.ticks_diff(
                now, self.mission3_follow_started_ms
        ) >= 24000:
            self._finish("MISSION3_FOLLOW_TIMEOUT")
        elif reverse_m >= 0.155:
            self._set_wheels(0.0, 0.0)
            self.mission3_turn_start_heading = self.imu.heading_rad(self.yaw_sign)
            self.mission3_turn_started_ms = now
            self.state = MISSION3_TURN_CCW
            print("Mission 3: at cross; starting counterclockwise turn.")
        elif centroid is None or total_weight < self.target_threshold:
            self._finish("MISSION3_REVERSE_LINE_LOST")
        else:
            # Desired heading: 90 degrees clockwise from the heading
            # measured immediately before the first clockwise turn.
            target_heading = wrap_angle(
                self.mission3_turn_start_heading - 1.5708
            )
            heading = self.imu.heading_rad(self.yaw_sign)
            heading_error = wrap_angle(target_heading - heading)

            # Combine line-position and heading corrections.
            # Smooth rapid changes in the line sensor's position reading.
            self.mission3_filtered_centroid = (
                0.8 * self.mission3_filtered_centroid + 0.2 * centroid
            )
            line_correction = 0.05 * self.mission3_filtered_centroid
            heading_correction = 1.0 * heading_error
            correction = clamp(
                line_correction + heading_correction, -0.5, 0.5
            )

            self._set_wheels(
                -5.0 - correction,
                -5.0 + correction
            )

    elif self.state == MISSION3_TURN_CCW:
        heading = self.imu.heading_rad(self.yaw_sign)

        # Accumulate small heading changes so crossing ±pi does not
        # prevent a roughly 180-degree turn from completing.
        heading_step = wrap_angle(
            heading - self.cup_approach_left
        )
        self.cup_approach_left = heading
        self.cup_approach_right += heading_step

        if self.cup_approach_right >= 4.6700:  # Approximately 178 degrees
            self._set_wheels(0.0, 0.0)

            # Save the heading and encoder positions for the cup approach.
            self.mission3_turn_start_heading = heading
            self.cup_approach_left = self.left["position_rad"]
            self.cup_approach_right = self.right["position_rad"]
            self.cup_approach_started_ms = now

            self.state = MISSION3_CUP_APPROACH
            print("Mission 3: turn complete; reversing toward cup.")

        elif self.cup_approach_right < -0.20:
            self._finish("MISSION3_CUP_TURN_WRONG_DIRECTION")

        elif utime.ticks_diff(now, self.mission3_turn_started_ms) >= 25000:
            self._finish("MISSION3_CUP_TURN_TIMEOUT")

        else:
            self._set_wheels(-4.0, 4.0)
    elif self.state == MISSION3_CUP_REACQUIRE:
        left_delta = self.left["position_rad"] - self.mission3_reacquire_left
        right_delta = self.right["position_rad"] - self.mission3_reacquire_right
        reverse_m = -self.wheel_radius * (left_delta + right_delta) / 2.0

        if centroid is not None and total_weight >= self.target_threshold:
            self._set_wheels(0.0, 0.0)
            self.mission3_follow_left = self.left["position_rad"]
            self.mission3_follow_right = self.right["position_rad"]
            self.mission3_follow_started_ms = now
            self.state = MISSION3_CUP_LINE_FOLLOW
            print("Mission 3: cup line found; reverse following.")
        elif reverse_m >= 0.20:
            self._finish("MISSION3_CUP_LINE_NOT_FOUND")
        elif utime.ticks_diff(now, self.mission3_reacquire_started_ms) >= 10000:
            self._finish("MISSION3_CUP_REACQUIRE_TIMEOUT")
        else:
            self._set_wheels(-3.0, -3.0)
    elif self.state == MISSION3_CUP_LINE_FOLLOW:
        left_delta = self.left["position_rad"] - self.mission3_follow_left
        right_delta = self.right["position_rad"] - self.mission3_follow_right
        reverse_m = -self.wheel_radius * (left_delta + right_delta) / 2.0

        if reverse_m >= 0.356:
            self._finish("MISSION3_CUP_LINE_TEST_COMPLETE")
        elif utime.ticks_diff(now, self.mission3_follow_started_ms) >= 30000:
            self._finish("MISSION3_CUP_LINE_TIMEOUT")
        elif centroid is None or total_weight < self.target_threshold:
            self._finish("MISSION3_CUP_LINE_LOST")
        else:
            correction = clamp(0.05 * centroid, -0.3, 0.3)
            self._set_wheels(-5.0 - correction, -5.0 + correction)

    elif self.state == MISSION3_CUP_APPROACH:
        left_delta = (
            self.left["position_rad"] - self.cup_approach_left
        )
        right_delta = (
            self.right["position_rad"] - self.cup_approach_right
        )

        # Positive distance means reverse travel.
        reverse_m = -self.wheel_radius * (
            left_delta + right_delta
        ) / 2.0

        if utime.ticks_diff(now, self.cup_approach_started_ms) >= 30000:
            print("Cup reverse distance at timeout:", reverse_m)
            self._finish("MISSION3_CUP_APPROACH_TIMEOUT")

        elif not (self.left["active"] and self.right["active"]):
            self._finish("MISSION3_CUP_APPROACH_MOTOR_STOPPED")
        # in mission 3 cup approach 
        elif reverse_m >= 0.4064:  # 19.5 inches
            self._set_wheels(0.0, 0.0)

            # Start the forward return from the current wheel positions.
            self.cup_push_left = self.left["position_rad"]
            self.cup_push_right = self.right["position_rad"]
            self.cup_push_started_ms = now

            self.state = MISSION3_RETURN_CROSS
            print("Mission 3: cup distance reached; returning to cross.")

        else:
            heading = self.imu.heading_rad(self.yaw_sign)
            heading_error = wrap_angle(
                self.mission3_turn_start_heading - heading
            )
            correction = clamp(5.0 * heading_error, -2.5, 2.5)

            self._set_wheels(
                -5.0 - correction,
                -5.0 + correction
            )
    elif self.state == MISSION3_PUSH_TEST:
        if utime.ticks_diff(now, self.cup_push_started_ms) >= 25000:
            self._finish("MISSION3_PUSH_TEST_TIMEOUT")

        elif not self.cup_push_motors_ready:
            self._set_wheels(0.0, 0.0)
            if self.left["active"] and self.right["active"]:
                # Capture positions after both motor tasks have started.
                self.cup_push_left = self.left["position_rad"]
                self.cup_push_right = self.right["position_rad"]
                self.cup_push_motors_ready = True
                print("Cup push test: driving forward.")

        elif not (self.left["active"] and self.right["active"]):
            self._finish("MISSION3_PUSH_MOTOR_STOPPED")

        else:
            left_delta = self.left["position_rad"] - self.cup_push_left
            right_delta = self.right["position_rad"] - self.cup_push_right
            forward_m = self.wheel_radius * (left_delta + right_delta) / 2.0

            if forward_m >= 0.348:
                self._set_wheels(0.0, 0.0)
                self.cup_push_left = self.left["position_rad"]
                self.cup_push_right = self.right["position_rad"]
                self.cup_push_started_ms = now
                self.state = MISSION3_RETURN_CROSS
                print("Cup push complete; reversing toward cross.")
            else:
                self._set_wheels(4.0, 4.0)

    elif self.state == MISSION3_RETURN_CROSS:
        left_delta = self.left["position_rad"] - self.cup_push_left
        right_delta = self.right["position_rad"] - self.cup_push_right

        forward_m = self.wheel_radius * (
            left_delta + right_delta
        ) / 2.0

        if utime.ticks_diff(now, self.cup_push_started_ms) >= 30000:
            print("Return distance at timeout:", forward_m)
            self._finish("MISSION3_RETURN_CROSS_TIMEOUT")

        elif not (self.left["active"] and self.right["active"]):
            self._finish("MISSION3_RETURN_MOTOR_STOPPED")
        # in mission 3 return cross
        elif forward_m >= 0.3810:  # 19.5 inches back to the cross
            self._set_wheels(0.0, 0.0)
            self.mission3_turn_start_heading = self.imu.heading_rad(
                self.yaw_sign
            )
            self.mission3_turn_started_ms = now
            self.state = MISSION3_TURN_TO_CP3
            print("Mission 3: returned to cross; turning counterclockwise.")

        else:
            heading = self.imu.heading_rad(self.yaw_sign)
            heading_error = wrap_angle(
                self.mission3_turn_start_heading - heading
            )
            correction = clamp(2.0 * heading_error, -1.0, 1.0)

            self._set_wheels(
                5.0 - correction,
                5.0 + correction
            )

    elif self.state == MISSION3_TURN_TO_CP3:
        heading = self.imu.heading_rad(self.yaw_sign)
        turned = wrap_angle(
            heading - self.mission3_turn_start_heading
        )

        if turned >= 1.5708:  # 90 degrees counterclockwise
            self._set_wheels(0.0, 0.0)

            self.mission3_turn_start_heading = heading

            self.cup_push_left = self.left["position_rad"]
            self.cup_push_right = self.right["position_rad"]
            self.cup_push_started_ms = now

            self.state = MISSION3_CP3_ADVANCE
            print("Mission 3: CCW turn complete; moving five squares.")

        elif turned < -0.20:
            self._finish("MISSION3_CP3_TURN_WRONG_DIRECTION")

        elif utime.ticks_diff(now, self.mission3_turn_started_ms) >= 15000:
            self._finish("MISSION3_CP3_TURN_TIMEOUT")

        else:
            self._set_wheels(-4.0, 4.0)

    elif self.state == MISSION3_CP3_ADVANCE:
        left_delta = self.left["position_rad"] - self.cup_push_left
        right_delta = self.right["position_rad"] - self.cup_push_right
        forward_m = self.wheel_radius * (left_delta + right_delta) / 2.0

        if forward_m >= 0.1520:  # 5.5 inches
            self._set_wheels(0.0, 0.0)
            self.mission3_turn_start_heading = self.imu.heading_rad(self.yaw_sign)
            self.mission3_turn_started_ms = now
            self.state = MISSION3_CP3_SECOND_TURN
            print("Checkpoint 3: advance complete; turning clockwise.")

        elif utime.ticks_diff(now, self.cup_push_started_ms) >= 30000:
            self._finish("MISSION3_CP3_ADVANCE_TIMEOUT")

        elif not (self.left["active"] and self.right["active"]):
            self._finish("MISSION3_CP3_ADVANCE_MOTOR_STOPPED")

        else:
            heading = self.imu.heading_rad(self.yaw_sign)
            heading_error = wrap_angle(
                self.mission3_turn_start_heading - heading
            )
            correction = clamp(2.0 * heading_error, -1.0, 1.0)

            self._set_wheels(
                5.0 - correction,
                5.0 + correction
            )


    elif self.state == MISSION3_CP3_SECOND_TURN:
        heading = self.imu.heading_rad(self.yaw_sign)
        turned = wrap_angle(
            heading - self.mission3_turn_start_heading
        )

        if turned <= -1.6144:  # 90 degrees counterclockwise
            self._set_wheels(0.0, 0.0)

            self.mission4_start_left = self.left["position_rad"]
            self.mission4_start_right = self.right["position_rad"]
            self.cup_push_started_ms = now

            # Hold the heading reached after the CP3 turn.
            self.mission3_turn_start_heading = heading
            self.mission3_filtered_centroid = heading

            self.state = MISSION4_LINE_FOLLOW
            print("Checkpoint 3: CCW turn complete; driving toward loop.")

        elif turned > 0.20:
            self._finish("MISSION3_CP3_SECOND_TURN_WRONG_DIRECTION")

        elif utime.ticks_diff(now, self.mission3_turn_started_ms) >= 15000:
            self._finish("MISSION3_CP3_SECOND_TURN_TIMEOUT")

        else:
            # Counterclockwise turn.
            self._set_wheels(4.0, -4.0)


    elif self.state == MISSION4_LINE_FOLLOW:
        left_delta = (
            self.left["position_rad"] - self.mission4_start_left
        )
        right_delta = (
            self.right["position_rad"] - self.mission4_start_right
        )

        forward_m = self.wheel_radius * (
            left_delta + right_delta
        ) / 2.0

        if utime.ticks_diff(now, self.cup_push_started_ms) >= 30000:
            print("Distance toward loop at timeout:", forward_m)
            self._finish("MISSION4_LOOP_DISTANCE_TIMEOUT")

        elif not (self.left["active"] and self.right["active"]):
            self._finish("MISSION4_LOOP_MOTOR_STOPPED")

        elif forward_m >= 0.4699:  # 18.5 inches
            self._set_wheels(0.0, 0.0)

            # Start an IMU-limited left search for the loop line.
            self.mission3_turn_start_heading = self.imu.heading_rad(
                self.yaw_sign
            )
            self.mission4_gap_started_ms = now
            self.target_line_count = 0

            self.state = MISSION4_LOOP_ACQUIRE
            print("Mission 4: searching left for loop line.")

        else:
            # Hold the heading reached at the end of the clockwise turn.
            heading = self.imu.heading_rad(self.yaw_sign)
            heading_error = wrap_angle(
                self.mission3_turn_start_heading - heading
            )
            correction = clamp(7.0 * heading_error, -3.5, 3.5)

            self._set_wheels(
                5.0 - correction,
                5.0 + correction
            )

    elif self.state == MISSION4_LOOP_ACQUIRE:
        elapsed = utime.ticks_diff(now, self.mission4_gap_started_ms)

        if elapsed >= 10000:
            self._finish("MISSION4_LOOP_ENTRY_TIMEOUT")

        elif not (self.left["active"] and self.right["active"]):
            self._finish("MISSION4_LOOP_MOTOR_STOPPED")

        elif self.target_line_count == 0:
            heading = self.imu.heading_rad(self.yaw_sign)
            turned = wrap_angle(
                heading - self.mission3_turn_start_heading
            )

            if turned > 0.20:
                self._finish("MISSION4_LOOP_SEARCH_WRONG_DIRECTION")

            elif turned <= -0.4363:  # 70 degrees clockwise
                self._set_wheels(0.0, 0.0)
                self.mission3_turn_start_heading = heading
                self.mission4_start_left = self.left["position_rad"]
                self.mission4_start_right = self.right["position_rad"]
                self.mission4_gap_started_ms = now
                self.target_line_count = -1

            else:
                self._set_wheels(3.0, -3.0)

        elif self.target_line_count == -1:
            left_delta = self.left["position_rad"] - self.mission4_start_left
            right_delta = self.right["position_rad"] - self.mission4_start_right
            distance = self.wheel_radius * (left_delta + right_delta) / 2.0

            if ((distance >= 0.0254 and
     centroid is not None and total_weight >= self.target_threshold)
        or distance >= 0.1651):  # Two inches
                self._set_wheels(0.0, 0.0)
                self.mission3_turn_start_heading = self.imu.heading_rad(
                    self.yaw_sign
                )
                self.mission4_gap_started_ms = now
                self.target_line_count = -2
            else:
                heading = self.imu.heading_rad(self.yaw_sign)
                error = wrap_angle(self.mission3_turn_start_heading - heading)
                correction = clamp(2.0 * error, -1.0, 1.0)
                self._set_wheels(5.0 - correction, 5.0 + correction)

        elif self.target_line_count == -6:
            # Correct 10 degrees clockwise at CP4A.
            heading = self.imu.heading_rad(self.yaw_sign)
            turned = wrap_angle(heading - self.mission3_turn_start_heading)

            if turned > 0.20:
                self._finish("MISSION4_LOOP_SEARCH_WRONG_DIRECTION")
            elif turned <= -0.9599:  # 10 degrees clockwise
                self._set_wheels(0.0, 0.0)
                self.mission4_gap_started_ms = now
                self.target_line_count = -2
            else:
                self._set_wheels(2.0, -2.0)

        else:
            self._set_wheels(0.0, 0.0)

            if elapsed >= 2000:
                self._finish("MISSION4_LOOP_LINE_NOT_FOUND")
            elif centroid is not None and total_weight >= self.target_threshold:
                self.target_line_count -= 1
                if self.target_line_count <= -5:
                    self.mission4_start_left = self.left["position_rad"]
                    self.mission4_start_right = self.right["position_rad"]
                    self.cup_push_started_ms = now
                    self.target_line_count = 0

                    # Track rotation around the loop from the CP4A approach
                    # heading (saved in mission3_filtered_centroid), so the
                    # entry turn is counted and the exit point does not depend
                    # on where the loop line was picked up.
                    heading = self.imu.heading_rad(self.yaw_sign)
                    self.cup_approach_left = heading
                    self.cup_approach_right = -wrap_angle(
                        heading - self.mission3_filtered_centroid
                    )

                    self.state = MISSION4_LOOP_FOLLOW
                    print("Mission 4: loop line found; starting loop.")
            else:
                self.target_line_count = -2
    elif self.state == MISSION4_LOOP_FOLLOW:
        heading = self.imu.heading_rad(self.yaw_sign)

        # Clockwise heading changes accumulate as a positive amount.
        step = wrap_angle(heading - self.cup_approach_left)
        self.cup_approach_left = heading
        self.cup_approach_right -= step

        if utime.ticks_diff(now, self.cup_push_started_ms) >= 120000:
            self._finish("MISSION4_LOOP_TIMEOUT")

        elif not (self.left["active"] and self.right["active"]):
            self._finish("MISSION4_LOOP_MOTOR_STOPPED")

        elif self.cup_approach_right >= MISSION4_LOOP_EXIT_RAD:
            self._set_wheels(0.0, 0.0)
            self.mission4_gap_started_ms = now
            self.target_line_count = 0
            self.state = MISSION4_EXIT_SEARCH
            print("Mission 4: loop rotation reached; aligning for exit.")

        elif centroid is None or total_weight < self.target_threshold:
            self.target_line_count += 1
            if self.target_line_count >= 15:
                self._set_wheels(0.0, 0.0)
                self.mission3_turn_start_heading = heading
                self.mission4_gap_started_ms = now
                self.m4_search_dir = self.m4_last_side
                self.m4_search_leg = 1
                self.m3_nudge_run = True  # Search belongs to the loop
                self.target_line_count = 0
                self.state = MISSION4_RIGHT_SEARCH
                print("Mission 4: loop line lost; searching.")
            else:
                self._set_wheels(2.0, 2.0)

        else:
            self.target_line_count = 0
            if centroid != 0:
                self.m4_last_side = 1 if centroid > 0 else -1

            correction = clamp(
                self.line_kp * centroid + 0.8,
                -2.0,
                2.0
            )
            self._set_wheels(
                5.0 + correction,
                5.0 - correction
            )

    elif self.state == MISSION4_GAP_CROSS:
        left_delta = self.left["position_rad"] - self.mission4_gap_left
        right_delta = self.right["position_rad"] - self.mission4_gap_right

        distance = self.wheel_radius * (left_delta + right_delta) / 2.0
        line_seen = (
            centroid is not None and
            total_weight >= self.target_threshold
        )

        if utime.ticks_diff(now, self.mission4_gap_started_ms) >= 20000:
            self._finish("MISSION4_GAP_TIMEOUT")

        elif not (self.left["active"] and self.right["active"]):
            self._finish("MISSION4_GAP_MOTOR_STOPPED")

        elif self.target_line_count == -1:
            # Recovery phase 1: turn 20 degrees clockwise.
            heading = self.imu.heading_rad(self.yaw_sign)
            turned = wrap_angle(
                heading - self.mission3_turn_start_heading
            )

            if turned < -0.20:
                self._finish("MISSION4_CP5_TURN_WRONG_DIRECTION")

            elif turned >= 0.4363:  # 20 degrees clockwise
                self._set_wheels(0.0, 0.0)

                # Record the new heading and position for a short search.
                self.mission3_turn_start_heading = heading
                self.mission4_start_left = self.left["position_rad"]
                self.mission4_start_right = self.right["position_rad"]
                self.mission4_gap_started_ms = now
                self.mission4_line_count = 0
                self.target_line_count = -2

            else:
                self._set_wheels(-2.0, 2.0)

        elif self.target_line_count == -2:
            # Recovery phase 2: look for the line while moving forward,
            # for at most one 1-inch square.
            if line_seen:
                self._set_wheels(0.0, 0.0)
                self.mission4_line_count += 1

                if self.mission4_line_count >= 3:
                    # CP7 distance starts at the actual line pickup.
                    self.mission4_start_left = self.left["position_rad"]
                    self.mission4_start_right = self.right["position_rad"]
                    self.dot_ready = True
                    self.target_line_count = 0
                    self.m4_last_side = 1
                    self.state = MISSION4_EXIT_FOLLOW
                    print("Checkpoint 5: line found after CW recovery.")

            else:
                self.mission4_line_count = 0

                left_recovery = (
                    self.left["position_rad"] - self.mission4_start_left
                )
                right_recovery = (
                    self.right["position_rad"] - self.mission4_start_right
                )
                recovery_m = self.wheel_radius * (
                    left_recovery + right_recovery
                ) / 2.0

                if recovery_m >= 0.0254:
                    self._finish("MISSION4_CP5_RECOVERY_LINE_NOT_FOUND")
                else:
                    heading = self.imu.heading_rad(self.yaw_sign)
                    error = wrap_angle(
                        self.mission3_turn_start_heading - heading
                    )
                    correction = clamp(2.0 * error, -1.0, 1.0)
                    self._set_wheels(
                        2.0 - correction,
                        2.0 + correction
                    )

        elif distance >= 0.1524 and line_seen:
            # Normal line pickup after crossing the gap.
            self._set_wheels(0.0, 0.0)
            self.target_line_count += 1

            if self.target_line_count >= 3:
                self.mission4_start_left = self.left["position_rad"]
                self.mission4_start_right = self.right["position_rad"]
                self.dot_ready = True
                self.target_line_count = 0
                self.m4_last_side = 1
                self.state = MISSION4_EXIT_FOLLOW
                print("Checkpoint 5: exit line found; following toward CP6.")

        elif distance >= 0.3048:
            # No line at the normal distance limit: start CW recovery.
            self._set_wheels(0.0, 0.0)
            self.mission3_turn_start_heading = self.imu.heading_rad(
                self.yaw_sign
            )
            self.mission4_gap_started_ms = now
            self.target_line_count = -1
            print("Checkpoint 5: line not found; turning 20 degrees CW.")

        else:
            self.target_line_count = 0
            heading = self.imu.heading_rad(self.yaw_sign)
            error = wrap_angle(self.mission3_turn_start_heading - heading)
            correction = clamp(2.0 * error, -1.0, 1.0)
            self._set_wheels(3.0 - correction, 3.0 + correction)


    elif self.state == MISSION4_EXIT_SEARCH:
        if utime.ticks_diff(now, self.mission4_gap_started_ms) >= 10000:
            self._finish("MISSION4_EXIT_SEARCH_TIMEOUT")
        elif not (self.left["active"] and self.right["active"]):
            self._finish("MISSION4_GAP_MOTOR_STOPPED")
        else:
            heading = self.imu.heading_rad(self.yaw_sign)
            exit_heading = wrap_angle(self.mission3_filtered_centroid - 0.1745)
            error = wrap_angle(exit_heading - heading)
            if abs(error) <= 0.08:
                self._set_wheels(0.0, 0.0)
                self.mission3_turn_start_heading = exit_heading
                self.mission4_gap_left = self.left["position_rad"]
                self.mission4_gap_right = self.right["position_rad"]
                self.mission4_gap_started_ms = now
                self.target_line_count = 0
                self.state = MISSION4_GAP_CROSS
                print("Mission 4: aligned; crossing toward CP5.")
            elif error > 0:
                self._set_wheels(-2.0, 2.0)
            else:
                self._set_wheels(2.0, -2.0)

    elif self.state == MISSION4_EXIT_FOLLOW:
        left_delta = self.left["position_rad"] - self.mission4_start_left
        right_delta = self.right["position_rad"] - self.mission4_start_right

        # Estimated travel from the CP5 line pickup, in meters.
        cp7_distance_m = self.wheel_radius * (left_delta + right_delta) / 2.0

        heading = self.imu.heading_rad(self.yaw_sign)
        # The line at CP7 points opposite to the CP4A approach heading.
        cp7_heading = wrap_angle(self.mission3_filtered_centroid + math.pi)
        cp7_error = wrap_angle(cp7_heading - heading)

        line_seen = (centroid is not None and
                     total_weight >= self.target_threshold)

        if cp7_distance_m >= MISSION4_CP7_DISTANCE_M:
            self._set_wheels(0.0, 0.0)
            # Nose 45 degrees clockwise (seen from above) from the CP7 line,
            # which points the rear of Romi at CP8.
            self.mission3_turn_start_heading = heading
            self.mission4_gap_started_ms = now
            self.state = MISSION4_CP7_TURN
            print("Checkpoint 7 reached; turning clockwise.")

        elif (cp7_distance_m >=
                MISSION4_CP7_DISTANCE_M - MISSION4_CP7_STRAIGHT_M
                and abs(cp7_error) <= 0.35):
            correction = clamp(2.0 * cp7_error, -1.0, 1.0)
            self._set_wheels(
                MISSION4_FOLLOW_SPEED - correction,
                MISSION4_FOLLOW_SPEED + correction
            )

        elif line_seen:
            self.target_line_count = 0
            if centroid != 0:
                self.m4_last_side = 1 if centroid > 0 else -1
            correction = clamp(
                MISSION4_FOLLOW_GAIN * self.line_kp * centroid,
                -MISSION4_FOLLOW_MAX_CORR,
                MISSION4_FOLLOW_MAX_CORR
            )
            self._set_wheels(
                MISSION4_FOLLOW_SPEED + correction,
                MISSION4_FOLLOW_SPEED - correction
            )

        else:
            # Confirm the line is lost before deciding what to do.
            self.target_line_count += 1

            if self.target_line_count >= 3:
                self._set_wheels(0.0, 0.0)
                self.mission4_gap_started_ms = now
                self.target_line_count = 0

                if cp7_distance_m >= 1.50:
                    # Within two inches of the estimated CP7:
                    # turn 45 degrees clockwise from the current heading.
                    self.mission3_turn_start_heading = heading
                    self.state = MISSION4_CP7_TURN
                    print("Checkpoint 7: turning clockwise.")
                else:
                    # Earlier on the course, recover the line.
                    self.mission3_turn_start_heading = heading
                    self.m4_search_dir = self.m4_last_side
                    self.m4_search_leg = 1
                    self.m3_nudge_run = False
                    self.state = MISSION4_RIGHT_SEARCH
                    print("Mission 4: line lost at (m):", cp7_distance_m)

    elif self.state == MISSION4_RIGHT_SEARCH:
        # Sweep toward the side where the line was last seen, then the other.
        heading = self.imu.heading_rad(self.yaw_sign)

        # Positive = turned toward the first search side.
        swept = -self.m4_search_dir * wrap_angle(
            heading - self.mission3_turn_start_heading)

        if utime.ticks_diff(now, self.mission4_gap_started_ms) >= 10000:
            self._finish("MISSION4_SEARCH_TIMEOUT")

        elif not (self.left["active"] and self.right["active"]):
            self._finish("MISSION4_LOOP_MOTOR_STOPPED")

        elif centroid is not None and total_weight >= self.target_threshold:
            self._set_wheels(0.0, 0.0)
            self.target_line_count = 0

            if self.m3_nudge_run:
                # Include the search turn in the loop-heading count.
                self.cup_approach_right -= wrap_angle(
                    heading - self.cup_approach_left
                )
                self.cup_approach_left = heading
                self.m3_nudge_run = False
                self.state = MISSION4_LOOP_FOLLOW
                print("Mission 4: loop line found; resuming loop.")
            else:
                self.state = MISSION4_EXIT_FOLLOW
                print("Mission 4: line found; resuming line following.")
        else:
            if self.m4_search_leg == 1 and swept >= MISSION4_SEARCH_SWEEP_RAD:
                self.m4_search_leg = -1

            if self.m4_search_leg == -1 and swept <= -MISSION4_SEARCH_SWEEP_RAD:
                self._finish("MISSION4_SEARCH_LINE_NOT_FOUND")
            else:
                # (+, -) turns clockwise.
                turn = 2.0 * self.m4_search_dir * self.m4_search_leg
                self._set_wheels(turn, -turn)

    elif self.state == MISSION4_CP7_TURN:
        heading = self.imu.heading_rad(self.yaw_sign)
        turned = wrap_angle(heading - self.mission3_turn_start_heading)

        if turned <= -0.7854:  # 45 degrees clockwise
            self._set_wheels(0.0, 0.0)
            self.mission4_start_left = self.left["position_rad"]
            self.mission4_start_right = self.right["position_rad"]
            self.mission4_gap_started_ms = now

            # Hold the heading actually reached during the reverse.
            self.mission3_turn_start_heading = heading
            self.state = MISSION4_FINISH_REVERSE
            print("Checkpoint 7: reversing toward checkpoint 8.")

        elif turned > 0.20:
            self._finish("MISSION4_CP7_TURN_WRONG_DIRECTION")

        elif utime.ticks_diff(now, self.mission4_gap_started_ms) >= 15000:
            self._finish("MISSION4_CP7_TURN_TIMEOUT")

        else:
            self._set_wheels(2.0, -2.0)


    elif self.state == MISSION4_FINISH_REVERSE:
        left_delta = (
            self.left["position_rad"] - self.mission4_start_left
        )
        right_delta = (
            self.right["position_rad"] - self.mission4_start_right
        )

        # Positive distance means reverse travel.
        reverse_m = -self.wheel_radius * (
            left_delta + right_delta
        ) / 2.0

        if utime.ticks_diff(now, self.mission4_gap_started_ms) >= 30000:
            print("Final reverse distance at timeout:", reverse_m)
            self._finish("MISSION4_FINISH_REVERSE_TIMEOUT")

        elif not (self.left["active"] and self.right["active"]):
            self._finish("MISSION4_FINISH_MOTOR_STOPPED")

        elif reverse_m >= 0.4318:  # 16.5 inches
            self._set_wheels(0.0, 0.0)
            print("Mission 4: finish distance reached.")
            self._finish("MISSION4_FINISH_COMPLETE")

        else:
            # Hold the heading that points the rear at checkpoint 8.
            heading = self.imu.heading_rad(self.yaw_sign)
            heading_error = wrap_angle(
                self.mission3_turn_start_heading - heading
            )
            correction = clamp(2.0 * heading_error, -1.0, 1.0)

            self._set_wheels(
                -5.0 - correction,
                -5.0 + correction
            )
