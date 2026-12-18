"""Line following and Lab 0x07 IMU-feedback lane-change state machine."""
import math
import utime
import gc 
from array import array
import sys
gc.collect()
from mission3_compiled import mission3_step



(WAIT, LINE_TEST, LANE_FOLLOW_START, LANE_DEPART, LANE_RETURN,
 LANE_FOLLOW_TARGET, GARAGE_ALIGN, DISTANCE_TEST, GARAGE_ADVANCE,
 GARAGE_TURN, GARAGE_DRIVE, GARAGE_RIGHT_TURN,
 GARAGE_WALL_APPROACH, MISSION3_REVERSE_TO_LINE,
 MISSION3_TURN_CW, MISSION3_REACQUIRE_LINE,
 MISSION3_REVERSE_FOLLOW, MISSION3_TURN_CCW,
 MISSION3_CUP_LINE_FOLLOW, MISSION3_CUP_REACQUIRE,
MISSION3_CUP_APPROACH, MISSION3_PUSH_TEST,
MISSION3_RETURN_CROSS, MISSION3_TURN_TO_CP3,
MISSION3_CP3_ADVANCE, 
MISSION3_CP3_SECOND_TURN, MISSION4_LINE_FOLLOW,
MISSION4_GAP_CROSS) = range(28)

MISSION4_LOOP_FOLLOW = 28
MISSION4_EXIT_FOLLOW = 29
MISSION4_EXIT_SEARCH = 30
MISSION4_RIGHT_SEARCH = 31
MISSION4_FINISH_REVERSE = 32
MISSION4_LOOP_ACQUIRE = 33
MISSION4_CP7_TURN = 34

def clamp(value, lower, upper):
    return max(lower, min(upper, value))


def wrap_angle(angle):
    """Wrap an angle to [-pi, pi)."""
    while angle >= math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


class TaskLine:
    """Owns the line sensor and sends velocity setpoints to both wheel tasks."""
    def __init__(self, sensor, imu, line_mailbox, left_mailbox, right_mailbox,
                 period_ms=20, run_duration_ms=60000, log_period_ms=5000, ultrasonic_box=None):
        self.full_run = False
        self.sensor, self.imu = sensor, imu
        self.box, self.left, self.right = line_mailbox, left_mailbox, right_mailbox
        self.ultrasonic = ultrasonic_box
        self.period_ms = period_ms
        self.run_duration_ms, self.log_period_ms = run_duration_ms, log_period_ms
        self.max_samples = run_duration_ms // log_period_ms + 4
        # self.time = array("f", [0] * self.max_samples)
        # self.centroid = array("f", [0] * self.max_samples)
        # self.weight = array("f", [0] * self.max_samples)
        # self.left_sp = array("f", [0] * self.max_samples)
        # self.right_sp = array("f", [0] * self.max_samples)
        # self.psi = array("f", [0] * self.max_samples)
        # self.yaw_rate = array("f", [0] * self.max_samples)
        # self.lateral = array("f", [0] * self.max_samples)
        # self.state_log = array("f", [0] * self.max_samples)
        # self.box["data"] = {"time_ms": self.time, "centroid_mm": self.centroid,
        #                     "total_weight": self.weight,
        #                     "left_setpoint_rad_s": self.left_sp,
        #                     "right_setpoint_rad_s": self.right_sp,
        #                     "psi_rad": self.psi, "yaw_rate_rad_s": self.yaw_rate,
        #                     "lateral_estimate_m": self.lateral,
        #                     "state": self.state_log}


        # Do not reserve line/IMU log memory at startup. A log is created
        # only when a line or lane-change test begins.
        self.box["data"] = None
        self.state = WAIT

        # Provisional checkpoint-dot detection settings.
        self.dot_count = 0
        self.dot_ready = True
        self.dot_detect_threshold = 1.0
        self.dot_clear_threshold = 0.5
        self.mission_start_heading = None 

        # Initial values for the garage-heading correction; tune on the course.
        self.garage_target_heading = None
        self.garage_align_started_ms = None
        self.garage_heading_tolerance_rad = 0.08
        self.garage_turn_speed_rad_s = 6.0
        self.garage_align_timeout_ms = 3000

        # Starting target for a test beginning manually at checkpoint 2.
        self.distance_target_m = 0.319
        self.checkpoint2_target_m = 2.08 
        
        # Command 1: drive 3 inches,
        #  then turn right 90 degrees.
        self.garage_drive_target_m = 0.0844
        self.garage_drive_speed_rad_s = 6.0
        self.garage_drive_timeout_ms = 10000
        self.garage_drive_left = None
        self.garage_drive_right = None
        self.garage_drive_started_ms = None

        self.garage_right_angle_rad = 85 * math.pi / 180 
        self.garage_right_started_ms = None
        self.garage_right_start_heading = None


        self.garage_advance_target_m = 0.1525
        self.garage_advance_speed_rad_s = 6.0
        self.garage_advance_timeout_ms = 5000
        self.garage_advance_started_ms = None
        self.garage_advance_left = None
        self.garage_advance_right = None

        # Initial settings for a clockwise 45-degree turn.
        self.garage_turn_start_heading = None
        self.garage_turn_started_ms = None
        self.garage_turn_angle_rad = 25 * math.pi / 180 
        self.garage_turn_timeout_ms = 5000
        self.garage_right_timeout_ms = 25000

        # Provisional ultrasonic stop threshold; tune against the garage wall.
        self.wall_stop_pulse_us = 400
        self.wall_approach_speed_rad_s = 6.0
        self.wall_last_sample_id = None
        self.wall_close_count = 0
        self.lane_depart_started_ms = 0

        # Reserve the garage-approach fields during startup.
        self.wall_approach_start_left = 0.0
        self.wall_approach_start_right = 0.0
        self.wall_approach_started_ms = 0
        self.wall_encoder_approach_done = False
        self.wall_approach_heading = 0.0


        self.distance_timeout_ms = 10000
        self.distance_start_left = None
        self.distance_start_right = None

        self.mission3_follow_left = 0.0
        self.mission3_follow_right = 0.0
        self.mission3_follow_started_ms = 0

        self.mission3_reacquire_left = 0.0
        self.mission3_reacquire_right = 0.0
        self.mission3_reacquire_started_ms = 0

        self.current_psi = 0.0
        self.current_yaw_rate = 0.0
        self.current_left = 0.0
        self.current_right = 0.0

        self.course_start_left = None
        self.course_start_right = None
        self.mission3_started_ms = 0
        self.mission3_timeout_ms = 8000
        self.mission3_reverse_left_start = None
        self.mission3_reverse_right_start = None
        self.mission3_reverse_speed = 0.0
        self.mission3_turn_start_heading = 0.0
        self.mission3_turn_started_ms = 0

        self.cup_approach_started_ms = 0
        self.cup_approach_left = 0.0
        self.cup_approach_right = 0.0

        self.cup_push_started_ms = 0
        self.cup_push_left = 0.0
        self.cup_push_right = 0.0
        self.cup_push_motors_ready = False

        self.mission4_gap_left = 0.0
        self.mission4_gap_right = 0.0
        self.mission4_gap_started_ms = 0
        self.mission4_line_count = 0

        self.mission4_start_left = 0.0
        self.mission4_start_right = 0.0

        # Create every mission field before motion begins.  This avoids a
        # large instance-dictionary expansion during a maneuver.
        self.base_speed = self.black_threshold = self.depart_delay_ms = 0.0
        self.heading_start = None
        self.index = 0
        self.lane_direction = self.lane_spacing = 0.0
        self.last_log_ms = self.last_update_ms = self.started_ms = 0
        self.lateral_estimate = self.line_kp = self.max_speed = 0.0
        self.maneuver_timeout_ms = 0
        self.mission3_filtered_centroid = 0.0
        self.target_line_count = 0
        self.target_threshold = self.turn_speed = 0.0
        self.wall_last_valid_ms = 0
        self.wall_sensor_ready = False
        self.wheel_radius = self.white_threshold = 0.0
        self.white_cleared = False
        self.yaw_rate_kp = self.yaw_rate_setpoint = self.yaw_sign = 0.0
        self.debug_return_once = False

        # Mission 3/4 helper fields used by mission3_compiled.
        self.m3_nudge_run = None
        self.m3_nudge_started_ms = 0
        self.m3_nudge_left = 0.0
        self.m3_nudge_right = 0.0
        self.m3_nudge_heading = 0.0
        self.m4_last_side = 1
        self.m4_search_dir = 1
        self.m4_search_leg = 1

    def _allocate_log(self):
        """Line data logging is disabled to reserve RAM for the mission."""
        self.box["data"] = None
        gc.collect()
    def _garage_drive_straight(self):
        heading = self.imu.heading_rad(self.yaw_sign)
        error = wrap_angle(self.wall_approach_heading - heading)

        # Limit the correction so both wheels keep moving forward.
        correction = clamp(5.0 * error, -2.0, 2.0)
        speed = self.wall_approach_speed_rad_s

        self._set_wheels(speed - correction, speed + correction)
    def _stop_wheels(self):
        self.left["line_following"] = False
        self.right["line_following"] = False

    def _finish(self, completion):
        self._stop_wheels()
        self.box["sample_count"] = self.index
        self.box["completion"] = completion
        self.box["active"] = False

        # Skip printing the approach log before the automatic garage stage.
        # Other completions and errors still produce their normal logs.
        if self.full_run and completion == "GARAGE_TURN_COMPLETE":
            self.box["data_ready"] = False
        else:
            self.box["data_ready"] = True

        self.state = WAIT

    def _snapshot_settings(self):
        self.base_speed = self.box["base_speed_rad_s"]
        self.line_kp = self.box["kp_line_rad_s_per_mm"]
        self.max_speed = self.box["max_wheel_speed_rad_s"]
        self.yaw_sign = self.box["imu_yaw_sign"]
        self.lane_direction = self.box["lane_direction"]
        self.lane_spacing = self.box["lane_spacing_m"]
        self.turn_speed = self.box["turn_base_speed_rad_s"]
        self.yaw_rate_setpoint = self.box["yaw_rate_setpoint_rad_s"]
        self.yaw_rate_kp = self.box["yaw_rate_kp"]
        self.wheel_radius = self.box["wheel_radius_m"]
        self.white_threshold = self.box["white_total_threshold"]
        self.target_threshold = self.box["target_line_total_threshold"]
        self.black_threshold = self.box["all_black_weight_threshold"]
        self.depart_delay_ms = self.box["departure_delay_ms"]
        self.maneuver_timeout_ms = self.box["maneuver_timeout_ms"]

    def _start(self, now, lane_change, distance_test=False, full_run=False):
        self.box["distance_test_request"] = False
        if self.left["active"] or self.right["active"]:
            self.box["request"] = self.box["lane_request"] = False
            self.box["completion"] = "MOTORS_BUSY"
            self.box["data_ready"] = True
            return
        self.box["request"] = self.box["lane_request"] = False
        self.box["data_ready"] = False
        self.box["active"] = True
        self.box["completion"] = "RUNNING"
        self.index, self.started_ms = 0, now
        self.dot_count = 0 # reset dot counter whenever new line or lane change starts 
        self.dot_ready = True
        self.last_log_ms, self.last_update_ms = now - self.log_period_ms, now
        self.lateral_estimate, self.heading_start = 0.0, None
        self.white_cleared = False
        self.target_line_count = 0
        self._snapshot_settings()
        # record heading before lane change 
        self.mission_start_heading = None
        if lane_change:
            try:
                self.mission_start_heading = self.imu.heading_rad(self.yaw_sign)
            except Exception as error:
                print("Could not read starting heading:", error)
                self._finish("IMU_START_ERROR")
                return
        self._allocate_log()
        self.distance_start_left = None
        self.distance_start_right = None
        self.garage_advance_started_ms = now 
        self.full_run = full_run
        self.course_start_left = None
        self.course_start_right = None
        self._set_wheels(0.0, 0.0)

        self.left["line_following"] = True
        self.right["line_following"] = True

        if distance_test:
            self.state = DISTANCE_TEST
        else:
            self.state = LANE_FOLLOW_START if lane_change else LINE_TEST
        #print("DEBUG: line task started, state =", self.state)

    def _start_mission3(self, now):
        self.box["mission3_request"] = False

        # Reuse the existing line-task setup and log allocation.
        self._start(now, lane_change=False)

        # _start may have declined the request if a motor was busy.
        if self.state != LINE_TEST:
            return

        self.mission3_started_ms = now
        self.mission3_timeout_ms = 8000
        self.mission3_reverse_left_start = None
        self.mission3_reverse_right_start = None
        self.mission3_reverse_speed = 3.0  # rad/s; initial test speed
        self.state = MISSION3_REVERSE_TO_LINE
        print("Mission 3: reversing to find the line.")
    def _start_cup_push_test(self, now):
        self.box["cup_push_test_request"] = False
        self._start(now, lane_change=False)

        # _start may decline the request if a motor is busy.
        if self.state != LINE_TEST:
            return

        self.cup_push_started_ms = now
        self.cup_push_motors_ready = False
        self.state = MISSION3_PUSH_TEST
        print("Cup push test: preparing motors.")
    def _start_garage(self, now):
        self.box["garage_request"] = False

        if self.left["active"] or self.right["active"]:
            print("Garage sequence blocked: motors busy.")
            self.box["completion"] = "MOTORS_BUSY"
            return

        if self.box["data"] is None:
            self._allocate_log()

        self._snapshot_settings()
        self.full_run = False
        self.box["active"] = True
        self.box["data_ready"] = False
        self.box["completion"] = "RUNNING"

        self.index = 0
        self.started_ms = now
        self.last_log_ms = now - self.log_period_ms
        self.lateral_estimate = 0.0

        self.garage_drive_left = None
        self.garage_drive_right = None
        self.garage_drive_started_ms = now

        self._set_wheels(0.0, 0.0)
        self.left["line_following"] = True
        self.right["line_following"] = True
        self.state = GARAGE_DRIVE
    def _set_wheels(self, left_speed, right_speed):
        self.current_left = clamp(left_speed, -self.max_speed, self.max_speed)
        self.current_right = clamp(right_speed, -self.max_speed, self.max_speed)
        self.left["line_setpoint_rad_s"] = self.current_left
        self.right["line_setpoint_rad_s"] = self.current_right

    def _line_control(self, centroid):
        correction = self.line_kp * centroid
        # This sign matches the established Lab 0x06 wiring: +centroid turns left.
        self._set_wheels(self.base_speed + correction, self.base_speed - correction)

    def _motion_estimate(self, now):
        heading = self.imu.heading_rad(self.yaw_sign)
        if self.heading_start is None:
            self.heading_start = heading
        self.current_psi = wrap_angle(heading - self.heading_start)
        self.current_yaw_rate = -self.imu.yaw_rate_rad_s(self.yaw_sign)
        dt_s = utime.ticks_diff(now, self.last_update_ms) / 1000.0
        self.last_update_ms = now
        forward_speed = 0.5 * self.wheel_radius * (
            self.left["measured_velocity_rad_s"] + self.right["measured_velocity_rad_s"])
        self.lateral_estimate += forward_speed * self.current_psi * max(0.0, dt_s)

    def _yaw_control(self, signed_rate):
        correction = self.yaw_rate_kp * (signed_rate - self.current_yaw_rate)
        self._set_wheels(self.turn_speed - correction, self.turn_speed + correction)

    def _log(self, now, centroid, total_weight):
        # Line data logging is disabled; completion messages remain available.
        return True

    def _lane_step(self, now, centroid, total_weight):
        elapsed = utime.ticks_diff(now, self.started_ms)
        if self.state == LANE_FOLLOW_START:
            if centroid is None or total_weight < self.target_threshold:
                self._finish("LINE_LOST_BEFORE_DEPART")
            else:
                self._line_control(centroid)
                # Command 0 uses encoder distance; the standalone lane-change
                # test continues to use the existing time delay.
                if self.full_run:
                    if elapsed >= 12000:
                        print("Initial encoder start:",
                              self.course_start_left, self.course_start_right)

                        print("Initial encoder current:",
                              self.left["position_rad"],
                              self.right["position_rad"])

                        print("Motor FOLLOW updates:",
                              self.box["system"]["left_task"].follow_update_count,
                              self.box["system"]["right_task"].follow_update_count)

                        print("Maximum motor update gaps (us):",
                              self.box["system"]["left_task"].follow_max_gap_us,
                              self.box["system"]["right_task"].follow_max_gap_us)

                        self._finish("INITIAL_DISTANCE_TIMEOUT")
                        return
                    if (self.course_start_left is not None and
                            self.course_start_right is not None):
                        left_delta = (
                            self.left["position_rad"] - self.course_start_left
                        )
                        right_delta = (
                            self.right["position_rad"] - self.course_start_right
                        )
                        distance_m = self.wheel_radius * (
                            left_delta + right_delta
                        ) / 2.0
                        ready_to_depart = distance_m >= 0.25
                    else:
                        ready_to_depart = False
                else:
                    ready_to_depart = elapsed >= self.depart_delay_ms

                if ready_to_depart:
                    self.lane_depart_started_ms = now
                    self.heading_start = self.imu.heading_rad(self.yaw_sign)
                    self.last_update_ms = now
                    self.lateral_estimate = 0.0
                    self.state = LANE_DEPART
                    print("Lane maneuver: departing initial line.")
                    print("Depart yaw rate and wheel setpoints:",
                      self.current_yaw_rate, self.current_left, self.current_right)
                    self.debug_return_once = True
        elif self.state == LANE_DEPART:
            self._motion_estimate(now)
            if total_weight < self.white_threshold:
                self.white_cleared = True
            self._yaw_control(self.lane_direction * self.yaw_rate_setpoint)
            if abs(self.lateral_estimate) >= self.lane_spacing * 0.60:
                self.state = LANE_RETURN
                print("Lane maneuver: returning toward parallel line.")
            elif utime.ticks_diff(now, self.lane_depart_started_ms) >= self.maneuver_timeout_ms:
                self._finish("MANEUVER_TIMEOUT")
        elif self.state == LANE_RETURN:
            self._motion_estimate(now)
            self._yaw_control(-self.lane_direction * self.yaw_rate_setpoint)

            # Require several consecutive valid readings before accepting
            # the target line. Reset the count if a reading is invalid.
            if (self.white_cleared and centroid is not None and
                    total_weight >= self.target_threshold):
                self.target_line_count += 1
            else:
                self.target_line_count = 0

            if self.target_line_count >= 3:
                self.state = LANE_FOLLOW_TARGET
                print("Lane maneuver: target line acquired.")
            elif utime.ticks_diff(now, self.lane_depart_started_ms) >= self.maneuver_timeout_ms:
                self._finish("TARGET_LINE_NOT_FOUND")
        elif self.state == GARAGE_ALIGN:
            heading = self.imu.heading_rad(self.yaw_sign)
            error = wrap_angle(self.garage_target_heading - heading)

            if abs(error) <= self.garage_heading_tolerance_rad:
                self._finish("GARAGE_ALIGNED")
            elif utime.ticks_diff(now, self.garage_align_started_ms) >= self.garage_align_timeout_ms:
                self._finish("GARAGE_ALIGN_TIMEOUT")
            elif error > 0:
                self._set_wheels(-self.garage_turn_speed_rad_s,
                                 self.garage_turn_speed_rad_s)
            else:
                self._set_wheels(self.garage_turn_speed_rad_s,
                                 -self.garage_turn_speed_rad_s)

        else:  
            self._motion_estimate(now)
            if self.sensor.all_black(self.black_threshold):
                self._finish("STOP_BAR")
            elif centroid is None or total_weight < self.target_threshold:
                self._finish("LINE_LOST")
            else:
                self._line_control(centroid)
    def run(self):
        while True:
            now = utime.ticks_ms()
            if self.box["system"]["shutdown"]:
                self.box["full_run_request"] = False
                self.box["garage_request"] = False
                self.box["mission3_request"] = False
                self.box["cup_push_test_request"] = False
                self._stop_wheels()
                self.state = WAIT
            elif self.box["stop_requested"]:
                self.box["stop_requested"] = False
                self.box["request"] = False
                self.box["lane_request"] = False
                self.box["distance_test_request"] = False
                self.box["full_run_request"] = False
                self.box["garage_request"] = False
                self.box["mission3_request"] = False

                if self.state != WAIT:
                    self._finish("TEST_ABORTED")
                else:
                    self._stop_wheels()

            elif self.state == WAIT:
                if self.box["cup_push_test_request"]:
                    self._start_cup_push_test(now)
                elif self.box["mission3_request"]:
                    self._start_mission3(now)
                elif self.box["garage_request"]:
                    self._start_garage(now)
                elif self.box["full_run_request"]:
                    self.box["full_run_request"] = False
                    self._start(now, True, full_run=True)
                elif self.box["distance_test_request"]:
                    self._start(now, False, distance_test=True)
                elif self.box["lane_request"]:
                    self._start(now, True)
                elif self.box["request"]:
                    self._start(now, False)
            else:
                try:
                    if self.state == MISSION3_REACQUIRE_LINE:
                        # This state now reverses by encoder distance;
                        # it does not need a line-sensor reading.
                        centroid, total_weight = None, 0.0
                    else:
                        centroid, total_weight = self.sensor.centroid_mm()
                    # count dots during line test but do not stop romi or start mission 
                    if self.state in (LINE_TEST, LANE_FOLLOW_TARGET): 
                        if self.dot_ready and total_weight >= self.dot_detect_threshold:
                            self.dot_count += 1
                            self.dot_ready = False
                        elif not self.dot_ready and total_weight < self.dot_clear_threshold:
                            self.dot_ready = True
                    self.current_psi = 0.0
                    self.current_yaw_rate = 0.0
                    self.current_left = self.current_right = 0.0
                    if (self.full_run and
                            self.left["active"] and self.right["active"]):
                        if self.course_start_left is None:
                            self.course_start_left = self.left["position_rad"]
                            self.course_start_right = self.right["position_rad"]

                        course_rotation = (
                            (self.left["position_rad"] - self.course_start_left) +
                            (self.right["position_rad"] - self.course_start_right)
                        ) / 2.0

                        if (self.state == LANE_FOLLOW_TARGET and
                                course_rotation >= 59.25):
                            self.distance_start_left = self.left["position_rad"]
                            self.distance_start_right = self.right["position_rad"]
                            self.garage_advance_started_ms = now
                            # print("Mission: checkpoint 2 estimate reached.")
                            # self._finish("CHECKPOINT2_TEST")
                            # yield 0
                            # continue
                            self.state = DISTANCE_TEST
                            print("Mission: checkpoint 2 estimate reached.")
                    if self.state == GARAGE_DRIVE:
                        if utime.ticks_diff(
                                now, self.garage_drive_started_ms
                        ) >= self.garage_drive_timeout_ms:
                            self._finish("GARAGE_DRIVE_TIMEOUT")

                        elif not (self.left["active"] and self.right["active"]):
                            self._set_wheels(0.0, 0.0)

                        else:
                            if self.garage_drive_left is None:
                                self.garage_drive_left = self.left["position_rad"]
                                self.garage_drive_right = self.right["position_rad"]

                            left_delta = (
                                self.left["position_rad"] - self.garage_drive_left
                            )
                            right_delta = (
                                self.right["position_rad"] - self.garage_drive_right
                            )
                            distance_m = self.wheel_radius * (
                                left_delta + right_delta
                            ) / 2.0

                            if distance_m >= self.garage_drive_target_m:
                                self._set_wheels(0.0, 0.0)
                                self.garage_right_start_heading = self.imu.heading_rad(
                                    self.yaw_sign
                                )
                                print("Garage turn start heading (deg):",
                                    self.garage_right_start_heading * 180.0 / math.pi)
                                self.garage_right_started_ms = now
                                self.state = GARAGE_RIGHT_TURN
                            else:
                                self._set_wheels(
                                    self.garage_drive_speed_rad_s,
                                    self.garage_drive_speed_rad_s
                                )
                    elif self.state == GARAGE_RIGHT_TURN:
                        heading = self.imu.heading_rad(self.yaw_sign)
                        turned = wrap_angle(
                            heading - self.garage_right_start_heading
                        )
                        if turned <= (
                                -self.garage_right_angle_rad +
                                self.garage_heading_tolerance_rad):
                            self._set_wheels(0.0, 0.0)

                            print("Garage turn end heading (deg):",
                                heading * 180.0 / math.pi)
                            print("Garage turn change (deg):",
                                turned * 180.0 / math.pi)

                            if self.ultrasonic is None:
                                self._finish("ULTRASONIC_NOT_CONFIGURED")
                            else:
                                self.wall_last_sample_id = self.ultrasonic["sample_id"]
                                self.wall_last_valid_ms = now
                                self.wall_close_count = 0
                                self.wall_sensor_ready = False

                                # Record where the 20-inch approach begins.
                                self.wall_approach_start_left = self.left["position_rad"]
                                self.wall_approach_start_right = self.right["position_rad"]
                                self.wall_approach_started_ms = now
                                self.wall_encoder_approach_done = False
                                self.wall_approach_heading = heading

                                self.state = GARAGE_WALL_APPROACH
                                print("Garage: ultrasonic start sample:",
                                      self.wall_last_sample_id)

                        elif turned > 0.15:
                            self._finish("GARAGE_TURN_WRONG_DIRECTION")

                        elif utime.ticks_diff(
                                now, self.garage_right_started_ms
                        ) >= self.garage_right_timeout_ms:
                            self._finish("GARAGE_TURN_TIMEOUT")

                        else:
                            self._set_wheels(
                                self.garage_turn_speed_rad_s,
                                -self.garage_turn_speed_rad_s
                            )
                    elif self.state == GARAGE_WALL_APPROACH:
                        left_delta = (
                            self.left["position_rad"] -
                            self.wall_approach_start_left
                        )
                        right_delta = (
                            self.right["position_rad"] -
                            self.wall_approach_start_right
                        )
                        forward_m = self.wheel_radius * (
                            left_delta + right_delta
                        ) / 2.0

                        if not self.wall_encoder_approach_done:
                            if not (self.left["active"] and self.right["active"]):
                                self._finish("GARAGE_APPROACH_MOTOR_STOPPED")

                            elif utime.ticks_diff(
                                    now, self.wall_approach_started_ms
                            ) >= 30000:
                                self._finish("GARAGE_APPROACH_DISTANCE_TIMEOUT")

                            elif forward_m >= 0.508:  # 20 inches
                                self._set_wheels(0.0, 0.0)
                                self.wall_encoder_approach_done = True

                                # Require a fresh ultrasonic sample.
                                self.wall_last_sample_id = self.ultrasonic["sample_id"]
                                self.wall_last_valid_ms = now
                                self.wall_sensor_ready = False
                                self.wall_close_count = 0
                                print("Garage: 20-inch approach complete; waiting for ultrasonic.")

                            else:
                                self._garage_drive_straight()

                        elif (self.ultrasonic["valid"] and
                                self.ultrasonic["sample_id"] != self.wall_last_sample_id):
                            self.wall_last_sample_id = self.ultrasonic["sample_id"]
                            self.wall_last_valid_ms = now
                            self.wall_sensor_ready = True

                            if self.ultrasonic["pulse_us"] <= self.wall_stop_pulse_us:
                                self._set_wheels(0.0, 0.0)
                                self.wall_close_count += 1

                                if self.wall_close_count >= 2:
                                    self._finish("GARAGE_SEQUENCE_COMPLETE")
                            else:
                                self.wall_close_count = 0
                                self._garage_drive_straight()

                        elif utime.ticks_diff(now, self.wall_last_valid_ms) >= 500:
                            self._finish("ULTRASONIC_SIGNAL_TIMEOUT")
                            print("Ultrasonic at timeout:", self.ultrasonic)

                        elif not self.wall_sensor_ready:
                            self._set_wheels(0.0, 0.0)
                    elif self.state == DISTANCE_TEST:
                        if utime.ticks_diff(now, self.garage_advance_started_ms) >= self.distance_timeout_ms:
                            self._finish("DISTANCE_TIMEOUT")
                        elif centroid is None or total_weight < self.target_threshold:
                            if self.distance_start_left is None:
                                self._finish("LINE_LOST")
                            else:
                                left_delta = self.left["position_rad"] - self.distance_start_left
                                right_delta = self.right["position_rad"] - self.distance_start_right
                                distance_m = self.wheel_radius * (left_delta + right_delta) / 2.0

                                if distance_m >= 0.19:
                                    print("CP2 line travel time (ms):",
                                          utime.ticks_diff(now, self.garage_advance_started_ms))
                                    self.garage_advance_left = self.left["position_rad"]
                                    self.garage_advance_right = self.right["position_rad"]
                                    self.garage_advance_started_ms = now
                                    self._set_wheels(0.0, 0.0)
                                    self.state = GARAGE_ADVANCE
                                else:
                                    self._finish("LINE_LOST_EARLY")
                        elif not (self.left["active"] and self.right["active"]):
                            self._set_wheels(0.0, 0.0)
                        else:
                            if self.distance_start_left is None:
                                self.distance_start_left = self.left["position_rad"]
                                self.distance_start_right = self.right["position_rad"]

                            left_delta = self.left["position_rad"] - self.distance_start_left
                            right_delta = self.right["position_rad"] - self.distance_start_right
                            distance_m = self.wheel_radius * (left_delta + right_delta) / 2.0

                            if distance_m >= self.distance_target_m:
                                self._finish("DISTANCE_COMPLETE")
                            else:
                                self._line_control(centroid)
                    elif self.state == GARAGE_ADVANCE:
                        left_delta = self.left["position_rad"] - self.garage_advance_left
                        right_delta = self.right["position_rad"] - self.garage_advance_right
                        advance_m = self.wheel_radius * (left_delta + right_delta) / 2.0

                        if advance_m >= self.garage_advance_target_m:
                            print("Garage advance time (ms):",
                                  utime.ticks_diff(now, self.garage_advance_started_ms))
                            self._set_wheels(0.0, 0.0)
                            self.garage_turn_start_heading = self.imu.heading_rad(self.yaw_sign)
                            self.garage_turn_started_ms = now
                            self.state = GARAGE_TURN
                        elif utime.ticks_diff(now, self.garage_advance_started_ms) >= self.garage_advance_timeout_ms:
                            self._finish("GARAGE_ADVANCE_TIMEOUT")
                        else:
                            self._set_wheels(self.garage_advance_speed_rad_s,
                                             self.garage_advance_speed_rad_s)
                    elif self.state == GARAGE_TURN:
                        heading = self.imu.heading_rad(self.yaw_sign)
                        turned = wrap_angle(heading - self.garage_turn_start_heading)

                        if turned <= -self.garage_turn_angle_rad + self.garage_heading_tolerance_rad:
                            print("Garage entrance turn time (ms):",
                                  utime.ticks_diff(now, self.garage_turn_started_ms))
                            self._finish("GARAGE_TURN_COMPLETE")
                        elif turned > 0.15:
                            self._finish("GARAGE_TURN_WRONG_DIRECTION")
                        elif utime.ticks_diff(now, self.garage_turn_started_ms) >= self.garage_turn_timeout_ms:
                            self._finish("GARAGE_TURN_TIMEOUT")
                        else:
                            self._set_wheels(self.garage_turn_speed_rad_s,
                                             -self.garage_turn_speed_rad_s)
                    elif self.state in (
                            MISSION3_REVERSE_TO_LINE, MISSION3_TURN_CW,
                            MISSION3_REACQUIRE_LINE, MISSION3_REVERSE_FOLLOW,
                            MISSION3_TURN_CCW, MISSION3_CUP_REACQUIRE,
                            MISSION3_CUP_LINE_FOLLOW, MISSION3_CUP_APPROACH,
                            MISSION3_PUSH_TEST, MISSION3_RETURN_CROSS,
                            MISSION3_TURN_TO_CP3, MISSION3_CP3_ADVANCE,
                            MISSION3_CP3_SECOND_TURN, MISSION4_LINE_FOLLOW,
                            MISSION4_GAP_CROSS, MISSION4_LOOP_FOLLOW,
                            MISSION4_EXIT_FOLLOW, MISSION4_EXIT_SEARCH,
                            MISSION4_RIGHT_SEARCH, MISSION4_FINISH_REVERSE,
                            MISSION4_LOOP_ACQUIRE, MISSION4_CP7_TURN):
                            mission3_step(self, now, centroid, total_weight)
                    elif self.state == LINE_TEST:
                        if centroid is None or total_weight < self.target_threshold:
                            self._finish("LINE_LOST")
                        else:
                            self._line_control(centroid)
                            if utime.ticks_diff(now, self.started_ms) >= self.run_duration_ms:
                                self._finish("TEST_COMPLETE")

                    
                    else:
                        self._lane_step(now, centroid, total_weight)
                    if self.state != WAIT:
                        self._log(now, centroid, total_weight)
                except Exception as error:
                    self._finish("CONTROL_ERROR")
                    print("Line/IMU control error:", error)
                    sys.print_exception(error)
            yield 0
