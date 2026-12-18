"""Owns one motor/encoder pair for Lab 0x05 tests and Lab 0x06 following."""
import utime
import gc
from array import array

WAIT, TEST, FOLLOW = range(3)


class TaskMotor:
    def __init__(self, motor, encoder, controller, mailbox, supply_voltage,
                 period_ms=5, test_duration_ms=2000):
        self.motor, self.encoder, self.controller = motor, encoder, controller
        self.mailbox, self.supply_voltage = mailbox, supply_voltage
        self.period_ms, self.test_duration_ms = period_ms, test_duration_ms
        self.log_period_ms = 20
        self.max_samples = test_duration_ms // self.log_period_ms + 2

        # Do not reserve two large Lab 0x05 data logs at boot. The line/IMU
        # controller needs that RAM. These arrays are created only if the user
        # explicitly starts an individual wheel-response test.
        self.time = self.setpoint = self.velocity = None
        self.voltage = self.duty = None
        mailbox["data"] = None
        self.state = WAIT

        # Load and allocate the observer only when it is selected at startup.
        # Encoder-only operation avoids ulab matrices and per-update arrays.
        self.xhat = None
        self.Ao = self.Bo = None
        self.observer_velocity = 0.0
        self.observer_velocity_for_log = 0.0
        if mailbox["use_observer"]:
            global np
            from ulab import numpy as np
            self.xhat = np.array([0.0, 0.0, 0.0])
            self.Ao = np.array([
                [0.90483741803596, -23.0497636365473, 0.00475812909820202],
                [0.00475812909820202, 0.384557206519724, 0.0000120935450898989],
                [0.0, -710.136401202251, 1.0],
            ])
            self.Bo = np.array([
                [0.223632067615495, 23.0497636365473],
                [0.00056839661922525, 0.615442793480276],
                [0.0, 710.136401202251],
            ])

        self.observer_velocity_log = None 

        # Diagnostic: time between FOLLOW control updates, in microseconds.
        self.follow_last_us = None
        self.follow_max_gap_us = 0
        self.follow_update_count = 0
        self.follow_gaps_over_10ms = 0 


    def _allocate_test_log(self):
        """Allocate the finite wheel-test log only when that test is requested."""
        if self.time is not None: 
            return 
        gc.collect()
        self.time = array("f", [0] * self.max_samples)
        self.setpoint = array("f", [0] * self.max_samples)
        self.velocity = array("f", [0] * self.max_samples)
        self.observer_velocity_log = array("f", [0] * self.max_samples) 
        self.voltage = array("f", [0] * self.max_samples)
        self.duty = array("f", [0] * self.max_samples)
        self.mailbox["data"] = {"time_ms": self.time, "setpoint_rad_s": self.setpoint,
                                "velocity_rad_s": self.velocity,
                                "voltage_limited_V": self.voltage,
                                "duty_percent": self.duty, 
                                "observer_velocity_rad_s": self.observer_velocity_log,}

    def disable_motor(self):
        self.motor.set_effort(0)
        self.motor.disable()
        self.mailbox["active"] = False


    ## compute estimated velocity 
    def _update_observer(self, volts):
        """Update the Lab 9 observer without changing controller feedback."""
        theta = self.encoder.get_position()
        w = np.array([volts, theta])

        self.xhat = np.dot(self.Ao, self.xhat) + np.dot(self.Bo, w)
        self.observer_velocity = float(self.xhat[0])

    def _control(self, setpoint):
        self.encoder.update()
        self.mailbox["position_rad"] = self.encoder.get_position()
        measured = self.encoder.get_velocity()

        self.mailbox["measured_velocity_rad_s"] = measured
        #_, volts = self.controller.update(setpoint, measured)
        #_, volts = self.controller.update(setpoint, self.observer_velocity)
        self.observer_velocity_for_log = self.observer_velocity
        feedback_velocity = (
            self.observer_velocity if self.mailbox["use_observer"] else measured
        )
        _, volts = self.controller.update(setpoint, feedback_velocity)
        if self.mailbox["use_observer"]:
            if self.xhat is None:
                raise RuntimeError("Observer must be enabled before TaskMotor is created")
            self._update_observer(volts)
        duty = 100.0 * volts / self.supply_voltage
        self.motor.set_effort(duty)
        return measured, volts, duty

    def _start_test(self, now):
        self._allocate_test_log()
        self.mailbox["request"] = False
        self.mailbox["active"] = True
        self.mailbox["data_ready"] = False
        self.mailbox["completion"] = "RUNNING"
        self.index, self.started_ms = 0, now
        # log at most once every 5 ms 
        self.last_log_ms = now - self.log_period_ms
        self.mode = self.mailbox["mode"]
        self.test_duty = self.mailbox["duty_cycle"]
        self.test_setpoint = self.mailbox["velocity_setpoint"]
        self.controller.kp = self.mailbox["kp"]
        self.controller.ki_s = self.mailbox["ki_s"]
        self.controller.v_min, self.controller.v_max = -self.supply_voltage, self.supply_voltage
        self.controller.reset()
        self.encoder.zero()
        # reset observer whenvever new motor run starts 
        if self.xhat is not None:
            self.xhat[0] = 0.0
            self.xhat[1] = 0.0
            self.xhat[2] = 0.0
        self.observer_velocity_for_log = 0.0
        self.observer_velocity = 0.0
        self.motor.enable()
        self.state = TEST

    def _finish_test(self, result):
        self.disable_motor()
        self.mailbox["sample_count"] = self.index
        self.mailbox["completion"] = result
        self.mailbox["data_ready"] = True
        self.state = WAIT

    def _start_following(self):

        self.follow_last_us = None
        self.follow_max_gap_us = 0
        self.follow_update_count = 0
        self.follow_gaps_over_10ms = 0 

        self.controller.kp = self.mailbox["kp"]
        self.controller.ki_s = self.mailbox["ki_s"]
        self.controller.v_min, self.controller.v_max = -self.supply_voltage, self.supply_voltage
        self.controller.reset()
        self.encoder.zero()

        self.mailbox["position_rad"] = 0.0
        # reset observer whenever a new motor run starts 
        if self.xhat is not None:
            self.xhat[0] = 0.0
            self.xhat[1] = 0.0
            self.xhat[2] = 0.0
        self.observer_velocity_for_log = 0.0
        self.observer_velocity = 0.0
        self.mailbox["measured_velocity_rad_s"] = 0.0
        self.motor.enable()
        self.mailbox["active"] = True
        self.state = FOLLOW

    def run(self):
        while True:
            now = utime.ticks_ms()
            if self.mailbox["system"]["shutdown"]:
                self.disable_motor()
                self.state = WAIT
            elif self.state == WAIT:
                if self.mailbox["line_following"]:
                    self._start_following()
                elif self.mailbox["request"]:
                    self._start_test(now)
            elif self.state == FOLLOW:
                if not self.mailbox["line_following"]:
                    self.disable_motor()
                    self.state = WAIT
                else:
                    now_us = utime.ticks_us()
                    if self.follow_last_us is not None:
                        gap_us = utime.ticks_diff(now_us, self.follow_last_us)
                        if gap_us > self.follow_max_gap_us:
                            self.follow_max_gap_us = gap_us
                        if gap_us > 10000: 
                            self.follow_gaps_over_10ms += 1
                    self.follow_last_us = now_us
                    self.follow_update_count += 1

                    self._control(self.mailbox["line_setpoint_rad_s"])
            else:  # finite Lab 0x05 response capture
                elapsed = utime.ticks_diff(now, self.started_ms)
                if self.mode == "OPEN":
                    self.encoder.update()
                    velocity = self.encoder.get_velocity()
                    duty = self.test_duty
                    volts = duty * self.supply_voltage / 100.0
                    self.motor.set_effort(duty)
                    setpoint = 0.0
                else:
                    velocity, volts, duty = self._control(self.test_setpoint)
                    setpoint = self.test_setpoint
                if utime.ticks_diff(now, self.last_log_ms) >= self.log_period_ms:
                    self.last_log_ms = now
                    if self.index < self.max_samples:
                        i = self.index
                        self.time[i], self.setpoint[i] = elapsed, setpoint
                        self.velocity[i], self.voltage[i], self.duty[i] = velocity, volts, duty # finite test logging 
                        self.observer_velocity_log[i] = self.observer_velocity_for_log
                        self.index += 1
                    else:
                        self._finish_test("FAILED_BUFFER_FULL")
                if elapsed >= self.test_duration_ms:
                    self._finish_test("TEST_COMPLETE")
            yield 0
