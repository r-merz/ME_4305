"""Lab 0x07 application: line following plus BNO055 lane change and stop bar."""

import gc
gc.collect()
from taskline_compiled import TaskLine


from pyb import Pin, Timer
import cotask
from ClosedLoop import ClosedLoop
from encoder import Encoder
from imu import BNO055
from linesensor import LineSensor
from motor import MotorDriver
from taskmotor_device import TaskMotor
from taskuser_device import TaskUser
from taskmission_device import TaskMission
from taskultrasonic import TaskUltrasonic


BATTERY_VOLTAGE = 9.0  # Replace with a measured value before powered tests.
MOTOR_PERIOD_MS = 5
LINE_PERIOD_MS = 20
USER_PERIOD_MS = 10

# With the installed orientation, a physical left turn prints a negative raw
# gyro Z rate. Keep that convention so it agrees with this Romi's wheel-turn
# convention (lane_direction=-1 below is a physical left departure).
IMU_YAW_SIGN = -1
IMU_MOUNTING = "BNO055 labels up, VIN edge toward power switch." 

def wheel_mailbox(label, system):
    return {"label": label, "system": system, "request": False, "active": False,
            "data_ready": False, "samples_count": 0, "completion": "IDLE", "data": None,
            "mode": "P", "duty_cycle": 20.0, "velocity_setpoint": 3.0, "kp": 0.70, "ki_s": 0.00, "use_observer": False, # disable integral action and switch controller feedback back to encoder-difference velocity
            "line_following": False, "line_setpoint_rad_s": 0.0,
            "measured_velocity_rad_s": 0.0, 
            "position_rad": 0.0}


def line_mailbox(system):
    return {"system": system, "request": False, "lane_request": False,
            "distance_test_request": False, 
            "full_run_request": False,
            "garage_request": False,
            "mission3_request": False,
            "cup_push_test_request": False,
            "stop_requested": False, "active": False, "data_ready": False,
            "sample_count": 0, "completion": "IDLE", "data": None,
            # Established Lab 0x06 controller settings.
            "base_speed_rad_s": 10.0, "kp_line_rad_s_per_mm": 0.30,
            "max_wheel_speed_rad_s": 10.0,
            # Lab 0x07 lane-change defaults; tune only after basic checks pass.
            # This Romi's verified motor/IMU conventions require -1 for a
            # physical left lane departure; change to +1 for a right change.
            "lane_direction": -1,
            "lane_spacing_m": 0.200, # distance at which romi switches lanes
            "departure_delay_ms": 2500,
            "maneuver_timeout_ms": 25000,
            "turn_base_speed_rad_s": 7.0,
            # Conservative first lane-change turn; increase only after the
            # target line is acquired reliably.
            "yaw_rate_setpoint_rad_s": 0.45,
            "yaw_rate_kp": 1.2,
            "wheel_radius_m": 0.035,
            "white_total_threshold": 0.05,
            "target_line_total_threshold": 0.10,
            "all_black_weight_threshold": 0.70,
            "imu_yaw_sign": IMU_YAW_SIGN}


def prepare_sensor():
    sensor = LineSensor(samples=10, sample_rate_hz=5000)
    sensor.load_calibration()
    print("Loaded line_calibration.json")
    return sensor

def capture_imu_calibration(imu):
    print("IMU calibration: keep it still for gyro, then hold each of six faces still.")
    print("Press Enter to view status; save only when gyro and accel are both 3.")
    while True:
        input()
        system, gyro, accel, magnetometer = imu.calibration_status()
        print("IMU calibration S/G/A/M = {}/{}/{}/{}".format(
            system, gyro, accel, magnetometer))
        if gyro == 3 and accel == 3:
            imu.save_profile(mounting=IMU_MOUNTING, yaw_sign=IMU_YAW_SIGN)
            print("Saved imu_calibration.json")
            return


def prepare_imu():
    imu = BNO055()
    imu.begin()
    print("BNO055 found.")

    record = imu.load_profile()
    print("Loaded IMU profile: {}".format(
        record.get("mounting", "unknown mounting")
    ))

    if record.get("yaw_sign", IMU_YAW_SIGN) != IMU_YAW_SIGN:
        print("Warning: calibration yaw sign differs from IMU_YAW_SIGN")

    return imu


def main():
    if BATTERY_VOLTAGE <= 0:
        raise ValueError("BATTERY_VOLTAGE must be positive.")
    # Configure the sensor and alternate I2C2 pins before constructing the
    # motors: BNO055 setup briefly releases I2C2's default PB10/PB11 pins.
    sensor = prepare_sensor()
    imu = prepare_imu()
    #imu = None 

    # Motors: left PWM D7/PA8, DIR PB5, nSLEEP PB10; right PWM D2/PA10,
    # DIR PB4, nSLEEP D3/PB3. Encoders: left PC6/PC7; right PB6/PB7.
    pwm_timer = Timer(1, freq=20_000)
    left_motor = MotorDriver(Pin.cpu.A8, Pin.cpu.B5, Pin.cpu.B10, pwm_timer, 1)
    right_motor = MotorDriver(Pin.cpu.A10, Pin.cpu.B4, Pin.cpu.B3, pwm_timer, 3)
    left_encoder = Encoder(Timer(3, prescaler=0, period=0xFFFF), Pin.cpu.C6, Pin.cpu.C7)
    right_encoder = Encoder(Timer(4, prescaler=0, period=0xFFFF), Pin.cpu.B6, Pin.cpu.B7)
    left_motor.disable()
    right_motor.disable()

    system = {"shutdown": False, "mission_request": None}

    ultra_box = {"valid": False, "pulse_us": 0}
    ultra_task = TaskUltrasonic(ultra_box)
    left, right, line = wheel_mailbox("left", system), wheel_mailbox("right", system), line_mailbox(system)
    gc.collect()
    print("RAM before TaskLine:", gc.mem_free(), "bytes")

    line_task = TaskLine(
        sensor, imu, line, left, right, LINE_PERIOD_MS,
        ultrasonic_box=ultra_box
    )

    gc.collect()
    print("RAM after TaskLine:", gc.mem_free(), "bytes")

    left_task = TaskMotor(left_motor, left_encoder, ClosedLoop(), left, BATTERY_VOLTAGE, MOTOR_PERIOD_MS)
    right_task = TaskMotor(right_motor, right_encoder, ClosedLoop(), right, BATTERY_VOLTAGE, MOTOR_PERIOD_MS)
    system["left_task"] = left_task
    system["right_task"] = right_task
    user_task = TaskUser(left, right, line, system)
    mission_task = TaskMission(system, line, left, right)
    tasks = (cotask.Task(left_task.run(), name="Left motor", priority=3, period=MOTOR_PERIOD_MS, profile=True),
             cotask.Task(right_task.run(), name="Right motor", priority=3, period=MOTOR_PERIOD_MS, profile=True),
             cotask.Task(line_task.run(), name="Line", priority=3, period=LINE_PERIOD_MS, profile=True),
             cotask.Task(user_task.run(), name="User", priority=4, period=USER_PERIOD_MS, profile=True), 
             cotask.Task(mission_task.run(), name="Mission", priority=4, period=20, profile=True),
             cotask.Task(ultra_task.run(), name="Ultrasonic", priority=4, period=10, profile=True))
    for task in tasks:
        cotask.task_list.append(task)
    print("Ready. [f] Lab 6 line test; [g] Lab 7 right lane change; [x] stop; [e] exit.")
    try:
        while not system["shutdown"]:
            cotask.task_list.pri_sched()
    finally:
        left_task.disable_motor()
        right_task.disable_motor()

        print("Wheel positions (rad):",
            left["position_rad"], right["position_rad"])
        print("Motors disabled.")
        print("Checkpoint dots counted:", line_task.dot_count)
        print("Final wheel setpoints:",
              left["line_setpoint_rad_s"], right["line_setpoint_rad_s"])
        print("DEBUG: line active at shutdown =", line["active"])

        print("Left FOLLOW updates, max gap (us):",
              left_task.follow_update_count, left_task.follow_max_gap_us)
        print("Right FOLLOW updates, max gap (us):",
              right_task.follow_update_count, right_task.follow_max_gap_us)

        print("Left gaps over 10 ms:", left_task.follow_gaps_over_10ms)
        print("Right gaps over 10 ms:", right_task.follow_gaps_over_10ms)
        # profile output 
        for priority_group in cotask.task_list.pri_list:
            for task in priority_group[2:]:
                print(task)


if __name__ == "__main__":
    main()
