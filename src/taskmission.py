"""Term-project mission controller: command handling only for now."""
import utime
WAIT = 0
RUN_TO_GARAGE = 1
WAIT_FOR_ONE = 2
RUN_GARAGE = 3
RUN_MISSION3 = 4

WAIT_AUTO_GARAGE = 5
WAIT_AUTO_MISSION3 = 6
WAIT_AUTO_PUSH = 7
RUN_AUTO_PUSH = 8


class TaskMission:
    def __init__(self, system, line, left, right):
        self.system = system
        self.line = line
        self.left = left
        self.right = right
        self.state = WAIT
        self.auto_sequence = False
        self.wait_report_ms = utime.ticks_ms()
        self.garage_wait_started_ms = 0
        self.garage_wait_reported = False
    def _auto_busy(self):
        """True while a maneuver, motor test, or log output is pending."""
        return (
            self.line["active"] or
            self.line["request"] or
            self.line["lane_request"] or
            self.line["distance_test_request"] or
            self.line["full_run_request"] or
            self.line["garage_request"] or
            self.line["mission3_request"] or
            self.line.get("cup_push_test_request", False) or
            self.line["data_ready"] or
            self.left["active"] or self.right["active"] or
            self.left["request"] or self.right["request"] or
            self.left["data_ready"] or self.right["data_ready"]
        )

    def _print_wait_flags(self, label):
        print(
            label,
            "line_active", self.line["active"],
            "line_data", self.line["data_ready"],
            "left_active", self.left["active"],
            "right_active", self.right["active"],
            "left_request", self.left["request"],
            "right_request", self.right["request"],
            "left_data", self.left["data_ready"],
            "right_data", self.right["data_ready"],
        )
    def run(self):
        while True:
            if self.system.get("mission_stop_requested", False):
                self.system["mission_stop_requested"] = False
                self.system["mission_request"] = None
                self.auto_sequence = False 
                self.state = WAIT
                print("Mission: stop requested; waiting.")

            else:
                if (self.state == RUN_TO_GARAGE and
                        not self.line["full_run_request"] and
                        not self.line["active"]):
                    completion = self.line["completion"]

                    if completion == "GARAGE_TURN_COMPLETE":
                        if self.auto_sequence:
                            self.state = WAIT_AUTO_GARAGE
                            self.garage_wait_started_ms = utime.ticks_ms()
                            self.garage_wait_reported = False
                            print("Mission: garage aligned; waiting to start garage sequence.")
                        else:
                            self.state = WAIT_FOR_ONE
                            print("Mission: garage aligned; waiting for command 1.")
                    else:
                        self.auto_sequence = False
                        self.state = WAIT
                        print("Mission: approach stopped: {}".format(completion))
                if (self.state == WAIT_AUTO_GARAGE and
                        not self.garage_wait_reported and
                        utime.ticks_diff(
                            utime.ticks_ms(), self.garage_wait_started_ms
                        ) >= 1000):
                    self.garage_wait_reported = True
                    print(
                        "Garage wait flags:",
                        "line active", self.line["active"],
                        "line data", self.line["data_ready"],
                        "left active", self.left["active"],
                        "right active", self.right["active"],
                        "left data", self.left["data_ready"],
                        "right data", self.right["data_ready"],
                        "line request", self.line["request"],
                        "lane request", self.line["lane_request"],
                        "distance request", self.line["distance_test_request"],
                        "full run request", self.line["full_run_request"],
                        "garage request", self.line["garage_request"],
                        "mission3 request", self.line["mission3_request"],
                        "cup request", self.line.get("cup_push_test_request", False),
                        "left request", self.left["request"],
                        "right request", self.right["request"]
                    )
                if self.state == WAIT_AUTO_GARAGE:
                    if not self._auto_busy():
                        self.line["garage_request"] = True
                        self.state = RUN_GARAGE
                        print("Mission: automatic garage sequence requested.")
                    else:
                        now_ms = utime.ticks_ms()
                        if utime.ticks_diff(now_ms, self.wait_report_ms) >= 1000:
                            self.wait_report_ms = now_ms
                            self._print_wait_flags("Garage wait:")
                if (self.state == RUN_GARAGE and
                        not self.line["garage_request"] and
                        not self.line["active"]):
                    completion = self.line["completion"]

                    if completion == "GARAGE_SEQUENCE_COMPLETE":
                        if self.auto_sequence:
                            self.state = WAIT_AUTO_MISSION3
                            print("Mission: garage complete; waiting to start mission 3.")
                        else:
                            self.state = WAIT
                            print("Mission: garage sequence complete.")
                    else:
                        self.auto_sequence = False
                        self.state = WAIT
                        print("Mission: garage sequence stopped: {}".format(completion))

                if self.state == WAIT_AUTO_MISSION3 and not self._auto_busy():
                    self.line["mission3_request"] = True
                    self.state = RUN_MISSION3
                    print("Mission: automatic mission 3 requested.")
                if (self.state == RUN_MISSION3 and
                        not self.line["mission3_request"] and
                        not self.line["active"]):
                    completion = self.line["completion"]

                    if self.auto_sequence and completion == "MISSION3_CUP_APPROACH_COMPLETE":
                        self.state = WAIT_AUTO_PUSH
                        print("Mission: cup approach complete; waiting to start push.")
                    else:
                        self.auto_sequence = False
                        self.state = WAIT
                        print("Mission 3: stopped: {}".format(completion))
                if self.state == WAIT_AUTO_PUSH and not self._auto_busy():
                    self.line["cup_push_test_request"] = True
                    self.state = RUN_AUTO_PUSH
                    print("Mission: automatic cup-push sequence requested.")

                if (self.state == RUN_AUTO_PUSH and
                        not self.line.get("cup_push_test_request", False) and
                        not self.line["active"]):
                    completion = self.line["completion"]
                    self.auto_sequence = False
                    self.state = WAIT
                    print("Mission: automatic sequence stopped: {}".format(completion))
                request = self.system.get("mission_request")

                if request is not None:
                    self.system["mission_request"] = None

                    if request == 0:
                        busy = self.state != WAIT or self._auto_busy()

                        if busy:
                            print("Mission: cannot start; test active or data pending.")
                        else:
                            self.auto_sequence = True 
                            self.line["full_run_request"] = True
                            self.state = RUN_TO_GARAGE
                            print("Mission: full run requested.")
                    elif request == 1:
                        if self.state in (WAIT_FOR_ONE, WAIT):
                            if (self.line["active"] or self.line["data_ready"] or
                                    self.line["request"] or
                                    self.line["lane_request"] or
                                    self.line["distance_test_request"] or
                                    self.line["full_run_request"] or
                                    self.line["garage_request"] or
                                    self.line["mission3_request"] or
                                    self.left["active"] or self.right["active"] or
                                    self.left["request"] or self.right["request"] or
                                    self.left["data_ready"] or self.right["data_ready"]):
                                print("Mission: wait for motors and log output to finish.")
                            else:
                                self.line["garage_request"] = True
                                self.state = RUN_GARAGE
                                print("Mission: garage sequence requested.")
                        else:
                            print("Mission: command 1 blocked; not waiting at garage.")
                    elif request == 3:
                        busy = (
                            self.state != WAIT or
                            self.line["active"] or
                            self.line["request"] or
                            self.line["lane_request"] or
                            self.line["distance_test_request"] or
                            self.line["full_run_request"] or
                            self.line["garage_request"] or
                            self.line["mission3_request"] or
                            self.line["data_ready"] or
                            self.left["active"] or self.right["active"] or
                            self.left["request"] or self.right["request"] or
                            self.left["data_ready"] or self.right["data_ready"]
                        )

                        if busy:
                            print("Mission 3: cannot start; task active or data pending.")
                        else:
                            self.line["mission3_request"] = True
                            self.state = RUN_MISSION3
                            print("Mission 3: reverse-to-line requested.")
                    
                    else:
                        print("Mission: segment {} requested; motion not implemented."
                              .format(request))

            yield self.state