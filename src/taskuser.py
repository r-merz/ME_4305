"""Nonblocking USB-VCP UI.  This task is the only VCP owner."""
import pyb
from pyb import UART 

class TaskUser:
    def __init__(self, left, right, line, system):
        self.left, self.right, self.line, self.system = left, right, line, system
        self.vcp = UART(2, 115_200)
        self.pending = None
        self.numeric = ""

        self.log_box = None
        self.log_index = 0
        self.log_headers = None

        self.two_wheel_draining = False 
        self.print_menu()

    def print_menu(self):
        print("\n[o] open-loop  [c] P velocity  [d] duty  [s] setpoint  [p] wheel Kp")
        print("[l]/[r] wheel test  [t] Lab 9 two-wheel test  [b] line base speed  [k] line Kp")
        print("[g] Lab 7 left lane change [x] stop line following  [h] help  [e] safe exit")

    def _set_value(self, value):
        if self.pending == "d":
            self.left["duty_cycle"] = self.right["duty_cycle"] = value
        elif self.pending == "s":
            self.left["velocity_setpoint"] = self.right["velocity_setpoint"] = value
        elif self.pending == "p":
            self.left["kp"] = self.right["kp"] = value
        elif self.pending == "b":
            self.line["base_speed_rad_s"] = value
        elif self.pending == "k":
            self.line["kp_line_rad_s_per_mm"] = value
        print("Value accepted.")
        self.pending, self.numeric = None, ""

    def _emit_data(self, box):
        """Print at most one data row per call."""
        if self.log_box is None:
            if not box["data_ready"]:
                return

            if box["data"] is None:
                print("# completion={}".format(box["completion"]))
                box["data_ready"] = False
                return

            self.log_box = box
            self.log_index = 0
            self.log_headers = tuple(box["data"].keys())

            print("# completion={}".format(box["completion"]))
            print("# mode={}".format(box.get("mode", "LINE")))
            print(",".join(self.log_headers))
            return

        # Finish the current log before starting another one.
        if self.log_box is not box:
            return

        if self.log_index < box["sample_count"]:
            data = box["data"]
            print(",".join(
                "{:.7g}".format(data[key][self.log_index])
                for key in self.log_headers
            ))
            self.log_index += 1
        else:
            print(box["completion"])
            box["data_ready"] = False
            self.log_box = None
            self.log_headers = None

    def _command(self, character):
        if (character in "l r t f g".split() and
                (self.log_box is not None or
                 self.left["data_ready"] or
                 self.right["data_ready"] or
                 self.line["data_ready"])):
            print("Wait for log output to finish before starting a test.")
            return
        if (character in ("l", "r", "t", "f", "g") and
                (self.left["active"] or self.right["active"] or
                 self.left["request"] or self.right["request"] or
                 self.line["active"] or self.line["request"] or
                 self.line["lane_request"])):
            print("A test is already active or pending.")
            return
        prompts = {"d": "Enter duty cycle [%]:", "s": "Enter velocity setpoint [rad/s]:",
                   "p": "Enter wheel Kp [V/(rad/s)]:", "b": "Enter line base speed [rad/s]:",
                   "k": "Enter line Kp [(rad/s)/mm]:"}
        if character in prompts:
            self.pending, self.numeric = character, ""
            print(prompts[character])
        elif character == "o":
            self.left["mode"] = self.right["mode"] = "OPEN"
            print("Open-loop duty-cycle mode selected")
        elif character == "c":
            self.left["mode"] = self.right["mode"] = "P"
            print("P closed-loop velocity mode selected")
        elif character == "l" and not self.line["active"]:
            self.left["request"] = True
        elif character == "r" and not self.line["active"]:
            self.right["request"] = True
        ## two wheel test 
        elif character == "t" and not self.line["active"]:
            self.left["request"] = True
            self.right["request"] = True
            self.system["two_wheel_test"] = True 
            print("Lab 9 two-wheel baseline test requested")
        elif character == "f":
            self.line["request"] = True
            print("Line-following test requested")
        elif character == "g": 
            if not self.line["active"]: 
                self.line["lane_request"] = True 
                print("Lane-changed maneuver requested")
        elif character in "012345678":
            self.system["mission_request"] = int(character)
            print("Mission command {} received (test only; no motion).".format(character))
        elif character == "x":
            self.line["stop_requested"] = True
            self.system["mission_stop_requested"] = True
            self.system["shutdown"] = True
            ##print("Stop requested; shutting down.")
        elif character == "h":
            self.print_menu()
        elif character == "e":
            self.line["stop_requested"] = True
            self.system["shutdown"] = True

    def run(self):
        while True:
            if self.vcp.any():
                raw = self.vcp.read(1)
                if raw:
                    char = raw.decode().lower()

                    if char in ("x", "e"):
                        self.pending = None
                        self.numeric = ""
                        self._command(char)
                        yield 0
                        continue

                    elif self.pending:
                        if char in "\r\n":
                            try:
                                self._set_value(float(self.numeric))
                            except ValueError:
                                print("Invalid number; try again.")
                                self.numeric = ""
                        elif char in "0123456789.-+":
                            self.numeric += char

                    else:
                        self._command(char)
                        
            # self._emit_data(self.left)
            # self._emit_data(self.right)
            # self._emit_data(self.line)
            if self.system.get("two_wheel_test", False):
                if (self.two_wheel_draining or
                        (self.left["data_ready"] and self.right["data_ready"])):
                    self.two_wheel_draining = True
                    self._emit_data(self.left)
                    self._emit_data(self.right)

                    if not self.left["data_ready"] and not self.right["data_ready"]:
                        self.system["two_wheel_test"] = False
                        self.two_wheel_draining = False
            else:
                self._emit_data(self.left)
                self._emit_data(self.right)

            self._emit_data(self.line)
            
            yield 0
