"""Nonblocking USB-VCP UI.  This task is the only VCP owner."""
import pyb
import utime 
from pyb import UART 

class TaskUser:
    def __init__(self, left, right, line, system):
        self.left, self.right, self.line, self.system = left, right, line, system
        self.vcp = UART(2, 115_200)
        self.bt_uart = UART(5, 115_200)
        self.bt_last_heartbeat = None
        self.pending = None
        self.numeric = ""

        # Nucleo-L476RG blue user button, B1.
        # The button normally reads 1 and reads 0 when pressed.
        self.start_button = pyb.Pin(pyb.Pin.cpu.C13, pyb.Pin.IN)

        # Track the button state and debounce it so one press gives one command.
        self.button_raw = self.start_button.value()
        self.button_stable = self.button_raw
        self.button_changed_ms = utime.ticks_ms()
        self.button_debounce_ms = 50

        self.log_box = None
        self.log_index = 0
        self.log_headers = None

        self.two_wheel_draining = False 
        self.print_menu()

    def print_menu(self):
        print("\n[o] open-loop  [c] P velocity  [d] duty  [s] setpoint  [p] wheel Kp")
        print("[l]/[r] wheel test  [t] Lab 9 two-wheel test  [b] line base speed  [k] line Kp")
        print("[g] Lab 7 right lane change [x] stop line following  [h] help  [e] safe exit")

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
        if (character in "l r t f g j 0 3 4".split() and
                (self.log_box is not None or
                 self.left["data_ready"] or
                 self.right["data_ready"] or
                 self.line["data_ready"])):
            print("Wait for log output to finish before starting a test.")
            return
        if (character in ("l", "r", "t", "f", "g", "j", "0", "3", "4") and
                (self.left["active"] or self.right["active"] or
                 self.left["request"] or self.right["request"] or
                 self.line["active"] or self.line["request"] or
                 self.line["lane_request"] or 
                 self.line["distance_test_request"] or
                 self.line["full_run_request"] or
                 self.line["garage_request"] or
                 self.line["mission3_request"] or
                 self.line["cup_push_test_request"] or
                 self.system.get("mission_request") is not None)):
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
        elif character == "j":
            self.line["distance_test_request"] = True
            print("Checkpoint 2 distance test requested")
        elif character == "g": 
            if not self.line["active"]: 
                self.line["lane_request"] = True 
                print("Lane-changed maneuver requested")
        elif character == "4":
            self.line["cup_push_test_request"] = True
            print("Cup push distance test requested.")
        elif character in "012345678":
            self.system["mission_request"] = int(character)
            if character in ("0", "3"): 
                print("Mission command received.")
            else:
                print("Mission command {} received (not implemented).".format(character))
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
            # Read the blue button without blocking the other tasks.
            now = utime.ticks_ms()
            button_value = self.start_button.value()

            # Restart the debounce timer whenever the raw reading changes.
            if button_value != self.button_raw:
                self.button_raw = button_value
                self.button_changed_ms = now

            # Accept a new state only after it has remained stable.
            if (button_value != self.button_stable and
                    utime.ticks_diff(now, self.button_changed_ms)
                    >= self.button_debounce_ms):
                self.button_stable = button_value

                # A stable transition to 0 means the button was pressed.
                if self.button_stable == 0:
                    print("Blue button pressed: requesting mission 0.")
                    self._command("0")

            # Keep your existing Bluetooth heartbeat check below this line.
            if (self.bt_last_heartbeat is not None and
                    utime.ticks_diff(utime.ticks_ms(), self.bt_last_heartbeat) > 2000):
                print("Bluetooth heartbeat lost; stopping.")
                self.bt_last_heartbeat = None
                self._command("x")
            raw = None
            from_bluetooth = False

            if self.vcp.any():
                raw = self.vcp.read(1)
            elif self.bt_uart.any():
                raw = self.bt_uart.read(1)
                from_bluetooth = True

            if raw:
                    if from_bluetooth and raw == b"~":
                        self.bt_last_heartbeat = utime.ticks_ms()
                        yield 0
                        continue
                
                    char = raw.decode().lower()
                    if (from_bluetooth and
                            self.bt_last_heartbeat is None and
                            char not in ("x", "e", "h")):
                        print("Bluetooth command blocked: no heartbeat.")
                        yield 0
                        continue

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
