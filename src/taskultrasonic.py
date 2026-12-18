# """Nonblocking HC-SR04 measurement on PC8/TRIG and PC9/ECHO."""

# import pyb
# import utime
# from pyb import Pin, ExtInt


# class TaskUltrasonic:
#     def __init__(self, mailbox):
#         self.box = mailbox

#         self.trig = Pin(Pin.cpu.C8, Pin.OUT_PP, value=0)
#         self.echo = Pin(Pin.cpu.C9, Pin.IN)

#         # These fields are shared with the interrupt callback.
#         self.waiting = False
#         self.rise_us = -1
#         self.fall_us = -1

#         self.last_trigger_ms = utime.ticks_ms()
#         self.trigger_started_ms = self.last_trigger_ms

#         self.box["valid"] = False
#         self.box["pulse_us"] = 0
#         self.box["sample_id"] = 0

#         # PC9 uses external interrupt line 9. Keep this object alive.
#         self.echo_interrupt = ExtInt(
#             self.echo,
#             ExtInt.IRQ_RISING_FALLING,
#             Pin.PULL_NONE,
#             self._echo_callback
#         )

#         #self.debug_last_ms = utime.ticks_ms()

#     def _echo_callback(self, line):
#         # Keep the interrupt short: no printing or floating point.
#         if self.waiting:
#             if self.echo.value():
#                 if self.rise_us < 0:
#                     self.rise_us = utime.ticks_us()
#             elif self.rise_us >= 0 and self.fall_us < 0:
#                 self.fall_us = utime.ticks_us()

#     def run(self):
#         while True:
#             now = utime.ticks_ms()

#             if self.waiting:
#                 # Copy both timestamps atomically.
#                 irq_state = pyb.disable_irq()
#                 rise = self.rise_us
#                 fall = self.fall_us
#                 if fall >= 0:
#                     self.waiting = False
#                 pyb.enable_irq(irq_state)

#                 if fall >= 0:
#                     pulse = utime.ticks_diff(fall, rise)

#                     if 120 <= pulse <= 25000:
#                         self.box["pulse_us"] = pulse
#                         self.box["sample_id"] = (self.box["sample_id"] + 1) % 16384
#                         self.box["valid"] = True
#                     else:
#                         self.box["valid"] = False

#                 elif utime.ticks_diff(
#                         now, self.trigger_started_ms) >= 30:
#                     self.waiting = False
#                     self.box["valid"] = False

#             elif utime.ticks_diff(now, self.last_trigger_ms) >= 80:
#                 self.box["valid"] = False
#                 self.rise_us = -1
#                 self.fall_us = -1
#                 self.trigger_started_ms = now
#                 self.last_trigger_ms = now
#                 self.waiting = True

#                 self.trig.value(1)
#                 utime.sleep_us(10)
#                 self.trig.value(0)
#             # if utime.ticks_diff(now, self.debug_last_ms) >= 1000:
#             #     self.debug_last_ms = now
#             #     print("Ultrasonic:", self.box)
#             yield 0

"""Temporary disconnected-ultrasonic mode: no echo interrupt is enabled.

The rest of the program can keep using the usual ultrasonic mailbox. Range
measurements are unavailable until the original sensor task is restored.
"""

class TaskUltrasonic:
    def __init__(self, mailbox):
        self.box = mailbox
        self.box["valid"] = False
        self.box["pulse_us"] = 0
        self.box["sample_id"] = 0

    def run(self):
        while True:
            yield 0