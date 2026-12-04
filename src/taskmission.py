"""Term-project mission controller: command handling only for now."""

WAIT = 0


class TaskMission:
    def __init__(self, system):
        self.system = system
        self.state = WAIT

    def run(self):
        while True:
            if self.system.get("mission_stop_requested", False):
                self.system["mission_stop_requested"] = False
                self.system["mission_request"] = None
                self.state = WAIT
                print("Mission: stop requested; waiting.")

            else:
                request = self.system.get("mission_request")

                if request is not None:
                    self.system["mission_request"] = None

                    if request == 0:
                        print("Mission: full run requested; motion not implemented.")
                    else:
                        print("Mission: segment {} requested; motion not implemented."
                              .format(request))

            yield self.state