"""Physical vehicle - to be implemented once the real vehicle interface is known.

A real implementation must:
  * apply(): drive the vehicle's actuators (CAN, serial, PLC, ...)
  * read_state(): return None whenever the feedback is stale or invalid
and the vehicle needs its own hardware deadman / emergency brake that does not
depend on this software.
"""


class PhysicalBackend:
    def apply(self, cmd):
        raise NotImplementedError("physical vehicle interface not implemented yet")

    def read_state(self):
        raise NotImplementedError("physical vehicle interface not implemented yet")
