#
# sfwa-dronecan: driver for the in-process virtual bus (sfwa_dronecan.vbus).  MIT licence.
#
from .common import CANFrame, AbstractDriver, DriverError


class VirtualDriver(AbstractDriver):
    """pydronecan driver API on a VirtualBus endpoint.  receive() never blocks: on a virtual
    bus, time passes only when the bus is stepped.  make_node('vbus:name') runs its node on the
    bus's clock (step the bus, e.g. VirtualBus.named(name).run(..., nodes=[node]), to pass its
    time); a Node constructed on attach() runs on the clock it is given."""

    def __init__(self, bus, name='node'):
        super(VirtualDriver, self).__init__()
        self.bus = bus
        self.endpoint = bus._endpoint(name)
        self._closed = False

    @property
    def clock(self):
        """The bus's clock, which make_node gives the node it builds on this driver."""
        return self.bus.clock

    def close(self):
        self._closed = True
        if self.endpoint in self.bus.endpoints:
            self.bus.endpoints.remove(self.endpoint)

    def receive(self, timeout=None):
        if self._closed:
            raise DriverError('driver closed')
        if not self.endpoint.queue:
            return None
        f = self.endpoint.queue.popleft()
        now = self.bus.clock()
        frame = CANFrame(f.id, bytearray(f.data), f.extended, ts_monotonic=now, ts_real=now, canfd=f.canfd)
        self._rx_hook(frame)
        return frame

    def send_frame(self, frame):
        if self._closed:
            raise DriverError('driver closed')
        from sfwa_dronecan.vbus import Frame
        from .common import frame_for_wire
        wire = frame_for_wire(frame, 'vbus')
        self._tx_hook(frame)
        self.bus.transmit(self.endpoint, Frame(wire.id, bytes(wire.data), bool(wire.canfd), bool(wire.extended)))


def open_named(name, **_kwargs):
    from sfwa_dronecan.vbus import VirtualBus
    return VirtualBus.named(name).attach()
