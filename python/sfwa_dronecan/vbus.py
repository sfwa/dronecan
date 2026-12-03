"""An in-process CAN bus with a simulated clock, for deterministic tests.

Python nodes attach through a driver (VirtualBus.attach(), or make_driver('vbus:<name>')), and
C nodes built as shared libraries attach through CNodeLibrary.  The bus can lose, duplicate and
reorder frames and inject bus errors, from a seeded random generator, so a run is repeatable on
any platform without vcan.  Redundant interfaces are separate VirtualBus instances.

    clock = VirtualClock()
    bus = VirtualBus(clock)
    a = dronecan.node.Node(bus.attach(), node_id=10, clock=clock)
    b = dronecan.node.Node(bus.attach(), node_id=20, clock=clock)
    bus.run(2.0, nodes=[a, b])          # two simulated seconds, no real waiting
"""
import collections
import ctypes
import random
import threading

Frame = collections.namedtuple('Frame', 'id data canfd extended')


class VirtualClock:
    """Simulated monotonic time in seconds; call it like time.monotonic."""

    def __init__(self, start=1000.0):
        self.now = float(start)

    def __call__(self):
        return self.now

    def advance(self, seconds):
        self.now += seconds


class Faults:
    """Per-frame fault probabilities (0..1)."""

    def __init__(self, loss=0.0, duplicate=0.0, reorder=0.0, bus_error=0.0):
        self.loss, self.duplicate, self.reorder, self.bus_error = loss, duplicate, reorder, bus_error


class Endpoint:
    """One attachment point.  Frames sent by an endpoint reach every other endpoint."""

    def __init__(self, bus, name):
        self.bus, self.name = bus, name
        self.queue = collections.deque()
        self.rx_frames = self.tx_frames = 0

    def push(self, frame):
        self.queue.append(frame)
        self.rx_frames += 1


class VirtualBus:
    _registry = {}
    _registry_lock = threading.Lock()

    def __init__(self, clock=None, faults=None, seed=0, name=None):
        self.clock = clock or VirtualClock()
        self.faults = faults or Faults()
        self.rng = random.Random(seed)
        self.endpoints = []
        self.c_nodes = []
        self.bus_errors = 0
        self.frames = 0
        self._held = None            # a frame held back for reordering
        self.log = []                # (time, sender, Frame) when record=True
        self.record = False
        if name is not None:
            with VirtualBus._registry_lock:
                VirtualBus._registry[name] = self

    @classmethod
    def named(cls, name):
        """The bus registered under `name`, created on first use.  Lookup and creation hold the
        lock together, so two threads opening a new name get the same bus."""
        with cls._registry_lock:
            bus = cls._registry.get(name)
            if bus is None:
                bus = cls._registry[name] = cls()
        return bus

    def attach(self, name=None):
        """A pydronecan-API driver on this bus."""
        from dronecan.driver.vbus import VirtualDriver
        return VirtualDriver(self, name or 'node%d' % len(self.endpoints))

    def _endpoint(self, name):
        ep = Endpoint(self, name)
        self.endpoints.append(ep)
        return ep

    def transmit(self, sender, frame):
        """Put a frame on the bus (called by drivers)."""
        sender.tx_frames += 1
        self.frames += 1
        if self.record:
            self.log.append((self.clock(), sender.name, frame))
        f = self.faults
        r = self.rng.random
        if f.bus_error and r() < f.bus_error:
            self.bus_errors += 1
            return
        if f.loss and r() < f.loss:
            return
        copies = 2 if f.duplicate and r() < f.duplicate else 1
        for _ in range(copies):
            if f.reorder and self._held is None and r() < f.reorder:
                self._held = (sender, frame)
                continue
            self._deliver(sender, frame)
            if self._held is not None and self._held[1] is not frame:
                held, self._held = self._held, None
                self._deliver(*held)

    def flush(self):
        if self._held is not None:
            held, self._held = self._held, None
            self._deliver(*held)

    def _deliver(self, sender, frame):
        for ep in self.endpoints:
            if ep is not sender:
                ep.push(frame)
        for c in self.c_nodes:
            if c.endpoint is not sender:
                c.endpoint.push(frame)

    def step(self, dt, nodes=()):
        """Advance the clock by dt and let every node and C node run once."""
        self.clock.advance(dt)
        for c in self.c_nodes:
            c.run(self)
        for n in nodes:
            n.spin(0)
        for c in self.c_nodes:
            c.run(self)

    def run(self, duration, nodes=(), dt=0.001):
        """Run for `duration` simulated seconds in steps of dt."""
        steps = int(round(duration / dt))
        for _ in range(steps):
            self.step(dt, nodes)
        # A frame still held for reordering is released now and processed within this run, at
        # the final time, rather than left queued for a later call.
        for _ in range(64):       # bounded: answers sent in that pass can be held again
            if self._held is None:
                break
            self.flush()
            self.step(0.0, nodes)


class CNodeLibrary:
    """A C node built as a shared library, attached to a VirtualBus.

    The library exports:
        int  sim_rx(uint32_t id, const uint8_t* data, uint8_t len, uint8_t fd, uint64_t now_us);
        int  sim_tx(uint32_t* id, uint8_t* data, uint8_t* fd);      /* frame length, 0 if none */
        void sim_tick(uint64_t now_us);
    """

    def __init__(self, bus, path, name='cnode'):
        self.lib = ctypes.CDLL(path)
        self.lib.sim_rx.argtypes = [ctypes.c_uint32, ctypes.c_char_p, ctypes.c_uint8, ctypes.c_uint8, ctypes.c_uint64]
        self.lib.sim_rx.restype = ctypes.c_int
        self.lib.sim_tx.argtypes = [ctypes.POINTER(ctypes.c_uint32), ctypes.POINTER(ctypes.c_uint8),
                                    ctypes.POINTER(ctypes.c_uint8)]
        self.lib.sim_tx.restype = ctypes.c_int
        self.lib.sim_tick.argtypes = [ctypes.c_uint64]
        self.lib.sim_tick.restype = None
        self.endpoint = Endpoint(bus, name)
        bus.c_nodes.append(self)
        self._id = ctypes.c_uint32()
        self._fd = ctypes.c_uint8()
        self._data = (ctypes.c_uint8 * 64)()

    def run(self, bus):
        now = int(bus.clock() * 1e6)
        while self.endpoint.queue:
            f = self.endpoint.queue.popleft()
            if not f.extended:
                continue        # DroneCAN uses 29-bit IDs only; the C node takes every ID as one
            data = bytes(f.data)
            self.lib.sim_rx(f.id, data, len(data), 1 if f.canfd else 0, now)
        self.lib.sim_tick(now)
        while True:
            n = self.lib.sim_tx(ctypes.byref(self._id), self._data, ctypes.byref(self._fd))
            if n <= 0:
                break
            bus.transmit(self.endpoint, Frame(self._id.value, bytes(self._data[:n]), bool(self._fd.value), True))
