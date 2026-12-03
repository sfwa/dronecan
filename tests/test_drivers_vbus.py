"""The virtual bus (sfwa_dronecan.vbus) as a driver."""

import os
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

from support import VirtualBusMixin  # noqa: E402


class VirtualBus(VirtualBusMixin, unittest.TestCase):
    """Delivery, named buses and C nodes on the bus."""

    def test_vbus_final_held_frame_processed(self):
        from sfwa_dronecan.vbus import Faults
        dc = self.dronecan
        self.bus.faults = Faults(reorder=1.0)              # every lone frame is held
        a, b = self.node(10), self.node(20)
        got = []
        b.add_handler(dc.uavcan.protocol.debug.KeyValue, lambda e: got.append(e.message.key))
        a.broadcast(dc.uavcan.protocol.debug.KeyValue(key='z', value=1))     # one frame
        self.bus.run(0.01, nodes=[a, b])
        self.assertEqual(got, ['z'])

    def test_named_vbus_created_once(self):
        import threading
        from sfwa_dronecan.vbus import VirtualBus
        name = 'review-race-%d' % os.getpid()
        real_init = VirtualBus.__init__
        go = threading.Barrier(8)
        got = []

        def slow_init(self, *a, **kw):              # widen the window between lookup and register
            import time
            time.sleep(0.05)
            real_init(self, *a, **kw)

        VirtualBus.__init__ = slow_init
        try:
            def worker():
                go.wait()
                got.append(VirtualBus.named(name))
            threads = [threading.Thread(target=worker) for _ in range(8)]
            for t in threads:
                t.start()
            for t in threads:
                t.join(10)
        finally:
            VirtualBus.__init__ = real_init
        self.assertEqual(len(got), 8)
        self.assertEqual(len({id(b) for b in got}), 1)
        self.assertIs(VirtualBus.named(name), got[0])

    def test_named_vbus_node_runs_on_the_bus_clock(self):
        import dronecan
        from sfwa_dronecan.vbus import VirtualBus
        name = 'review19-%d' % os.getpid()
        node = dronecan.make_node('vbus:' + name, node_id=10)
        bus = VirtualBus.named(name)
        try:
            self.assertIs(node._clock, bus.clock)
            timed_out = []
            node.request(dronecan.uavcan.protocol.GetNodeInfo.Request(), 99, timed_out.append, timeout=0.5)
            start = bus.frames
            bus.run(10.0, nodes=[node])                     # simulated seconds, run faster than real time
            self.assertGreaterEqual(bus.frames - start, 9)   # NodeStatus each simulated second
            self.assertEqual(timed_out, [None])              # the request timed out in simulated time
        finally:
            node.close()

    def test_c_nodes_on_a_virtual_bus_get_no_standard_frames(self):
        import ctypes
        from sfwa_dronecan.vbus import VirtualBus, CNodeLibrary, Endpoint, Frame

        class Lib:
            def __init__(self):
                self.ids = []

            def sim_rx(self, can_id, data, n, fd, now):
                self.ids.append(can_id)
                return 0

            def sim_tick(self, now):
                pass

            def sim_tx(self, *a):
                return 0

        bus = VirtualBus()
        c = CNodeLibrary.__new__(CNodeLibrary)      # a C node without building one
        c.lib, c.endpoint = Lib(), Endpoint(bus, 'cnode')
        c._id, c._fd, c._data = ctypes.c_uint32(), ctypes.c_uint8(), (ctypes.c_uint8 * 64)()
        bus.c_nodes.append(c)
        sender = bus._endpoint('py')
        bus.transmit(sender, Frame(0x0A, b'\x01\xc0', False, False))           # standard: not DroneCAN
        bus.transmit(sender, Frame(0x1001550A, b'\x01\xc0', False, True))
        bus.step(0.001)
        self.assertEqual(c.lib.ids, [0x1001550A])


if __name__ == '__main__':
    unittest.main()
