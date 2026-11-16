"""asyncio adapter for dronecan.node.Node.

    node = dronecan.make_node('mcast:0', node_id=100)
    async def main():
        runner = asyncio.ensure_future(sfwa_dronecan.aio.spin(node))
        info = await sfwa_dronecan.aio.request(node, dronecan.uavcan.protocol.GetNodeInfo.Request(), 42)
        msg = await sfwa_dronecan.aio.wait_for(node, dronecan.uavcan.protocol.NodeStatus, timeout=2)

The node still runs on one thread: spin() polls the driver without blocking and yields to the
event loop between polls, so handlers and futures complete inside the loop.
"""
import asyncio


async def spin(node, poll_interval=0.001):
    """Run the node forever (cancel the task to stop)."""
    while True:
        node.spin(0)
        await asyncio.sleep(poll_interval)


def request(node, payload, dest_node_id, priority=None, timeout=None, canfd=None):
    """Send a request; the future resolves to the response event, or raises TimeoutError."""
    loop = asyncio.get_event_loop()
    fut = loop.create_future()

    def done(e):
        if fut.done():
            return
        if e is None:
            fut.set_exception(asyncio.TimeoutError('no response from node %d' % dest_node_id))
        else:
            fut.set_result(e)
    node.request(payload, dest_node_id, done, priority=priority, timeout=timeout, canfd=canfd)
    return fut


async def wait_for(node, dronecan_type, predicate=None, timeout=None):
    """The next event of `dronecan_type` (matching `predicate`), or asyncio.TimeoutError."""
    loop = asyncio.get_event_loop()
    fut = loop.create_future()

    def handler(e):
        if not fut.done() and (predicate is None or predicate(e)):
            fut.set_result(e)
    h = node.add_handler(dronecan_type, handler)
    try:
        return await asyncio.wait_for(fut, timeout)
    finally:
        h.remove()


def broadcast(node, payload, priority=None, canfd=None):
    node.broadcast(payload, priority=priority, canfd=canfd)
