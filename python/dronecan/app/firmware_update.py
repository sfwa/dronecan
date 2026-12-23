#
# sfwa-dronecan: firmware update client (uavcan.protocol.file.BeginFirmwareUpdate).  MIT licence.
#
"""Update a node's firmware: serve the image with a FileServer and ask the node to fetch it.

    server = dronecan.app.file_server.FileServer(node, [image_dir])
    updater = FirmwareUpdater(node, 42, 'firmware.bin', on_done=lambda ok, why: print(ok, why))

The node acknowledges BeginFirmwareUpdate, reads the image with uavcan.protocol.file.Read
(served by the FileServer), and comes back in operational mode.  That is success only if it was
served the image to its end, when this node saw it read the image at all.  Progress is the highest
file offset the node has read so far.
"""
import os

import dronecan


class FirmwareUpdater(object):
    REQUEST_TIMEOUT = 1.0
    REQUEST_RETRIES = 5
    UPDATE_TIMEOUT = 300.0
    READ_SIZE = 256                          # the capacity of file.Read's data

    def __init__(self, node, target_node_id, image_path, on_done=None, on_progress=None):
        self.node = node
        self.target = target_node_id
        self.image_path = image_path
        self._remote_path = os.path.basename(image_path)      # the path the node is asked to read
        self.image_size = None
        self.on_done = on_done
        self.on_progress = on_progress
        self.read_offset = 0
        self.state = 'requesting'
        self._started = node._clock() if hasattr(node, '_clock') else None
        self._saw_update_mode = False
        self._image_read_ok = False          # the file server answered a read of the image
        self._read_error = None              # or the error it answered with
        self._image_end_read = False         # an answered read reached the end of the image
        self._image_reads = {}               # the node's reads awaiting an answer: transfer ID to offset
        self._hook = node.add_transfer_hook(self._on_transfer)
        self._status = node.add_handler(dronecan.uavcan.protocol.NodeStatus, self._on_status)
        self._timer = node.periodic(1.0, self._check_timeout)
        try:
            self.image_size = os.path.getsize(image_path)
        except OSError:
            pass
        try:
            self._begin(self.REQUEST_RETRIES)
        except BaseException:
            # The caller gets no updater to close (an anonymous node, a refused frame): the hook,
            # handler and timer must not keep this one running (sfwa-dronecan).
            self.state = 'failed'
            self._unregister()
            raise

    def _unregister(self):
        for h in (self._hook, self._status, self._timer):
            try:
                h.remove()
            except Exception:
                pass

    def _finish(self, ok, why):
        if self.state in ('done', 'failed'):
            return
        self.state = 'done' if ok else 'failed'
        self._unregister()
        if self.on_done:
            self.on_done(ok, why)

    def _begin(self, retries):
        req = dronecan.uavcan.protocol.file.BeginFirmwareUpdate.Request(
            source_node_id=self.node.node_id, image_file_remote_path=dronecan.uavcan.protocol.file.Path(
                path=self._remote_path))

        def done(e):
            if e is None:
                if retries > 0:
                    self._begin(retries - 1)
                else:
                    self._finish(False, 'node did not answer BeginFirmwareUpdate')
                return
            err = e.response.error
            if err != e.response.ERROR_OK and err != e.response.ERROR_IN_PROGRESS:
                self._finish(False, 'node refused the update (error %d: %s)' % (err, e.response.optional_error_message))
                return
            self.state = 'updating'
        self.node.request(req, self.target, done, timeout=self.REQUEST_TIMEOUT)

    def _on_transfer(self, t):
        # Watch the node's reads of this image, and the FileServer's answers to them; any other
        # file it reads says nothing about this update. A node may start reading before its
        # answer to BeginFirmwareUpdate arrives, so reads count from the request on; progress is
        # reported once the node has accepted.
        if self.state not in ('requesting', 'updating') or not t.service_not_message:
            return
        read = dronecan.uavcan.protocol.file.Read
        p = t.payload
        if hasattr(p, '_type'):                                    # received: decoded
            if dronecan.get_dronecan_data_type(p).full_name != 'uavcan.protocol.file.Read':
                return
        elif t.data_type_id != read.default_dtid:                  # sent: encoded
            return
        direction = getattr(t, 'direction', None)
        # Only reads of this node's file server: hooks also see the node reading the same name
        # from another server, promiscuously (sfwa-dronecan).
        if direction == 'rx' and t.request_not_response and t.source_node_id == self.target \
                and t.dest_node_id == self.node.node_id:
            if bytes(bytearray(p.path.path)).decode('utf-8', 'replace') != self._remote_path:
                return
            self._image_reads[t.transfer_id] = p.offset
            if self.state == 'updating':
                self.read_offset = max(self.read_offset, p.offset)
                if self.on_progress:
                    self.on_progress(self.read_offset, self.image_size)
        elif direction == 'tx' and not t.request_not_response and t.dest_node_id == self.target \
                and t.transfer_id in self._image_reads:
            # A request is no proof the node is updating: the image may be missing or unreadable.
            # A successful answer is (sfwa-dronecan).
            offset = self._image_reads.pop(t.transfer_id)
            if not hasattr(p, 'error'):
                p = read.Response()
                try:
                    p._load(bytes(t.payload), not t.canfd)
                except ValueError:
                    return
            # The latest answer wins: a failed read after good ones aborts the update, and a
            # good read after a failed one means the node retried (sfwa-dronecan).
            if p.error.value == p.error.OK:
                self._image_read_ok = True
                self._read_error = None
                # A read shorter than its capacity is the end of the file (48.Read.uavcan); a node
                # that knows the image's size may stop at the last full one (sfwa-dronecan).
                if len(p.data) < self.READ_SIZE or \
                        (self.image_size is not None and offset + len(p.data) >= self.image_size):
                    self._image_end_read = True
            else:
                self._image_read_ok = False
                self._read_error = p.error.value

    def _on_status(self, e):
        if e.transfer.source_node_id != self.target or self.state != 'updating':
            return
        mode = e.message.mode
        if mode == e.message.MODE_SOFTWARE_UPDATE:
            self._saw_update_mode = True
        elif mode == e.message.MODE_OPERATIONAL:
            if self._read_error is not None:
                self._finish(False, 'node could not read the image (file error %d)' % self._read_error)
            elif self._image_read_ok and not self._image_end_read:
                # It gave up on the image (or the link did), and runs what it had before.
                self._finish(False, 'node stopped reading the image at offset %d%s' % (
                    self.read_offset, '' if self.image_size is None else ' of %d' % self.image_size))
            elif self._saw_update_mode or self._image_read_ok:
                self._finish(True, 'node is back in operational mode')

    def _check_timeout(self):
        if self._started is not None and self.node._clock() - self._started > self.UPDATE_TIMEOUT:
            self._finish(False, 'timed out')
