#
# sfwa-dronecan: firmware update client (uavcan.protocol.file.BeginFirmwareUpdate).  MIT licence.
#
"""Update a node's firmware: serve the image with a FileServer and ask the node to fetch it.

    server = dronecan.app.file_server.FileServer(node, [image_dir])
    updater = FirmwareUpdater(node, 42, 'firmware.bin', on_done=lambda ok, why: print(ok, why))

The node acknowledges BeginFirmwareUpdate, reads the image with uavcan.protocol.file.Read
(served by the FileServer), and comes back in operational mode.  Progress is the highest file
offset the node has read so far.
"""
import os

import dronecan


class FirmwareUpdater(object):
    REQUEST_TIMEOUT = 1.0
    REQUEST_RETRIES = 5
    UPDATE_TIMEOUT = 300.0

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
        self._hook = node.add_transfer_hook(self._on_transfer)
        self._status = node.add_handler(dronecan.uavcan.protocol.NodeStatus, self._on_status)
        self._timer = node.periodic(1.0, self._check_timeout)
        try:
            self.image_size = os.path.getsize(image_path)
        except OSError:
            pass
        self._begin(self.REQUEST_RETRIES)

    def _finish(self, ok, why):
        if self.state in ('done', 'failed'):
            return
        self.state = 'done' if ok else 'failed'
        for h in (self._hook, self._status, self._timer):
            try:
                h.remove()
            except Exception:
                pass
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
        # Watch the node's reads of this image (the FileServer answers them) while updating; any
        # other file it reads says nothing about this update.
        if getattr(t, 'direction', None) != 'rx' or t.source_node_id != self.target or not t.service_not_message:
            return
        if self.state != 'updating' or not t.request_not_response:
            return
        p = t.payload
        if dronecan.get_dronecan_data_type(p).full_name != 'uavcan.protocol.file.Read':
            return
        if bytes(bytearray(p.path.path)).decode('utf-8', 'replace') != self._remote_path:
            return
        self.read_offset = max(self.read_offset, p.offset)
        self._saw_update_mode = True         # reading the image is as good as reporting the mode
        if self.on_progress:
            self.on_progress(self.read_offset, self.image_size)

    def _on_status(self, e):
        if e.transfer.source_node_id != self.target or self.state != 'updating':
            return
        mode = e.message.mode
        if mode == e.message.MODE_SOFTWARE_UPDATE:
            self._saw_update_mode = True
        elif self._saw_update_mode and mode == e.message.MODE_OPERATIONAL:
            self._finish(True, 'node is back in operational mode')

    def _check_timeout(self):
        if self._started is not None and self.node._clock() - self._started > self.UPDATE_TIMEOUT:
            self._finish(False, 'timed out')
