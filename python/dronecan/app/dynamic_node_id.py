#
# Copyright (C) 2014-2015  UAVCAN Development Team  <uavcan.org>
#
# This software is distributed under the terms of the MIT License.
#
# Author: Ben Dyer <ben_dyer@mac.com>
#         Pavel Kirienko <pavel.kirienko@zubax.com>
#

from __future__ import division, absolute_import, print_function, unicode_literals
import time
import sqlite3
from logging import getLogger
import dronecan
from dronecan import UAVCANException
from dronecan import uavcan

logger = getLogger(__name__)


def _unique_id_to_string(uid):
    return ' '.join(['%02X' % x for x in bytearray(uid)]) if uid else None


class CentralizedServer(object):
    QUERY_TIMEOUT = uavcan.protocol.dynamic_node_id.Allocation().FOLLOWUP_TIMEOUT_MS / 1000  # @UndefinedVariable
    DEFAULT_NODE_ID_RANGE = 1, 125
    DATABASE_STORAGE_MEMORY = ':memory:'

    class AllocationTable(object):
        def __init__(self, path):
            self.db = sqlite3.connect(path)  # @UndefinedVariable

            self._modify('''CREATE TABLE IF NOT EXISTS `allocation` (
            `node_id`   INTEGER NOT NULL UNIQUE,
            `unique_id` blob,
            `ts`        time NOT NULL DEFAULT CURRENT_TIMESTAMP,
            PRIMARY KEY(node_id));''')

        def _modify(self, what, *args):
            c = self.db.cursor()
            c.execute(what, args)   # Tuple!
            self.db.commit()

        def close(self):
            self.db.close()

        def set(self, unique_id, node_id):
            if unique_id is not None and unique_id == bytes([0] * len(unique_id)):
                unique_id = None
            if unique_id is not None:
                unique_id = sqlite3.Binary(unique_id)
            logger.debug('[CentralizedServer] AllocationTable update: %d %s', node_id, _unique_id_to_string(unique_id))
            c = self.db.cursor()
            if unique_id is not None:
                # sfwa-dronecan: a unique ID is bound to one node ID. The ID it moves away from stays
                # occupied, bound to no unique ID, until the table is cleared (rows written in the
                # same second share a timestamp, so keeping both bindings left get_node_id to pick
                # either one).
                c.execute('''update allocation set unique_id = NULL where unique_id = ? and node_id != ?''',
                          (unique_id, node_id))
            c.execute('''insert or replace into allocation (node_id, unique_id) values (?, ?);''',
                      (node_id, unique_id))
            self.db.commit()

        def get_node_id(self, unique_id):
            assert isinstance(unique_id, bytes)
            c = self.db.cursor()
            c.execute('''select node_id from allocation where unique_id = ? order by ts desc limit 1''',
                      (unique_id,))
            res = c.fetchone()
            return res[0] if res else None

        def get_unique_id(self, node_id):
            assert isinstance(node_id, int)
            c = self.db.cursor()
            c.execute('''select unique_id from allocation where node_id = ?''', (node_id,))
            res = c.fetchone()
            return res[0] if res else None

        def is_known_node_id(self, node_id):
            assert isinstance(node_id, int)
            c = self.db.cursor()
            c.execute('''select count(*) from allocation where node_id = ?''', (node_id,))
            return c.fetchone()[0] > 0

        def get_entries(self):
            c = self.db.cursor()
            c.execute('''select unique_id, node_id from allocation order by ts desc''')
            return list(c.fetchall())

    def __init__(self, node, node_monitor, database_storage=None, dynamic_node_id_range=None):
        """
        :param node: Node instance.

        :param node_monitor: Instance of NodeMonitor.

        :param database_storage: Path to the file where the instance will keep the allocation table.
                                 If not provided, the allocation table will be kept in memory.

        :param dynamic_node_id_range: Range of node ID available for dynamic allocation; defaults to [1, 125].
        """
        self._clock = getattr(node, '_clock', time.monotonic)   # simulated time on a virtual bus
        if node.is_anonymous:
            raise UAVCANException('Dynamic node ID server cannot be launched on an anonymous node')

        self._dynamic_node_id_range = dynamic_node_id_range or CentralizedServer.DEFAULT_NODE_ID_RANGE
        low, high = self._dynamic_node_id_range
        if not (isinstance(low, int) and isinstance(high, int) and 1 <= low <= high <= 125):
            # sfwa-dronecan: the response's node_id is 7 bits and 126, 127 are reserved for
            # maintenance tools, so a range outside 1..125 would record one ID and send another.
            raise ValueError('dynamic node ID range %r must be ordered and within 1..125'
                             % (self._dynamic_node_id_range,))

        self._node_monitor = node_monitor

        self._allocation_table = CentralizedServer.AllocationTable(database_storage or self.DATABASE_STORAGE_MEMORY)
        self._query = bytes()
        self._query_timestamp = 0
        self._node_monitor_event_handle = node_monitor.add_update_handler(self._handle_monitor_event)

        self._handle = node.add_handler(uavcan.protocol.dynamic_node_id.Allocation,  # @UndefinedVariable
                                        self._on_allocation_message)

        self._allocation_table.set(node.node_info.hardware_version.unique_id.to_bytes(), node.node_id)

        # Initializing the table
        for entry in node_monitor.find_all(lambda _: True):
            unique_id = entry.info.hardware_version.unique_id.to_bytes() if entry.info else None
            self._allocation_table.set(unique_id, entry.node_id)

    def get_allocation_table(self):
        return self._allocation_table.get_entries()

    def _handle_monitor_event(self, event):
        if event.event_id not in (event.EVENT_ID_NEW, event.EVENT_ID_INFO_UPDATE):
            return # don't care about nodes going offline or other such things
        # unique ID might not be available if we see a node not participating in
        # DNA and haven't got it or it didn't share that
        unique_id = event.entry.info.hardware_version.unique_id.to_bytes() if event.entry.info else None
        if unique_id is not None and unique_id == bytes(len(unique_id)):
            unique_id = None        # all zeros: the node did not say who it is
        node_id = event.entry.node_id
        recorded = self._allocation_table.get_unique_id(node_id)
        if recorded is None:
            # set unique ID for this node ID (possibly to None in case we never get one)
            self._allocation_table.set(unique_id, node_id)
        elif unique_id is not None and bytes(recorded) != unique_id:
            # sfwa-dronecan: a different node now holds an ID allocated earlier (say one configured
            # statically). Record the node that holds it, so the node it was allocated to gets a
            # free ID when it next asks instead of the same one again. A node whose unique ID is
            # not known yet may be the allocated node itself, back online: its mapping is kept.
            logger.warning('[CentralizedServer] Node ID %d, allocated to %s, is used by %s', node_id,
                           _unique_id_to_string(recorded), _unique_id_to_string(unique_id))
            self._allocation_table.set(unique_id, node_id)

    def close(self):
        """Stops the instance and closes the allocation table storage.
        """
        self._handle.remove()
        self._node_monitor_event_handle.remove()
        self._allocation_table.close()

    def _on_allocation_message(self, e):
        # TODO: request validation

        # Centralized allocator cannot co-exist with other allocators; this is a network configuration error.
        if e.transfer.source_node_id != 0:
            logger.warning('[CentralizedServer] Message from another allocator ignored: %r', e)
            return

        # We can't grant allocations as long as there are undiscovered nodes - see specification
        if not self._node_monitor.are_all_nodes_discovered():
            logger.info('[CentralizedServer] Request ignored: not all nodes are discovered')
            return

        # The local state must be reset after the specified timeout
        if len(self._query) and self._clock() - self._query_timestamp > CentralizedServer.QUERY_TIMEOUT:
            self._query = bytes()
            logger.info("[CentralizedServer] Query timeout, resetting query")

        # Handling the message
        if e.message.first_part_of_unique_id and len(e.message.unique_id) == 16:
            # CAN FD: the whole unique ID in one request goes straight to allocation
            self._query = e.message.unique_id.to_bytes()
            self._query_timestamp = e.transfer.ts_monotonic
            logger.debug("[CentralizedServer] Got single-stage dynamic ID request for %s",
                         _unique_id_to_string(self._query))
            self._allocate(e)

        elif e.message.first_part_of_unique_id:
            # First-phase messages trigger a second-phase query
            self._query = e.message.unique_id.to_bytes()
            self._query_timestamp = e.transfer.ts_monotonic

            response = uavcan.protocol.dynamic_node_id.Allocation()  # @UndefinedVariable
            response.first_part_of_unique_id = 0
            response.node_id = 0
            response.unique_id.from_bytes(self._query)
            e.node.broadcast(response)

            logger.debug("[CentralizedServer] Got first-stage dynamic ID request for %s",
                         _unique_id_to_string(self._query))

        elif len(e.message.unique_id) == 6 and len(self._query) == 6:
            # Second-phase messages trigger a third-phase query
            self._query += e.message.unique_id.to_bytes()
            self._query_timestamp = e.transfer.ts_monotonic

            response = uavcan.protocol.dynamic_node_id.Allocation()  # @UndefinedVariable
            response.first_part_of_unique_id = 0
            response.node_id = 0
            response.unique_id.from_bytes(self._query)
            e.node.broadcast(response)
            logger.debug("[CentralizedServer] Got second-stage dynamic ID request for %s",
                         _unique_id_to_string(self._query))

        elif len(e.message.unique_id) == 4 and len(self._query) == 12:
            # Third-phase messages trigger an allocation
            self._query += e.message.unique_id.to_bytes()
            self._query_timestamp = e.transfer.ts_monotonic

            logger.debug("[CentralizedServer] Got third-stage dynamic ID request for %s",
                         _unique_id_to_string(self._query))

            self._allocate(e)

    def _held_by_unidentified_node(self, node_id):
        """True when a node is online on node_id and its unique ID is not known."""
        try:
            entry = self._node_monitor.get(node_id)
        except KeyError:
            return False                # offline: the binding stands
        uid = entry.info.hardware_version.unique_id.to_bytes() if entry.info else None
        return uid is None or uid == bytes(len(uid))

    def _allocate(self, e):
        """Answer a complete unique ID (self._query) with a node ID."""
        if not any(bytearray(self._query)):
            # An all-zero unique ID names no device: granting it would record no binding (the table
            # stores it as NULL), so every restart of an unprogrammed node would take another ID.
            logger.warning('[CentralizedServer] Request with an all-zero unique ID ignored')
            self._query = bytes()
            return
        node_requested_id = e.message.node_id
        node_allocated_id = self._allocation_table.get_node_id(self._query)
        if node_allocated_id and not 1 <= node_allocated_id <= 125:
            # sfwa-dronecan: 126 and 127 are reserved for maintenance tools, and allocation clients
            # refuse them. A binding there (a stored table, or a node seen on that ID) keeps the ID
            # occupied, bound to no unique ID once this one moves, and the unique ID is given a
            # free ID instead.
            logger.warning('[CentralizedServer] Node ID %d, bound to %s, is not allocatable; allocating another',
                           node_allocated_id, _unique_id_to_string(self._query))
            node_allocated_id = None
        if node_allocated_id and self._held_by_unidentified_node(node_allocated_id):
            # sfwa-dronecan: the node on that ID never said who it is (the monitor gave up asking),
            # so it may be another device: granting the ID could collide. The ID stays occupied,
            # bound to no unique ID, and this unique ID is given a free one.
            logger.warning('[CentralizedServer] Node ID %d, allocated to %s, is held by a node that did not '
                           'identify itself', node_allocated_id, _unique_id_to_string(self._query))
            self._allocation_table.set(None, node_allocated_id)
            node_allocated_id = None

        # If an ID was requested but not allocated yet, allocate the first
        # ID equal to or higher than the one that was requested
        if node_requested_id and not node_allocated_id:
            low, high = self._dynamic_node_id_range
            for node_id in range(max(node_requested_id, low), high + 1):   # within the range, both ends
                if not self._allocation_table.is_known_node_id(node_id):
                    node_allocated_id = node_id
                    break

        # If no ID was allocated in the above step (also if the requested
        # ID was zero), allocate the highest unallocated node ID
        if not node_allocated_id:
            for node_id in range(self._dynamic_node_id_range[1], self._dynamic_node_id_range[0] - 1, -1):
                if not self._allocation_table.is_known_node_id(node_id):
                    node_allocated_id = node_id
                    break

        if node_allocated_id:
            self._allocation_table.set(self._query, node_allocated_id)

            response = uavcan.protocol.dynamic_node_id.Allocation()  # @UndefinedVariable
            response.first_part_of_unique_id = 0
            response.node_id = node_allocated_id
            response.unique_id.from_bytes(self._query)
            e.node.broadcast(response)

            logger.info("[CentralizedServer] Allocated node ID %d to node with unique ID %s",
                        node_allocated_id, _unique_id_to_string(self._query))

            self._query = bytes()   # Resetting the state
        else:
            logger.error("[CentralizedServer] Couldn't allocate dynamic node ID")
