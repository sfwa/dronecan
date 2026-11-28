#
# Copyright (C) 2014-2015  UAVCAN Development Team  <uavcan.org>
#
# This software is distributed under the terms of the MIT License.
#
# Author: Ben Dyer <ben_dyer@mac.com>
#         Pavel Kirienko <pavel.kirienko@zubax.com>
#

from __future__ import division, absolute_import, print_function, unicode_literals
from logging import getLogger
from dronecan import uavcan

logger = getLogger(__name__)


class LogMessageMonitor(object):
    def __init__(self, node):
        self._handle = node.add_handler(uavcan.protocol.debug.LogMessage, self._on_message)  # @UndefinedVariable

    def close(self):
        self._handle.remove()

    def _on_message(self, e):
        logmsg = "LogMessageMonitor [#{0:03d}:{1}] {2}"\
            .format(e.transfer.source_node_id, e.message.source.decode(errors='replace'),
                    e.message.text.decode(errors='replace'))
        levels = (logger.debug, logger.info, logger.warning, logger.error)
        level = e.message.level.value
        if 0 <= level < len(levels):
            levels[level](logmsg)
        else:
            # sfwa-dronecan: levels 4..7 are representable but not defined; logged as errors
            # with the level shown, not dropped with an IndexError.
            logger.error('%s (log level %d)', logmsg, level)
