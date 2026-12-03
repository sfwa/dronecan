#
# sfwa-dronecan: parameter client (uavcan.protocol.param).  MIT licence.
#
"""Read, write, save and erase a remote node's parameters.

    client = ParamClient(node, 42)
    client.fetch_all(lambda params: print({p.name: p.value for p in params}))
    client.set('ESC_INDEX', 3, lambda p: print(p))
    client.save(lambda ok: print('saved' if ok else 'failed'))

Callbacks run from node.spin().  A parameter is reported as Param(name, value, default,
minimum, maximum); value fields are Python ints, floats, bools, strings or None (empty).
"""
import collections

import dronecan

Param = collections.namedtuple('Param', 'index name value default minimum maximum')


def _value(v):
    """Python value of a uavcan.protocol.param.Value / NumericValue union."""
    if v is None:
        return None
    field = dronecan.get_active_union_field(v)
    if field in (None, 'empty'):
        return None
    x = getattr(v, field)
    if field == 'string_value':
        return x.decode('utf-8', 'replace') if hasattr(x, 'decode') else str(x)     # remote text
    if field == 'boolean_value':
        return bool(x)
    return x


def _set_value(target, value):
    if value is None:
        target.empty = dronecan.uavcan.protocol.param.Empty()
    elif isinstance(value, bool):
        target.boolean_value = value
    elif isinstance(value, int):
        target.integer_value = value
    elif isinstance(value, float):
        target.real_value = value
    else:
        target.string_value = str(value)


class ParamClient(object):
    TIMEOUT = 1.0
    RETRIES = 3
    MAX_INDEX = (1 << 13) - 1     # GetSet.Request.index is uint13: a larger index saturates to this

    def __init__(self, node, target_node_id, priority=None):
        self.node = node
        self.target = target_node_id
        self.priority = priority

    def _request(self, payload, on_response, retries=None):
        retries = self.RETRIES if retries is None else retries

        def done(e):
            if e is None and retries > 0:
                self._request(payload, on_response, retries - 1)
            else:
                on_response(e.response if e is not None else None)
        self.node.request(payload, self.target, done, priority=self.priority, timeout=self.TIMEOUT)

    @staticmethod
    def _param(index, r):
        name = r.name.decode('utf-8', 'replace') if hasattr(r.name, 'decode') else str(r.name)    # remote text
        return Param(index, name, _value(r.value),
                     _value(r.default_value), _value(r.min_value), _value(r.max_value))

    def get(self, name_or_index, callback):
        """callback(Param or None)."""
        req = dronecan.uavcan.protocol.param.GetSet.Request()
        if isinstance(name_or_index, int):
            if not 0 <= name_or_index <= self.MAX_INDEX:
                raise ValueError('parameter index %d is outside 0..%d' % (name_or_index, self.MAX_INDEX))
            req.index = index = name_or_index
        else:
            req.name = name_or_index
            index = None                # the response does not say which index the name has

        def done(r):
            callback(None if r is None or len(r.name) == 0 else self._param(index, r))
        self._request(req, done)

    def set(self, name, value, callback=None):
        """Write a value; callback(Param or None) with the value the node reports back."""
        req = dronecan.uavcan.protocol.param.GetSet.Request(name=name)
        _set_value(req.value, value)

        def done(r):
            if callback:
                callback(None if r is None or len(r.name) == 0 else self._param(None, r))
        self._request(req, done)

    def fetch_all(self, callback, progress=None):
        """Read every parameter by index; callback(list of Param), or None if the node stops
        answering."""
        params = []

        def next_index(r):
            if r is None:
                callback(None)
                return
            if len(r.name) == 0:
                callback(params)
                return
            params.append(self._param(len(params), r))
            if progress:
                progress(params[-1])
            if len(params) > self.MAX_INDEX:
                callback(params)        # the last index a request can name: asking again repeats it
                return
            self._request(dronecan.uavcan.protocol.param.GetSet.Request(index=len(params)), next_index)
        self._request(dronecan.uavcan.protocol.param.GetSet.Request(index=0), next_index)

    def _opcode(self, opcode, callback):
        req = dronecan.uavcan.protocol.param.ExecuteOpcode.Request(opcode=opcode)

        def done(r):
            if callback:
                callback(bool(r is not None and r.ok))
        self._request(req, done)

    def save(self, callback=None):
        self._opcode(dronecan.uavcan.protocol.param.ExecuteOpcode.Request().OPCODE_SAVE, callback)

    def erase(self, callback=None):
        self._opcode(dronecan.uavcan.protocol.param.ExecuteOpcode.Request().OPCODE_ERASE, callback)
