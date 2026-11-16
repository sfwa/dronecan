#!/usr/bin/env python3
"""Serialization harness for pydronecan.

Usage: pydronecan_harness.py <pydronecan dir> <vectors.json> <out.json> <dsdl dir>...

Encodes and decodes every case the way a pydronecan node does: TAO on for
classic CAN and off for CAN FD (Transfer uses tao=not canfd), and no payload
length checks beyond what _unpack itself does (Transfer.from_frames performs
none).  An exception while encoding or decoding counts as an error result.
"""

import json
import math
import sys


def main():
    pydronecan_dir, vectors_path, out_path = sys.argv[1:4]
    dsdl_dirs = sys.argv[4:]
    sys.path.insert(0, pydronecan_dir)
    import dronecan
    from dronecan import transport

    dronecan.load_dsdl(*dsdl_dirs)

    def instance(type_name, part):
        dtype = dronecan.TYPENAMES[type_name]
        if part == 'request':
            return dtype.Request()
        if part == 'response':
            return dtype.Response()
        return dtype._instantiate()

    def to_native(v):
        if isinstance(v, str):
            return float(v)
        return v

    def populate(obj, value):
        for name, v in value.items():
            field = obj._fields[name]
            if isinstance(field, transport.CompoundValue):
                populate(field, v)
                if obj._fields and is_union(obj):
                    transport.switch_union_field(obj, name)
            elif isinstance(field, transport.ArrayValue):
                del field[:]
                for item in v:
                    if isinstance(item, dict):
                        new = field.new_item()
                        populate(new, item)
                        field.append(new)
                    else:
                        field.append(to_native(item))
                if is_union(obj):
                    transport.switch_union_field(obj, name)
            else:
                setattr(obj, name, to_native(v))

    def is_union(obj):
        t = obj._type
        mode = getattr(obj, '_mode', None)
        if t.kind == t.KIND_SERVICE:
            return t.request_union if mode == 'request' else t.response_union
        return t.union

    def jsonable(x):
        if isinstance(x, float):
            if math.isnan(x):
                return 'nan'
            if math.isinf(x):
                return 'inf' if x > 0 else '-inf'
        return x

    def dump(obj):
        if isinstance(obj, transport.CompoundValue):
            if is_union(obj):
                name = transport.get_active_union_field(obj) or list(obj._fields.keys())[0]
                return {name: dump(obj._fields[name])}
            return {k: dump(v) for k, v in obj._fields.items()
                    if not isinstance(v, transport.VoidValue)}
        if isinstance(obj, transport.ArrayValue):
            return [dump(x) for x in obj]
        if isinstance(obj, transport.PrimitiveValue):
            return jsonable(obj.value)
        return jsonable(obj)

    with open(vectors_path) as f:
        cases = json.load(f)['cases']

    results = {}
    for case in cases:
        tao = case['mode'] == 'classic'
        r = {}
        if case['kind'] == 'codec':
            try:
                obj = instance(case['type'], case['part'])
                populate(obj, case['value'])
                bits = obj._pack(tao=tao)
                r['encode'] = {'status': 'ok', 'bytes': bytes(transport.bytes_from_bits(bits)).hex().upper()}
            except Exception as ex:  # noqa: BLE001 - any failure is a result
                r['encode'] = {'status': 'error', 'detail': '%s: %s' % (type(ex).__name__, ex)}
        payload = case.get('bytes') or r.get('encode', {}).get('bytes')
        if payload is not None:
            try:
                obj = instance(case['type'], case['part'])
                obj._unpack(transport.bits_from_bytes(bytes.fromhex(payload)), tao)
                r['decode'] = {'status': 'ok', 'value': dump(obj)}
            except Exception as ex:  # noqa: BLE001
                r['decode'] = {'status': 'error', 'detail': '%s: %s' % (type(ex).__name__, ex)}
        results[case['id']] = r

    signatures = {}
    for name, dtype in sorted(dronecan.TYPENAMES.items()):
        signatures[name] = '%016X' % dtype.get_data_type_signature()

    with open(out_path, 'w') as f:
        json.dump({'implementation': 'pydronecan', 'cases': results, 'signatures': signatures}, f, indent=1)


if __name__ == '__main__':
    main()
