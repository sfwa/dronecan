"""Convert between Python values and the C core's flat value list.

A message is a dict of field values; a union is a dict with exactly one key; arrays are
lists; floats may also be given as 'inf', '-inf' or 'nan'.  The value list follows the C
API (dronecan_core.h): one value per primitive, a COUNT before each dynamic array's items,
a TAG before a union's selected field, nothing for void fields.
"""

BOOL, UINT, INT, FLOAT, COUNT, TAG = 1, 2, 3, 4, 5, 6
U64 = (1 << 64) - 1
I64_MIN, I64_MAX = -(1 << 63), (1 << 63) - 1


def _part(t, part_name):
    return t.response if part_name == 'response' else t.request


def _scalar(ptype, v, out):
    if ptype.kind == 'float':
        out.append((FLOAT, float(v)))
        return
    if isinstance(v, bool):
        out.append((BOOL, int(v)))
        return
    v = int(v)
    if ptype.cast == 'truncated':
        v &= U64                                   # same low bits the field keeps
        out.append((UINT, v))
    elif v < 0:
        out.append((INT, max(v, I64_MIN)))         # clamping first gives the same saturated result
    else:
        out.append((UINT, min(v, U64)))


def _field(ftype, v, out):
    if ftype.category == 'primitive':
        _scalar(ftype, v, out)
    elif ftype.category == 'compound':
        _body(ftype.request, v, out)
    elif ftype.category == 'array':
        if ftype.mode == 'dynamic':
            out.append((COUNT, len(v)))
        elif len(v) != ftype.max_size:
            raise ValueError('static array needs exactly %d items' % ftype.max_size)
        for item in v:
            _field(ftype.element, item, out)


def _body(part, value, out):
    if part.union:
        if len(value) != 1:
            raise ValueError('a union value needs exactly one field')
        (name, v), = value.items()
        names = [f.name for f in part.fields]
        out.append((TAG, names.index(name)))
        _field(part.fields[names.index(name)].type, v, out)
        return
    for f in part.fields:
        if f.name is None:
            continue
        if f.name not in value:
            raise ValueError('missing field %s' % f.name)
        _field(f.type, value[f.name], out)


def to_values(t, part_name, value):
    out = []
    _body(_part(t, part_name), value, out)
    return out


def from_values(t, part_name, values):
    it = iter(values)

    def take(kind):
        k, v = next(it)
        if k != kind and not (kind == UINT and k in (UINT, INT)):
            raise ValueError('expected value kind %d, got %d' % (kind, k))
        return v

    def field(ftype):
        if ftype.category == 'primitive':
            if ftype.kind == 'bool':
                return bool(take(BOOL))
            if ftype.kind == 'float':
                return take(FLOAT)
            return take(INT if ftype.kind == 'int' else UINT)
        if ftype.category == 'compound':
            return body(ftype.request)
        n = take(COUNT) if ftype.mode == 'dynamic' else ftype.max_size
        return [field(ftype.element) for _ in range(n)]

    def body(part):
        if part.union:
            tag = take(TAG)
            f = part.fields[tag]
            return {f.name: field(f.type)}
        return {f.name: field(f.type) for f in part.fields if f.name is not None}

    result = body(_part(t, part_name))
    if next(it, None) is not None:
        raise ValueError('values left over')
    return result
