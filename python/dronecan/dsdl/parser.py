#
# pydronecan-compatible DSDL type model on sfwa-dronecan's DSDL frontend.  MIT licence.
#
# The classes, attribute names and computed values (bit lengths, signatures, value ranges,
# normalized definitions) match pydronecan's, so tools written against pydronecan, including
# dronecan_dsdlc, see the same model.  Parsing is done by sfwa_dronecan.dsdl.
#
import os
from io import StringIO
from logging import getLogger

from sfwa_dronecan import dsdl as frontend

from .signature import Signature, compute_signature
from .common import DsdlException, pretty_filename, bytes_from_crc64
from .type_limits import get_unsigned_integer_range, get_signed_integer_range, get_float_range

MAX_FULL_TYPE_NAME_LEN = 80
SERVICE_DATA_TYPE_ID_MAX = 255
MESSAGE_DATA_TYPE_ID_MAX = 65535

logger = getLogger(__name__)


class Type:
    """Common type description: `full_name` and `category` (any CATEGORY_*)."""
    CATEGORY_PRIMITIVE = 0
    CATEGORY_ARRAY = 1
    CATEGORY_COMPOUND = 2
    CATEGORY_VOID = 3

    def __init__(self, full_name, category):
        self.full_name = str(full_name)
        self.category = category

    def __str__(self):
        return self.get_normalized_definition()

    # A parsed type is a shared definition: copying a value (copy.deepcopy of a message, say)
    # keeps referring to the same type object rather than duplicating it.
    def __copy__(self):
        return self

    def __deepcopy__(self, memo):
        return self

    def get_data_type_signature(self):
        return None

    def get_normalized_definition(self):
        raise NotImplementedError('Pure virtual method')

    def get_max_bitlen(self):
        raise NotImplementedError('Pure virtual method')

    def get_min_bitlen(self):
        raise NotImplementedError('Pure virtual method')

    __repr__ = __str__


class PrimitiveType(Type):
    """bool, uintN, intN or floatN: `kind`, `bitlen`, `cast_mode`, `value_range`."""
    KIND_BOOLEAN = 0
    KIND_UNSIGNED_INT = 1
    KIND_SIGNED_INT = 2
    KIND_FLOAT = 3

    CAST_MODE_SATURATED = 0
    CAST_MODE_TRUNCATED = 1

    def __init__(self, kind, bitlen, cast_mode):
        self.kind = kind
        self.bitlen = bitlen
        self.cast_mode = cast_mode
        Type.__init__(self, self.get_normalized_definition(), Type.CATEGORY_PRIMITIVE)
        self.value_range = {
            PrimitiveType.KIND_BOOLEAN: get_unsigned_integer_range,
            PrimitiveType.KIND_UNSIGNED_INT: get_unsigned_integer_range,
            PrimitiveType.KIND_SIGNED_INT: get_signed_integer_range,
            PrimitiveType.KIND_FLOAT: get_float_range
        }[self.kind](bitlen)

    def get_normalized_definition(self):
        cast_mode = 'saturated' if self.cast_mode == PrimitiveType.CAST_MODE_SATURATED else 'truncated'
        primary_type = {
            PrimitiveType.KIND_BOOLEAN: 'bool',
            PrimitiveType.KIND_UNSIGNED_INT: 'uint' + str(self.bitlen),
            PrimitiveType.KIND_SIGNED_INT: 'int' + str(self.bitlen),
            PrimitiveType.KIND_FLOAT: 'float' + str(self.bitlen)
        }[self.kind]
        return cast_mode + ' ' + primary_type

    def validate_value_range(self, value):
        low, high = self.value_range
        if not low <= value <= high:
            error('Value [%s] is out of range %s', value, self.value_range)

    def get_max_bitlen(self):
        return self.bitlen

    def get_min_bitlen(self):
        return self.bitlen


class ArrayType(Type):
    """value_type[N] or value_type[<=N]: `value_type`, `mode` (any MODE_*), `max_size`."""
    MODE_STATIC = 0
    MODE_DYNAMIC = 1

    def __init__(self, value_type, mode, max_size):
        self.value_type = value_type
        self.mode = mode
        self.max_size = max_size
        Type.__init__(self, self.get_normalized_definition(), Type.CATEGORY_ARRAY)

    def get_normalized_definition(self):
        typedef = self.value_type.get_normalized_definition()
        return ('%s[<=%d]' if self.mode == ArrayType.MODE_DYNAMIC else '%s[%d]') % (typedef, self.max_size)

    def get_max_bitlen(self):
        payload_max_bitlen = self.max_size * self.value_type.get_max_bitlen()
        return {
            self.MODE_DYNAMIC: payload_max_bitlen + self.max_size.bit_length(),
            self.MODE_STATIC: payload_max_bitlen
        }[self.mode]

    def get_min_bitlen(self):
        if self.mode == self.MODE_STATIC:
            return self.value_type.get_min_bitlen() * self.max_size
        return 0

    def get_data_type_signature(self):
        return self.value_type.get_data_type_signature()

    @property
    def is_string_like(self):
        return self.mode == self.MODE_DYNAMIC and \
            self.value_type.category == Type.CATEGORY_PRIMITIVE and \
            self.value_type.bitlen == 8


class CompoundType(Type):
    """A message or service type.  See pydronecan for the full field description."""
    KIND_SERVICE = 0
    KIND_MESSAGE = 1

    def __init__(self, full_name, kind, source_file, default_dtid, version, source_text):
        Type.__init__(self, full_name, Type.CATEGORY_COMPOUND)
        self.source_file = source_file
        self.default_dtid = default_dtid
        self.version = version
        self.kind = kind
        self.source_text = source_text
        self.override_signature = None
        self._data_type_signature = None
        self._frontend = None            # sfwa_dronecan.dsdl.Compound, when parsed from a file

        def compute_max_bitlen(flds, union):
            if len(flds) == 0:
                return 0
            lens = [x.type.get_max_bitlen() for x in flds]
            if union:
                return max(lens) + max(len(flds) - 1, 1).bit_length()
            return sum(lens)

        def compute_min_bitlen(flds, union):
            if len(flds) == 0:
                return 0
            lens = [x.type.get_min_bitlen() for x in flds]
            if union:
                return min(lens) + max(len(flds) - 1, 1).bit_length()
            return sum(lens)

        if kind == CompoundType.KIND_SERVICE:
            self.request_fields = []
            self.response_fields = []
            self.request_constants = []
            self.response_constants = []
            self.get_max_bitlen_request = lambda: compute_max_bitlen(self.request_fields, self.request_union)
            self.get_max_bitlen_response = lambda: compute_max_bitlen(self.response_fields, self.response_union)
            self.get_min_bitlen_request = lambda: compute_min_bitlen(self.request_fields, self.request_union)
            self.get_min_bitlen_response = lambda: compute_min_bitlen(self.response_fields, self.response_union)
            self.request_union = False
            self.response_union = False
        elif kind == CompoundType.KIND_MESSAGE:
            self.fields = []
            self.constants = []
            self.get_max_bitlen = lambda: compute_max_bitlen(self.fields, self.union)
            self.get_min_bitlen = lambda: compute_min_bitlen(self.fields, self.union)
            self.union = False
        else:
            error('Compound type of unknown kind [%s]', kind)

    def _instantiate(self, *args, **kwargs):
        pass

    def __call__(self, *args, **kwargs):
        return self._instantiate(*args, **kwargs)

    def get_dsdl_signature_source_definition(self):
        txt = StringIO()
        txt.write(self.full_name + '\n')

        def adjoin(attrs):
            return txt.write('\n'.join(x.get_normalized_definition() for x in attrs) + '\n')

        if self.kind == CompoundType.KIND_SERVICE:
            if self.request_union:
                txt.write('\n@union\n')
            adjoin(self.request_fields)
            txt.write('\n---\n')
            if self.response_union:
                txt.write('\n@union\n')
            adjoin(self.response_fields)
        elif self.kind == CompoundType.KIND_MESSAGE:
            if self.union:
                txt.write('\n@union\n')
            adjoin(self.fields)
        else:
            error('Compound type of unknown kind [%s]', self.kind)
        return txt.getvalue().strip().replace('\n\n\n', '\n').replace('\n\n', '\n')

    def get_dsdl_signature(self):
        if self.override_signature is not None:
            return self.override_signature
        return compute_signature(self.get_dsdl_signature_source_definition())

    def get_normalized_definition(self):
        return self.full_name

    def get_data_type_signature(self):
        if self.override_signature is not None:
            # OVERRIDE_SIGNATURE is the whole wire signature, as the generator and the C library
            # take it: it is not extended with nested types' signatures (sfwa-dronecan; pydronecan
            # extended it, which no published type with the directive has a nested type to notice).
            return self.override_signature
        if self._data_type_signature is None:
            sig = Signature(self.get_dsdl_signature())
            fields = self.request_fields + self.response_fields if self.kind == CompoundType.KIND_SERVICE \
                else self.fields
            for field in fields:
                field_sig = field.type.get_data_type_signature()
                if field_sig is not None:
                    sig_value = sig.get_value()
                    sig.add(bytes_from_crc64(field_sig))
                    sig.add(bytes_from_crc64(sig_value))
            self._data_type_signature = sig.get_value()
        return self._data_type_signature


class VoidType(Type):
    """voidN padding: `bitlen`."""

    def __init__(self, bitlen):
        self.bitlen = bitlen
        Type.__init__(self, self.get_normalized_definition(), Type.CATEGORY_VOID)

    def get_normalized_definition(self):
        return 'void' + str(self.bitlen)

    def get_max_bitlen(self):
        return self.bitlen

    def get_min_bitlen(self):
        return self.bitlen


class Attribute:
    """A field or constant: `type` and `name`."""

    def __init__(self, type, name):  # noqa: A002
        self.type = type
        self.name = name

    def __str__(self):
        return self.get_normalized_definition()

    def get_normalized_definition(self):
        raise NotImplementedError('Pure virtual method')

    __repr__ = __str__


class Field(Attribute):
    """A field; a void field's name is None."""

    def get_normalized_definition(self):
        if self.type.category == self.type.CATEGORY_VOID:
            return self.type.get_normalized_definition()
        return '%s %s' % (self.type.get_normalized_definition(), self.name)


class Constant(Attribute):
    """A constant: `init_expression` as written (spaces removed), `value`, `string_value`."""

    def __init__(self, type, name, init_expression, value):  # noqa: A002
        Attribute.__init__(self, type, name)
        self.init_expression = init_expression
        self.value = value
        self.string_value = repr(value)

    def get_normalized_definition(self):
        return '%s %s = %s' % (self.type.get_normalized_definition(), self.name, self.init_expression)


def error(fmt, *args):
    raise DsdlException(fmt % args)


def enforce(cond, fmt, *args):
    if not cond:
        error(fmt, *args)


def bitlen_to_bytelen(x):
    return int((x + 7) / 8)


# ---- From the frontend's model to pydronecan's -------------------------------------------------

_KIND = {'bool': PrimitiveType.KIND_BOOLEAN, 'uint': PrimitiveType.KIND_UNSIGNED_INT,
         'int': PrimitiveType.KIND_SIGNED_INT, 'float': PrimitiveType.KIND_FLOAT}
_CAST = {'saturated': PrimitiveType.CAST_MODE_SATURATED, 'truncated': PrimitiveType.CAST_MODE_TRUNCATED}


class _Converter:
    def __init__(self):
        self.compounds = {}

    def type(self, t):
        if t.category == 'primitive':
            return PrimitiveType(_KIND[t.kind], t.bitlen, _CAST[t.cast])
        if t.category == 'void':
            return VoidType(t.bitlen)
        if t.category == 'array':
            return ArrayType(self.type(t.element), ArrayType.MODE_DYNAMIC if t.mode == 'dynamic' else
                             ArrayType.MODE_STATIC, t.max_size)
        return self.compound(t)

    def constant(self, c):
        ct = self.type(c.type)
        if ct.kind == PrimitiveType.KIND_FLOAT:
            value = float(c.value)
        else:
            value = int(c.value)
        return Constant(ct, c.name, ''.join(c.text.split()), value)

    def compound(self, t):
        got = self.compounds.get(t.full_name)
        if got is not None:
            return got
        text = ''
        if t.path:
            try:
                with open(t.path) as f:
                    text = f.read()
            except OSError:
                pass
        kind = CompoundType.KIND_SERVICE if t.kind == 'service' else CompoundType.KIND_MESSAGE
        c = CompoundType(t.full_name, kind, t.path, t.default_id, None, text)
        self.compounds[t.full_name] = c
        c.override_signature = t.override_signature
        c._frontend = t
        if kind == CompoundType.KIND_SERVICE:
            c.request_fields = [Field(self.type(f.type), f.name) for f in t.request.fields]
            c.response_fields = [Field(self.type(f.type), f.name) for f in t.response.fields]
            c.request_constants = [self.constant(k) for k in t.request.constants]
            c.response_constants = [self.constant(k) for k in t.response.constants]
            c.request_union = t.request.union
            c.response_union = t.response.union
        else:
            c.fields = [Field(self.type(f.type), f.name) for f in t.request.fields]
            c.constants = [self.constant(k) for k in t.request.constants]
            c.union = t.request.union
        return c


def _wrap_error(e):
    msg = getattr(e, 'message', None) or str(e)
    return DsdlException(msg, getattr(e, 'path', None), getattr(e, 'line', None))


def _walk(dirs):
    for root in dirs:
        # Directory links are followed, but not into a directory already on the path from the
        # root: a link back to an ancestor would be walked forever (sfwa-dronecan).
        above = {root: {os.path.realpath(root)}}
        for dirpath, dirnames, filenames in os.walk(root, followlinks=True):
            chain = above.pop(dirpath, set())
            kept = []
            for d in sorted(dirnames):
                real = os.path.realpath(os.path.join(dirpath, d))
                if real not in chain:
                    kept.append(d)
                    above[os.path.join(dirpath, d)] = chain | {real}
            dirnames[:] = kept
            for fn in sorted(filenames):
                if fn.endswith('.uavcan'):
                    yield root, os.path.join(dirpath, fn)


def _register(ns, root, path):
    """Add one definition file to a frontend namespace; returns its full name and default ID."""
    root = os.path.abspath(root)
    rel = os.path.relpath(os.path.dirname(os.path.abspath(path)), os.path.dirname(root)).split(os.sep)
    stem = os.path.basename(path)[:-len('.uavcan')].split('.')
    if len(stem) == 2 and stem[0].isdigit():
        dtid, short = int(stem[0]), stem[1]
    elif len(stem) == 1:
        dtid, short = None, stem[0]
    else:
        raise DsdlException('Invalid file name [%s]; expected pattern: [<default-dtid>.]<short-type-name>.uavcan'
                            % os.path.basename(path), path)
    full = '.'.join(rel + [short])
    if len(full) > MAX_FULL_TYPE_NAME_LEN:
        raise DsdlException('Type name is too long [%s]' % full, path)
    return full, dtid


class Parser:
    """Kept for API compatibility; use parse_namespaces()."""

    def __init__(self, search_dirs):
        self.search_dirs = list(search_dirs)

    def parse(self, filename):
        filename = os.path.abspath(filename)
        for d in sorted(map(os.path.abspath, self.search_dirs)):
            if filename.startswith(d + os.sep):
                types = parse_namespaces([d], [x for x in self.search_dirs if os.path.abspath(x) != d])
                for t in types:
                    if os.path.abspath(t.source_file or '') == filename:
                        return t
        error('File [%s] was not found in search directories', filename)


def parse_namespaces(source_dirs, search_dirs=None):
    """Parse every definition under the root namespace directories `source_dirs` (types in
    `search_dirs` may be referenced) and return them as CompoundType objects.

    As in pydronecan, a type defined twice with the same signature is accepted; two different
    definitions of one data type ID raise DsdlException("Redefinition of data type ID ...")."""
    source_dirs = [os.path.abspath(d) for d in source_dirs]
    search_dirs = [os.path.abspath(d) for d in (search_dirs or [])]
    for d in source_dirs + search_dirs:
        if not os.path.isdir(d):
            raise DsdlException('Invalid search directory [%s]' % d)
    ordered = search_dirs + source_dirs

    ns = frontend.Namespace()
    first = {}                 # full name -> path chosen
    alternatives = []          # (full name, other path)
    sources = []               # (full name, path) for the output, in walk order
    for root, path in _walk(ordered):
        full, dtid = _register(ns, root, path)
        if full in first:
            if os.path.abspath(path) != first[full]:
                alternatives.append((full, path, dtid))
        else:
            first[full] = os.path.abspath(path)
            ns._files[full] = (path, dtid)
        if root in source_dirs:
            sources.append((full, path))

    try:
        for name in sorted(ns._files):
            ns.get(name)
    except frontend.DsdlError as e:
        raise _wrap_error(e)

    conv = _Converter()
    by_name = {name: conv.compound(t) for name, t in ns.types.items()}

    # Duplicates of one full name: identical signatures are fine, anything else is a redefinition.
    for full, path, dtid in alternatives:
        alt = frontend.Namespace()
        alt._files = dict(ns._files)
        alt._files[full] = (path, dtid)
        try:
            other = _Converter().compound(alt.get(full))
        except frontend.DsdlError as e:
            raise _wrap_error(e)
        mine = by_name[full]
        if other.get_dsdl_signature() != mine.get_dsdl_signature() or other.default_dtid != mine.default_dtid:
            error('Redefinition of data type ID: [%s] [%s]', pretty_filename(first[full]), pretty_filename(path))
        logger.debug('ignoring duplicate definition of %s', full)

    # Data type IDs: one definition per (kind, ID).
    seen = {}
    for t in by_name.values():
        if t.default_dtid is None:
            continue
        limit = SERVICE_DATA_TYPE_ID_MAX if t.kind == CompoundType.KIND_SERVICE else MESSAGE_DATA_TYPE_ID_MAX
        if not 0 <= t.default_dtid <= limit:
            raise DsdlException('Invalid data type ID for %s [%d]' % (t.full_name, t.default_dtid), t.source_file)
        key = (t.kind, t.default_dtid)
        if key in seen and seen[key] is not t:
            if seen[key].get_dsdl_signature() != t.get_dsdl_signature():
                error('Redefinition of data type ID: [%s] [%s]', pretty_filename(seen[key].source_file),
                      pretty_filename(t.source_file))
        seen[key] = t

    return [by_name[full] for full, _ in sources]
