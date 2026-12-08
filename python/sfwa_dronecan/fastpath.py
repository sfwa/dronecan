"""Generated encode/decode functions (the fast path).

For every configured part and direction the generator emits straight-line C specialised by
two things it can know at build time:

  * Bit alignment.  Wherever a field starts on a byte boundary and fills whole bytes it is
    written with plain byte stores; byte arrays become one dc_copy (or, in view decoding, a
    pointer into the payload).  Runs of fields of 8 bits or fewer that start and end on byte
    boundaries are packed into one integer and stored as bytes.  Only fields that are not
    byte-aligned use the dc_wr/dc_rd bit helpers.
  * TAO state.  Workers are specialised for TAO on, off, or decided at run time; a build
    with one frame format only ever generates the constant variants.

Worker functions take and return the bit offset (negative return = DC_ERR_*).  Encoders
assume the output buffer holds the part's MAX_SIZE bytes, so they never check capacity.
"""

from .cgen import prefix, define, c_type, storage_bits, cname

TAO_CTX = {True: 't', False: 'f', None: 'r'}


def is_byte_int(t):
    return t.category == 'primitive' and t.kind in ('uint', 'int') and t.bitlen == 8


def part_of(t, part_name):
    return t.response if part_name == 'response' else t.request


# ---------------------------------------------------------------------------
# Static alignment analysis

def residue(t, tao):
    """Bits mod 8 this field type always occupies, given its TAO state; None if it varies."""
    if t.category in ('primitive', 'void'):
        return t.bitlen % 8
    if t.category == 'compound':
        return part_residue(t.request, tao)
    el = t.element
    if t.mode == 'static':
        a, b = residue(el, False), residue(el, tao)
        if a is None or b is None:
            return None
        return ((t.max_size - 1) * a + b) % 8
    rf, rt = residue(el, False), residue(el, tao)
    if rf != 0 or rt != 0:
        return None
    return 0 if (tao and t.tao_eligible()) else t.length_bits() % 8


def part_residue(part, tao):
    if not part.fields:
        return 0
    if part.union:
        rs = {residue(f.type, tao) for f in part.fields}
        if len(rs) != 1 or None in rs:
            return None
        return (part.tag_bits() + rs.pop()) % 8
    total = 0
    last = len(part.fields) - 1
    for i, f in enumerate(part.fields):
        r = residue(f.type, tao and i == last)
        if r is None:
            return None
        total += r
    return total % 8


def add(a, r):
    return None if a is None or r is None else (a + r) % 8


def both(fn, tao):
    """Evaluate fn(tao) for a run-time TAO state (None) by requiring both answers to agree."""
    if tao is None:
        x, y = fn(True), fn(False)
        return x if x == y else None
    return fn(tao)


# ---------------------------------------------------------------------------




def fixed_bits(t):
    """Encoded size in bits when every encoding of `t` has the same size and nothing in it needs
    checking (TAO off), else None: a skip worker steps over such a type by size alone."""
    if t.category in ('primitive', 'void'):
        return t.bitlen
    if t.category == 'array':
        if t.mode == 'dynamic':
            return None
        eb = fixed_bits(t.element)
        return None if eb is None else eb * t.max_size
    part = t.request
    sizes = [fixed_bits(f.type) for f in part.fields]
    if None in sizes:
        return None
    if part.union:
        # Equal-width arms are not enough: unless every tag value names an arm (a power-of-two
        # arm count), the tag must be read and checked, as the decoder does.
        if len(set(sizes)) != 1 or len(part.fields) != 1 << part.tag_bits():
            return None
        return part.tag_bits() + sizes[0]
    return sum(sizes)

class FastPath:
    def __init__(self, plan, symbol='dronecan_schema'):
        self.symbol = symbol
        self.plan = plan
        self.cfg = plan.config
        self.fixed = self.cfg.tao_modes[0] if len(self.cfg.tao_modes) == 1 else 'rt'
        self.protos, self.bodies = [], []
        self.done = set()
        self.view_usage = {}      # (full name, part) -> set of tao contexts
        self.view_repr = {}       # (full name, part) -> {field index: 'ptr' | 'view' | 'plain'}
        self._tao_dep = {}        # (full name, part) -> whether its encoding depends on TAO
        self._fail_enc = {}       # (full name, part) -> whether encode can return < 0
        self._fail_dec = {}       # (full name, part) -> whether decode can return < 0
        self._fail_non_short = {} # (full name, part, tao) -> whether decode/skip can fail with non-SHORT error
        self._collect_views()

    # ---- TAO helpers ----------------------------------------------------------------------

    def top_tao(self):
        return None if self.fixed == 'rt' else self.fixed

    def tao_dependent(self, t, pname):
        """True if the part's encoding depends on TAO: a field that receives the part's TAO state
        (the last field, or every member of a union) is a TAO-eligible dynamic array, or a
        structure, or an array of structures whose element depends on TAO.  Parts that do not
        get one worker for every TAO state instead of one per state."""
        key = (t.full_name, pname)
        if key in self._tao_dep:
            return self._tao_dep[key]
        self._tao_dep[key] = False          # no recursive types in valid DSDL
        part = part_of(t, pname)
        dep = False
        for f in (part.fields if part.union else part.fields[-1:]):
            ft = f.type
            if ft.category == 'compound':
                dep = dep or self.tao_dependent(ft, 'message')
            elif ft.category == 'array':
                if ft.mode == 'dynamic' and ft.tao_eligible():
                    dep = True
                elif ft.element.category == 'compound':
                    dep = dep or self.tao_dependent(ft.element, 'message')
        self._tao_dep[key] = dep
        return dep

    def eff_tao(self, t, pname, tao):
        """The TAO state a worker is specialised for: the given one, or False if it makes no difference."""
        return tao if self.tao_dependent(t, pname) else False

    @staticmethod
    def field_tao(tao, last):
        """TAO state of a field: the part's state if the field is last, else off."""
        return tao if last else False

    def can_fail_encode(self, t, pname):
        """True if encoding this part can return a negative DC_ERR_* status."""
        key = (t.full_name, pname)
        if key in self._fail_enc:
            return self._fail_enc[key]
        self._fail_enc[key] = False
        part = part_of(t, pname)
        res = part.union
        if not res:
            for f in part.fields:
                ft = f.type
                if ft.category == 'compound':
                    res = res or self.can_fail_encode(ft, 'message')
                elif ft.category == 'array':
                    if ft.mode == 'dynamic' and ft.max_size < (1 << storage_bits(ft.length_bits())) - 1:
                        res = True
                    if ft.element.category == 'compound':
                        res = res or self.can_fail_encode(ft.element, 'message')
        self._fail_enc[key] = res
        return res

    def can_fail_decode(self, t, pname):
        """True if decoding this part can return a negative DC_ERR_* status."""
        key = (t.full_name, pname)
        if key in self._fail_dec:
            return self._fail_dec[key]
        self._fail_dec[key] = False
        part = part_of(t, pname)
        res = part.union
        if not res:
            for f in part.fields:
                ft = f.type
                if ft.category in ('primitive', 'void'):
                    res = True
                elif ft.category == 'compound':
                    res = res or self.can_fail_decode(ft, 'message')
                elif ft.category == 'array':
                    if ft.mode == 'dynamic':
                        res = True
                    elif ft.element.category == 'primitive':
                        res = res or ft.max_size > 0
                    elif ft.element.category == 'compound':
                        res = res or (ft.max_size > 0 and self.can_fail_decode(ft.element, 'message'))
        self._fail_dec[key] = res
        return res

    def _type_fail_non_short(self, ft, tao):
        if ft.category == 'compound':
            return self.can_fail_decode_non_short(ft, 'message', tao)
        if ft.category == 'array':
            if ft.mode == 'dynamic':
                if (tao is not False) and ft.tao_eligible():
                    return True
                if (tao is not True or not ft.tao_eligible()) and ft.max_size < (1 << ft.length_bits()) - 1:
                    return True
            if ft.element.category == 'compound':
                if self.can_fail_decode_non_short(ft.element, 'message', False):
                    return True
                if ft.mode == 'static' and tao is not False:
                    return self.can_fail_decode_non_short(ft.element, 'message', tao)
                if ft.mode == 'dynamic' and not (tao is True and ft.tao_eligible()):
                    return self.can_fail_decode_non_short(ft.element, 'message', tao)
        return False

    def can_fail_decode_non_short(self, t, pname, tao):
        """True if decoding or skipping this part can return DC_ERR_UNION_TAG or DC_ERR_ARRAY_LENGTH."""
        tao = self.eff_tao(t, pname, tao)
        key = (t.full_name, pname, tao)
        if key in self._fail_non_short:
            return self._fail_non_short[key]
        self._fail_non_short[key] = False
        part = part_of(t, pname)
        res = False
        if part.union:
            if len(part.fields) < (1 << part.tag_bits()):
                res = True
            else:
                res = any(self._type_fail_non_short(f.type, tao) for f in part.fields)
        else:
            last = len(part.fields) - 1
            for i, f in enumerate(part.fields):
                if self._type_fail_non_short(f.type, self.field_tao(tao, i == last)):
                    res = True
                    break
        self._fail_non_short[key] = res
        return res

    # ---- View layout ------------------------------------------------------------------------

    def _collect_views(self):
        for t in self.plan.types:
            for pname, part in t.parts():
                if 'view' in self.plan.part_modes(t, pname) and self._is_top(t, pname):
                    self._use_view(t, pname, self.top_tao())
        for key in list(self.view_usage):
            self._decide(key)

    def _is_top(self, t, pname):
        req = self.plan.requested      # configured types plus those the services add
        if req is None:
            return True
        spec = req.get(t.full_name)
        return spec is not None and ('view' in spec.get('*', set()) or 'view' in spec.get(pname, set()))

    def _use_view(self, t, pname, tao):
        tao = self.eff_tao(t, pname, tao)
        ctxs = self.view_usage.setdefault((t.full_name, pname), set())
        if tao in ctxs:
            return
        ctxs.add(tao)
        part = part_of(t, pname)
        for idx, f, a, ftao in self._walk(part, 0, tao):
            ft = f.type
            if ft.category == 'compound' and a == 0:
                self._use_view(ft, 'message', ftao)
            elif ft.category == 'array' and ft.element.category == 'compound':
                el = ft.element
                if both(lambda x: self._elem_start(ft, a, x), ftao) == 0 and residue(el, False) == 0:
                    self._use_view(el, 'message', False)
                    self._use_view(el, 'message', ftao)

    def _walk(self, part, a, tao):
        """(index, field, start alignment, field TAO state) for each field; unions visit every member."""
        if part.union:
            a2 = add(a, part.tag_bits())
            for i, f in enumerate(part.fields):
                yield i, f, a2, tao
            return
        last = len(part.fields) - 1
        for i, f in enumerate(part.fields):
            ftao = self.field_tao(tao, i == last)
            yield i, f, a, ftao
            a = add(a, both(lambda x: residue(f.type, x), ftao))

    @staticmethod
    def _elem_start(ft, a, tao):
        """Alignment where a dynamic or static array's first element starts."""
        if ft.mode == 'static' or (tao and ft.tao_eligible()):
            return a
        return add(a, ft.length_bits())

    def _decide(self, key):
        if key in self.view_repr:
            return self.view_repr[key]
        self.view_repr[key] = {}       # breaks cycles (there are none in valid DSDL)
        name, pname = key
        t = self.plan.ns.types[name]
        part = part_of(t, pname)
        reps = {}
        for tao in self.view_usage.get(key, ()):
            for idx, f, a, ftao in self._walk(part, 0, tao):
                ft = f.type
                if ft.category == 'array' and is_byte_int(ft.element):
                    ok = both(lambda x: self._elem_start(ft, a, x), ftao) == 0
                    rep = 'ptr' if ok else 'plain'
                elif ft.category == 'compound':
                    rep = 'view' if a == 0 and self.has_view((ft.full_name, 'message')) else 'plain'
                elif ft.category == 'array' and ft.element.category == 'compound':
                    el = ft.element
                    ok = both(lambda x: self._elem_start(ft, a, x), ftao) == 0 and residue(el, False) == 0
                    rep = 'view' if ok and self.has_view((el.full_name, 'message')) else 'plain'
                else:
                    rep = 'plain'
                if reps.get(idx, rep) != rep:
                    rep = 'plain'
                reps[idx] = rep
        self.view_repr[key] = reps
        return reps

    def has_view(self, key):
        if key not in self.view_usage:
            return False
        return any(r != 'plain' for r in self._decide(key).values())

    def view_type(self, t, pname='message'):
        key = (t.full_name, pname)
        if self.has_view(key) or (self._is_top(t, pname) and key in self.view_usage):
            return 'struct %s_view' % prefix(t, pname)
        return 'struct ' + prefix(t, pname)

    def view_struct_decls(self):
        """Declarations for every view struct, nested ones first."""
        out, emitted = [], set()

        def emit(t, pname):
            key = (t.full_name, pname)
            if key in emitted:
                return
            emitted.add(key)
            reps = self._decide(key)
            part = part_of(t, pname)
            for i, f in enumerate(part.fields):
                el = f.type.element if f.type.category == 'array' else f.type
                if el.category == 'compound' and reps.get(i) == 'view':
                    emit(el, 'message')
            name = prefix(t, pname) + '_view'
            body = []
            for i, f in enumerate(part.fields):
                if f.name is None:
                    continue
                ft, rep = f.type, reps.get(i, 'plain')
                if rep == 'ptr':
                    ctype = 'const %s*' % c_type(ft.element)
                    body.append('%s %s;' % (ctype, cname(f.name)) if ft.mode == 'static'
                                else 'struct { %s data; uint16_t len; } %s;' % (ctype, cname(f.name)))
                elif rep == 'view' and ft.category == 'compound':
                    body.append('struct %s_view %s;' % (prefix(ft, 'message'), cname(f.name)))
                elif rep == 'view':
                    el = 'struct %s_view' % prefix(ft.element, 'message')
                    body.append(('%s %s[%d];' % (el, cname(f.name), ft.max_size)) if ft.mode == 'static' else
                                'struct { uint%d_t len; %s data[%d]; } %s;' % (storage_bits(ft.length_bits()), el,
                                                                               ft.max_size, cname(f.name)))
                else:
                    from .cgen import field_decl
                    body.append(field_decl(f))
            out.append('/* %s%s, decoded as a view: byte arrays point into the payload */' % (
                t.full_name, '' if pname == 'message' else ' (%s)' % pname))
            out.append('struct %s {' % name)
            if part.union:
                out.append('    enum %s_type_t union_tag;' % prefix(t, pname))
                out.append('    union {')
                out.extend('        ' + b for b in body)
                out.append('    };')
            else:
                out.extend(['    ' + b for b in body] or ['    uint8_t dc_empty_;'])
            out.append('};')
            out.append('')

        for key in sorted(self.view_usage):
            if self.has_view(key) or self._is_top(self.plan.ns.types[key[0]], key[1]):
                emit(self.plan.ns.types[key[0]], key[1])
        return out

    # ---- Workers -------------------------------------------------------------------------

    def worker(self, kind, t, pname, a, tao, avail=0):
        """Name of the worker for (direction, part, entry alignment, TAO state), generating it on demand."""
        tao = self.eff_tao(t, pname, tao)
        key = (kind, t.full_name, pname, a, tao, avail)
        asuf = '' if avail == 0 else '_a%d' % avail
        name = 'dc__%s_%s_%s%s%s' % (kind, prefix(t, pname), 'x' if a is None else a, TAO_CTX[tao], asuf)
        if key not in self.done:
            self.done.add(key)
            self._gen_worker(kind, t, pname, a, tao, name, avail)
        return name

    def skip_worker(self, t, top=True):
        """Name of a worker that checks and steps over one encoded `t` (TAO off) without storing
        it: the trial item of a full TAO array.  Returns the new bit position or DC_ERR_*."""
        name = 'dc__%s_%s' % ('s' if top else 'sn', prefix(t, 'message'))
        key = ('s', t.full_name, top)
        if key in self.done:
            return name
        self.done.add(key)
        sig = 'static int32_t %s(const uint8_t* b, int32_t nbits, int32_t bit)' % name
        self.protos.append(sig + ';')
        e = Emitter(self, 's', {}, avail=8 if top else 0)
        e.line('(void)b;')
        e.line('(void)nbits;')
        e.skip_part(t.request)
        e.line('return bit;')
        self.bodies.append(sig + ' {\n' + '\n'.join(e.lines) + '\n}\n')
        return name

    def _gen_worker(self, kind, t, pname, a, tao, name, avail=0):
        part = part_of(t, pname)
        mtype = self.view_type(t, pname) if kind == 'v' else 'struct ' + prefix(t, pname)
        tparam = ', bool tao' if tao is None else ''
        if kind == 'e':
            sig = 'static int32_t %s(const %s* m, uint8_t* b, int32_t bit%s)' % (name, mtype, tparam)
        else:
            sig = 'static int32_t %s(const uint8_t* b, int32_t nbits, int32_t bit, %s* m%s)' % (name, mtype, tparam)
        self.protos.append(sig + ';')
        reps = self._decide((t.full_name, pname)) if kind == 'v' else {}
        init_avail = max(avail, (8 - a) % 8) if (kind != 'e' and a is not None) else avail
        e = Emitter(self, kind, reps, avail=init_avail)
        e.line('(void)b;')
        if kind != 'e':
            e.line('(void)nbits;')
        e.line('(void)m;')
        if tao is None:
            e.line('(void)tao;')
        e.part(part, t, pname, a, tao, 'm->')
        e.line('return bit;')
        self.bodies.append(sig + ' {\n' + '\n'.join(e.lines) + '\n}\n')

    # ---- Public functions -------------------------------------------------------------------

    def functions(self):
        """(mode, type, part name, prefix, message type) for every public function the build exports."""
        out = []
        for t in self.plan.types:
            for pname, part in t.parts():
                modes = self.plan.part_modes(t, pname)
                if not self._is_top(t, pname) and not self._requested(t, pname):
                    continue
                p = prefix(t, pname)
                for mode in ('encode', 'decode', 'view'):
                    if mode in modes and self._requested(t, pname, mode):
                        mtype = self.view_type(t, pname) if mode == 'view' else 'struct ' + p
                        out.append((mode, t, pname, p, mtype))
        return out

    def public(self):
        """(header text, source definitions) for every configured part and direction.

        A type whose codec is "interpreter" gets the same functions as static inline wrappers in
        the header, each a call to dc_interp_encode/dc_interp_decode with the type, part and TAO
        state packed into one argument, so a call costs about what a direct call would and the
        wrapper itself costs nothing.  Views always use generated code."""
        decl, defs = [], []
        tao = self.top_tao()
        helpers = set()
        for mode, t, pname, p, mtype in self.functions():
            interp = self.cfg.codec(t.full_name) == 'interpreter' and mode != 'view'
            et = self.eff_tao(t, pname, tao)
            tbit = '(tao ? 1U : 0U)' if et is None else ('1U' if et else '0U')
            targ = ', tao' if et is None else ''
            idx = 'DC_TYPE_' + t.full_name.replace('.', '_').upper()
            packed = '(uint16_t)((%s << 2) | %s | %s)' % (idx, '2U' if pname == 'response' else '0U', tbit)
            if mode == 'encode':
                s = 'int32_t dc_encode_%s(const %s* msg, uint8_t* buffer, bool tao)' % (p, mtype)
                if interp:
                    helpers.add('encode')
                    decl.append('static inline %s {\n    (void)tao;\n    return dc_interp_encode(%s, msg, buffer);\n}'
                                % (s, packed))
                    continue
                if not part_of(t, pname).fields:
                    body = '    (void)msg;\n    (void)buffer;\n    (void)tao;\n    return 0;\n'
                else:
                    w = self.worker('e', t, pname, 0, tao)
                    if self.can_fail_encode(t, pname):
                        body = '    (void)tao;\n    const int32_t r = %s(msg, buffer, 0%s);\n    return r < 0 ? r : (r + 7) / 8;\n' % (w, targ)
                    else:
                        body = '    (void)tao;\n    return (%s(msg, buffer, 0%s) + 7) / 8;\n' % (w, targ)
            else:
                s = 'int32_t dc_%s_%s(const uint8_t* payload, size_t length, %s* msg, bool tao)' % (mode, p, mtype)
                if interp:
                    helpers.add('decode')
                    decl.append('static inline %s {\n    (void)tao;\n    return dc_interp_decode(%s, payload, length, msg);\n}'
                                % (s, packed))
                    continue
                if not self.can_fail_decode(t, pname):
                    body = '    (void)payload;\n    (void)length;\n    (void)msg;\n    (void)tao;\n    return 0;\n'
                else:
                    w = self.worker('d' if mode == 'decode' else 'v', t, pname, 0, tao)
                    body = ('    (void)tao;\n    const int32_t nbits = length > 0x0FFFFFFFU ? 0x7FFFFFF8 : (int32_t)(length * 8U);\n'
                            '    const int32_t r = %s(payload, nbits, 0, msg%s);\n    return r < 0 ? r : (r + 7) / 8;\n' % (w, targ))
            decl.append(s + ';')
            defs.append('%s {\n%s}\n' % (s, body))
        head, hdefs = [], []
        if 'encode' in helpers:
            head.append('/* Interpreter entry for the wrappers below: packed = type << 2 | part << 1 | tao; the buffer\n'
                        ' * holds the part\'s MAX_SIZE bytes. */')
            head.append('int32_t dc_interp_encode(uint16_t packed, const void* msg, uint8_t* buffer);')
            hdefs.append('int32_t dc_interp_encode(uint16_t packed, const void* msg, uint8_t* buffer) {\n'
                         '    const uint16_t type = (uint16_t)(packed >> 2);\n'
                         '    const dc_part_t part = (packed & 2U) ? DC_PART_RESPONSE : DC_PART_REQUEST;\n'
                         '    return dc_encode(&%s, type, part, msg, buffer, dc_type_max_size(&%s, type, part), (packed & 1U) != 0);\n'
                         '}\n' % (self.symbol, self.symbol))
        if 'decode' in helpers:
            if 'encode' not in helpers:
                head.append('/* Interpreter entry for the wrappers below: packed = type << 2 | part << 1 | tao. */')
            head.append('int32_t dc_interp_decode(uint16_t packed, const uint8_t* payload, size_t length, void* msg);')
            hdefs.append('int32_t dc_interp_decode(uint16_t packed, const uint8_t* payload, size_t length, void* msg) {\n'
                         '    return dc_decode(&%s, (uint16_t)(packed >> 2), (packed & 2U) ? DC_PART_RESPONSE : DC_PART_REQUEST,\n'
                         '                     payload, length, msg, (packed & 1U) != 0);\n'
                         '}\n' % self.symbol)
        return head + decl, hdefs + defs

    def _requested(self, t, pname, mode=None):
        req = self.plan.requested      # configured types plus those the services add
        if req is None:
            return True
        spec = req.get(t.full_name)
        if spec is None:
            return False
        modes = spec.get('*', set()) | spec.get(pname, set())
        return bool(modes) if mode is None else mode in modes


class Emitter:
    """Builds one worker body."""

    def __init__(self, fp, kind, reps, avail=0):
        self.fp, self.kind, self.reps = fp, kind, reps
        self.avail = avail
        self.lines = []
        self.depth = 1
        self.tmp = 0

    def line(self, text):
        self.lines.append('    ' * self.depth + text)

    def open(self, text):
        self.line(text)
        self.depth += 1

    def close(self, text='}'):
        self.depth -= 1
        self.line(text)

    def var(self, base):
        self.tmp += 1
        return '%s%d_' % (base, self.tmp)

    def need(self, k, a):
        """Ensure k bits remain on decode; because nbits is a multiple of 8, passing a check
        at known alignment a guarantees (8 - (a + k) % 8) % 8 remaining bits in the byte."""
        if k > self.avail:
            self.line('if (nbits - bit < %d) return DC_ERR_SHORT;' % k)
            self.avail = (8 - ((a + k) % 8)) % 8 if a is not None else 0
        else:
            self.avail -= k

    @property
    def enc(self):
        return self.kind == 'e'

    # ---- parts --------------------------------------------------------------------------

    def part(self, part, t, pname, a, tao, acc):
        if part.union:
            return self.union(part, t, pname, a, tao, acc)
        fields = part.fields
        last = len(fields) - 1
        i = 0
        while i < len(fields):
            group = self.group(fields, i, a)
            if group:
                a = self.emit_group(group, acc, a)
                i += len(group)
                continue
            ftao = FastPath.field_tao(tao, i == last)
            a = self.field(fields[i], i, a, ftao, acc)
            i += 1
        return a

    def group(self, fields, i, a):
        """Longest run from i of scalar fields of 8 bits or fewer that starts and ends on a byte boundary."""
        if a != 0:
            return None
        best, total = None, 0
        j = i
        while j < len(fields) and total < 32:
            f = fields[j]
            ft = f.type
            if ft.category not in ('primitive', 'void') or ft.bitlen > 8 or \
                    (ft.category == 'primitive' and ft.kind == 'float'):
                break
            total += ft.bitlen
            j += 1
            if total % 8 == 0 and total <= 32:
                best = fields[i:j]
        if best and (len(best) > 1 or best[0].type.bitlen == 8):
            return best
        return None

    def emit_group(self, fields, acc, a):
        total = sum(f.type.bitlen for f in fields)
        nbytes = total // 8
        g = self.var('g')
        if self.enc:
            self.open('{')
            self.line('uint32_t %s = 0U;' % g)
            for f in fields:
                v = '0U' if f.name is None else self.enc_value(f.type, acc + cname(f.name))
                self.line('%s = (%s << %d) | (uint32_t)(%s);' % (g, g, f.type.bitlen, v))
            for k in range(nbytes):
                self.line('b[(bit >> 3) + %d] = (uint8_t)(%s >> %d);' % (k, g, total - 8 * (k + 1)))
            self.line('bit += %d;' % total)
            self.close()
            return a
        self.need(total, a)
        self.open('{')
        parts = ['((uint32_t)b[(bit >> 3) + %d] << %d)' % (k, total - 8 * (k + 1)) for k in range(nbytes)]
        self.line('const uint32_t %s = %s;' % (g, ' | '.join(parts)))
        shift = total
        for f in fields:
            shift -= f.type.bitlen
            if f.name is not None:
                raw = '((%s >> %d) & 0x%XU)' % (g, shift, (1 << f.type.bitlen) - 1)
                self.store(f.type, acc + cname(f.name), raw)
        self.line('bit += %d;' % total)
        self.close()
        return a

    def union(self, part, t, pname, a, tao, acc):
        n = len(part.fields)
        tb = part.tag_bits()
        tg = self.var('t')
        self.open('{')
        if self.enc:
            self.line('const uint32_t %s = (uint32_t)%sunion_tag;' % (tg, acc))
            self.line('if (%s >= %dU) return DC_ERR_UNION_TAG;' % (tg, n))
            self.write_raw(tg, tb, a)
        else:
            self.need(tb, a)
            arm_avail = self.avail
            self.line('const uint32_t %s = dc_rd_u32(b, bit, %d);' % (tg, tb))
            if n < (1 << tb):
                self.line('if (%s >= %dU) return DC_ERR_UNION_TAG;' % (tg, n))
            self.line('%sunion_tag = (enum %s_type_t)%s;' % (acc, prefix(t, pname), tg))
            self.line('bit += %d;' % tb)
        a = add(a, tb)
        ends = set()
        self.open('switch (%s) {' % tg)
        for i, f in enumerate(part.fields):
            if not self.enc:
                self.avail = arm_avail
            self.open('default: {' if i == n - 1 else 'case %d: {' % i)
            ends.add(self.field(f, i, a, tao, acc))
            self.line('break;')
            self.close()
        self.close()
        self.close()
        a_out = ends.pop() if len(ends) == 1 else None
        self.avail = (8 - a_out) % 8 if (not self.enc and a_out is not None) else 0
        return a_out

    # ---- fields --------------------------------------------------------------------------

    def field(self, f, idx, a, tao, acc):
        ft = f.type
        if ft.category == 'void':
            if self.enc:
                self.write_raw('0U', ft.bitlen, a)
            else:
                self.need(ft.bitlen, a)
                self.line('bit += %d;' % ft.bitlen)
            return add(a, ft.bitlen)
        lv = acc + cname(f.name)
        if ft.category == 'primitive':
            self.scalar(ft, lv, a)
            return add(a, ft.bitlen)
        if ft.category == 'compound':
            return self.nested(ft, '&' + lv, a, tao, self.reps.get(idx) == 'view')
        return self.array(ft, lv, a, tao, self.reps.get(idx, 'plain'))

    def nested(self, ft, ptr, a, tao, as_view):
        kind = 'v' if (self.kind == 'v' and as_view) else ('e' if self.enc else 'd')
        w = self.fp.worker(kind, ft, 'message', a, tao)
        targ = ', tao' if self.fp.eff_tao(ft, 'message', tao) is None else ''
        if self.enc:
            self.line('bit = %s(%s, b, bit%s);' % (w, ptr, targ))
            if self.fp.can_fail_encode(ft, 'message'):
                self.line('if (bit < 0) return bit;')
        else:
            self.line('bit = %s(b, nbits, bit, %s%s);' % (w, ptr, targ))
            if self.fp.can_fail_decode(ft, 'message'):
                self.line('if (bit < 0) return bit;')
        a_out = add(a, both(lambda x: residue(ft, x), tao))
        self.avail = (8 - a_out) % 8 if (not self.enc and a_out is not None) else 0
        return a_out

    def array(self, ft, lv, a, tao, rep):
        if ft.mode == 'static':
            self.avail = 0
            self.elements(ft, lv, a, tao, rep, str(ft.max_size), elided=False)
            a_out = add(a, both(lambda x: residue(ft, x), tao))
            self.avail = (8 - a_out) % 8 if (not self.enc and a_out is not None) else 0
            return a_out
        n = self.var('n')
        self.open('{')
        eligible = ft.tao_eligible()
        if self.enc:
            self.line('const uint32_t %s = (uint32_t)%s.len;' % (n, lv))
            if ft.max_size < (1 << storage_bits(ft.length_bits())) - 1:
                self.line('if (%s > %dU) return DC_ERR_ARRAY_LENGTH;' % (n, ft.max_size))
        saved_avail = self.avail
        if eligible and tao is None:
            self.open('if (tao) {')
            self.avail = saved_avail
            self.dynamic_body(ft, lv, a, True, rep, n, True)
            self.close('} else {')
            self.depth += 1
            self.avail = saved_avail
            self.dynamic_body(ft, lv, a, False, rep, n, False)
            self.close()
        else:
            self.dynamic_body(ft, lv, a, bool(tao) and eligible, rep, n, tao)
        self.close()
        a_out = add(a, both(lambda x: residue(ft, x), tao))
        self.avail = (8 - a_out) % 8 if (not self.enc and a_out is not None) else 0
        return a_out

    def dynamic_body(self, ft, lv, a, elided, rep, n, tao):
        """One branch of a dynamic array: length field unless elided, then the items."""
        el = ft.element
        lt = 'uint%d_t' % storage_bits(ft.length_bits())
        if not elided:
            lb = ft.length_bits()
            if self.enc:
                self.write_raw(n, lb, a)
            else:
                self.need(lb, a)
                self.line('const uint32_t %s = dc_rd_u32(b, bit, %d);' % (n, lb))
                self.line('bit += %d;' % lb)
                if ft.max_size < (1 << lb) - 1:
                    self.line('if (%s > %dU) return DC_ERR_ARRAY_LENGTH;' % (n, ft.max_size))
            a = add(a, lb)
        elif not self.enc and el.category != 'compound':
            self.line('const uint32_t %s = (uint32_t)(nbits - bit) / %dU;' % (n, el.bitlen))
            self.line('if (%s > %dU) return DC_ERR_ARRAY_LENGTH;' % (n, ft.max_size))
        self.avail = 0
        if not self.enc and not (elided and el.category == 'compound'):
            self.line('%s.len = (%s)%s;' % (lv, 'uint16_t' if rep == 'ptr' else lt, n))
        if elided and not self.enc and el.category == 'compound':
            self.open_tao_array(ft, lv, a, rep, n, lt)
            return
        self.elements(ft, lv, a, False if elided else tao, rep, n, elided)

    # ---- skipping (the trial item of a full TAO array) --------------------------------------

    def skip_part(self, part):
        if part.union:
            tg = self.var('t')
            tb = part.tag_bits()
            full_tags = len(part.fields) == (1 << tb)
            self.open('{')
            if tb > self.avail:
                self.line('if (nbits - bit < %d) return DC_ERR_SHORT;' % tb)
                self.avail = 0
            else:
                self.avail -= tb
            arm_avail = self.avail
            self.line('const uint32_t %s = dc_rd_u32(b, bit, %d);' % (tg, tb))
            self.line('bit += %d;' % tb)
            self.open('switch (%s) {' % tg)
            for i, f in enumerate(part.fields):
                self.avail = arm_avail
                self.open('default:' if (full_tags and i == len(part.fields) - 1) else 'case %d:' % i)
                self.skip_fields([f])
                self.line('break;')
                self.depth -= 1
            if not full_tags:
                self.line('default: return DC_ERR_UNION_TAG;')
            self.close()
            self.close()
            self.avail = 0
            return
        self.skip_fields(part.fields)

    def skip_fields(self, fields):
        """Fixed-size runs become one bounds check; variable parts are read as far as needed."""
        run = 0
        for f in fields:
            fb = fixed_bits(f.type)
            if fb is not None:
                run += fb
                continue
            self.skip_run(run)
            run = 0
            self.skip_variable(f.type)
        self.skip_run(run)

    def skip_run(self, n):
        if n:
            if n > self.avail:
                self.line('if (nbits - bit < %d) return DC_ERR_SHORT;' % n)
                self.avail = 0
            else:
                self.avail -= n
            self.line('bit += %d;' % n)

    def skip_variable(self, ft):
        if ft.category == 'compound':
            self.line('bit = %s(b, nbits, bit);' % self.fp.skip_worker(ft, top=False))
            if self.fp.can_fail_decode(ft, 'message'):
                self.line('if (bit < 0) return bit;')
            self.avail = 0
            return
        el = ft.element
        n = self.var('n')
        self.open('{')
        if ft.mode == 'dynamic':
            lb = ft.length_bits()
            if lb > self.avail:
                self.line('if (nbits - bit < %d) return DC_ERR_SHORT;' % lb)
                self.avail = 0
            else:
                self.avail -= lb
            self.line('const uint32_t %s = dc_rd_u32(b, bit, %d);' % (n, lb))
            self.line('bit += %d;' % lb)
            if ft.max_size < (1 << lb) - 1:
                self.line('if (%s > %dU) return DC_ERR_ARRAY_LENGTH;' % (n, ft.max_size))
        else:
            self.line('const uint32_t %s = %dU;' % (n, ft.max_size))
        eb = fixed_bits(el)
        self.avail = 0
        if eb is not None and ft.max_size * eb < (1 << 31):
            self.line('if ((uint32_t)(nbits - bit) < %s * %dU) return DC_ERR_SHORT;' % (n, eb))
            self.line('bit += (int32_t)(%s * %dU);' % (n, eb))
        else:
            i = self.var('i')
            self.open('for (uint32_t %s = 0U; %s < %s; %s++) {' % (i, i, n, i))
            if eb is not None:
                self.skip_run(eb)
            else:
                self.skip_variable(el)
            self.close()
        self.close()

    def open_tao_array(self, ft, lv, a, rep, n, lt):
        """Decode a TAO array of structures: items until fewer than 8 bits remain; drop a partial item."""
        el = ft.element
        kind = 'v' if (self.kind == 'v' and rep == 'view') else 'd'
        ea = a if residue(el, False) == 0 else None
        can_short = el.max_bitlen(False) > 8
        can_non_short = self.fp.can_fail_decode_non_short(el, 'message', False)
        w = self.fp.worker(kind, el, 'message', ea, False, avail=0 if can_short else 8)
        r = self.var('r')
        self.line('uint32_t %s = 0U;' % n)
        self.open('while (nbits - bit >= 8) {')
        # Full: check one more item without storing it.  If it is complete there are too many
        # items; if the payload ends inside it, it is a partial item to drop (receive policy).
        self.open('if (%s == %dU) {' % (n, ft.max_size))
        if not can_short and not can_non_short:
            self.line('return DC_ERR_ARRAY_LENGTH;')
        else:
            self.line('const int32_t rp = %s(b, nbits, bit);' % self.fp.skip_worker(el, top=True))
            if can_short:
                self.line('if (rp == DC_ERR_SHORT) break;')
            if can_non_short:
                self.line('return rp < 0 ? rp : DC_ERR_ARRAY_LENGTH;')
            else:
                self.line('return DC_ERR_ARRAY_LENGTH;')
        self.close()
        self.line('const int32_t %s = %s(b, nbits, bit, &%s.data[%s]);' % (r, w, lv, n))
        if can_short:
            self.line('if (%s == DC_ERR_SHORT) break;' % r)
        if can_non_short:
            self.line('if (%s < 0) return %s;' % (r, r))
        self.line('bit = %s;' % r)
        self.line('%s++;' % n)
        self.close()
        self.line('%s.len = (%s)%s;' % (lv, lt, n))

    def elements(self, ft, lv, a, last_tao, rep, n, elided):
        """Encode or decode `n` items.  last_tao: TAO state of the last item (None: the part's run-time state)."""
        el = ft.element
        data = lv if ft.mode == 'static' else lv + '.data'
        if el.category == 'primitive':
            if el.bitlen == 8 and el.kind in ('uint', 'int') and a == 0:
                if self.enc:
                    self.line('dc_copy(&b[bit >> 3], %s, (size_t)%s);' % (data, n))
                else:
                    if not elided:
                        self.line('if ((uint32_t)(nbits - bit) < (uint32_t)%s * 8U) return DC_ERR_SHORT;' % n)
                    if rep == 'ptr':
                        cast = '(const int8_t*)' if el.kind == 'int' else ''
                        self.line('%s = %s&b[bit >> 3];' % (data, cast))
                    else:
                        self.line('dc_copy(%s, &b[bit >> 3], (size_t)%s);' % (data, n))
                self.line('bit += (int32_t)((uint32_t)%s * 8U);' % n)
                return
            i = self.var('i')
            self.open('for (uint32_t %s = 0U; %s < (uint32_t)%s; %s++) {' % (i, i, n, i))
            self.scalar(el, '%s[%s]' % (data, i), a if el.bitlen % 8 == 0 else None, checked=elided)
            self.close()
            return
        # Structures: every item but the last has TAO off; the last gets last_tao.
        kind = 'v' if (self.kind == 'v' and rep == 'view') else ('e' if self.enc else 'd')
        ea = a if residue(el, False) == 0 else None
        can_fail = self.fp.can_fail_encode(el, 'message') if self.enc else self.fp.can_fail_decode(el, 'message')
        i = self.var('i')
        wf = self.fp.worker(kind, el, 'message', ea, False)
        if not self.fp.tao_dependent(el, 'message'):      # one worker serves every item
            self.open('for (uint32_t %s = 0U; %s < (uint32_t)%s; %s++) {' % (i, i, n, i))
            self.call(wf, '&%s[%s]' % (data, i), None, can_fail)
            self.close()
            return
        wl = self.fp.worker(kind, el, 'message', ea, last_tao)
        if ft.mode == 'static':
            if ft.max_size > 1:
                self.open('for (uint32_t %s = 0U; %s < %dU; %s++) {' % (i, i, ft.max_size - 1, i))
                self.call(wf, '&%s[%s]' % (data, i), None, can_fail)
                self.close()
            if ft.max_size > 0:
                self.call(wl, '&%s[%d]' % (data, ft.max_size - 1), 'tao' if last_tao is None else None, can_fail)
            return
        self.open('for (uint32_t %s = 0U; %s + 1U < (uint32_t)%s; %s++) {' % (i, i, n, i))
        self.call(wf, '&%s[%s]' % (data, i), None, can_fail)
        self.close()
        self.open('if ((uint32_t)%s > 0U) {' % n)
        self.call(wl, '&%s[(uint32_t)%s - 1U]' % (data, n), 'tao' if last_tao is None else None, can_fail)
        self.close()

    def call(self, w, ptr, targ, can_fail=True):
        extra = ', %s' % targ if targ else ''
        if self.enc:
            self.line('bit = %s(%s, b, bit%s);' % (w, ptr, extra))
        else:
            self.line('bit = %s(b, nbits, bit, %s%s);' % (w, ptr, extra))
        if can_fail:
            self.line('if (bit < 0) return bit;')

    # ---- scalars -------------------------------------------------------------------------

    def enc_value(self, ft, lv):
        """C expression for the field's raw bits (masked and cast) taken from storage `lv`."""
        n = ft.bitlen
        if ft.kind == 'bool':
            return '(%s ? 1U : 0U)' % lv
        if ft.kind == 'float':
            if n == 16:
                return 'dc_float_to_half(%s, %s)' % (lv, 'false' if ft.cast == 'truncated' else 'true')
            return 'dc_f%d_bits(%s)' % (n, lv)
        s = storage_bits(n)
        wide = n > 32
        ut = 'uint64_t' if wide else 'uint32_t'
        mask = ('0x%XULL' if wide else '0x%XU') % ((1 << n) - 1)
        if ft.kind == 'uint':
            if n == s:
                return '(%s)%s' % (ut, lv)
            if ft.cast == 'truncated':
                return '((%s)%s & %s)' % (ut, lv, mask)
            return '(%s > %s ? %s : (%s)%s)' % (lv, mask, mask, ut, lv)
        st = 'int64_t' if wide else 'int32_t'
        if n == s:
            return '(%s)(uint%d_t)%s' % (ut, s, lv)
        if ft.cast == 'truncated':
            return '((%s)(%s)%s & %s)' % (ut, st, lv, mask)
        hi = (1 << (n - 1)) - 1
        lo = -(1 << (n - 1))
        suf = 'LL' if wide else ''
        return '((%s)(%s < (%s)(%d%s) ? (%s)(%d%s) : %s > (%s)%d%s ? (%s)%d%s : (%s)%s) & %s)' % (
            ut, lv, st, lo, suf, st, lo, suf, lv, st, hi, suf, st, hi, suf, st, lv, mask)

    def scalar(self, ft, lv, a, checked=False):
        n = ft.bitlen
        if self.enc:
            self.write_raw(self.enc_value(ft, lv), n, a)
            return
        if not checked:
            self.need(n, a)
        if a == 0 and n % 8 == 0:
            ut = 'uint64_t' if n > 32 else 'uint32_t'
            parts = ['((%s)b[(bit >> 3) + %d] << %d)' % (ut, k, 8 * k) for k in range(n // 8)]
            raw = '(%s)' % ' | '.join(parts)
        else:
            raw = ('dc_rd(b, bit, %d)' if n > 32 else 'dc_rd_u32(b, bit, %d)') % n
        self.store(ft, lv, raw)
        self.line('bit += %d;' % n)

    def store(self, ft, lv, raw):
        n = ft.bitlen
        if ft.kind == 'bool':
            self.line('%s = ((%s) & 1U) != 0U;' % (lv, raw))
        elif ft.kind == 'float':
            if n == 16:
                self.line('%s = dc_half_to_float((uint16_t)(%s));' % (lv, raw))
            else:
                self.line('%s = dc_f%d_from_bits((uint%d_t)(%s));' % (lv, n, n, raw))
        elif ft.kind == 'uint':
            self.line('%s = (%s)(%s);' % (lv, c_type(ft), raw))
        else:
            s = storage_bits(n)
            if n == s:
                self.line('%s = (%s)(uint%d_t)(%s);' % (lv, c_type(ft), s, raw))
            elif n > 32:
                self.line('%s = (%s)dc_sext64((uint64_t)(%s), %d);' % (lv, c_type(ft), raw, n))
            else:
                self.line('%s = (%s)dc_sext32((uint32_t)(%s), %d);' % (lv, c_type(ft), raw, n))

    def write_raw(self, value, n, a):
        if a == 0 and n % 8 == 0:
            ut = 'uint64_t' if n > 32 else 'uint32_t'
            v = self.var('v')
            self.open('{')
            self.line('const %s %s = (%s)(%s);' % (ut, v, ut, value))
            for k in range(n // 8):
                self.line('b[(bit >> 3) + %d] = (uint8_t)(%s >> %d);' % (k, v, 8 * k))
            self.close()
        else:
            if n > 32:
                self.line('dc_wr(b, bit, (dc_raw_t)(%s), %d);' % (value, n))
            else:      # 32-bit helper: no 64-bit shifts on 32-bit cores
                self.line('dc_wr_u32(b, bit, (uint32_t)(%s), %d);' % (value, n))
        self.line('bit += %d;' % n)
