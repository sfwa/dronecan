"""Generated encode/decode functions (the fast path).

For every configured part and direction the generator emits straight-line C specialised by
what it can know at build time:

  * Size.  A part whose length never varies is one bounds check, then a worker that has none and
    returns nothing.  Elsewhere a decoder checks once per run of fields, or per array of items,
    whose size is fixed, and an array that fills the rest of the payload (TAO) gets its count from
    a range check and a multiplication, not a division.
  * Bit alignment.  A field that starts on a byte boundary and fills whole bytes is loaded or
    stored a word, halfword or byte at a time (dc_ld32 and the like, one instruction where the
    target can access unaligned words); byte arrays become one dc_copy (or, in view decoding, a
    pointer into the payload).  Runs of fields of 8 bits or fewer that start and end on byte
    boundaries are packed into one integer.  Only other fields use the dc_wr/dc_rd bit helpers.
  * TAO state.  Workers are specialised for TAO on, off, or decided at run time; a build
    with one frame format only ever generates the constant variants.

Other workers take and return the bit offset (negative return = DC_ERR_*).  Encoders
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
# Fixed-size types

def fixed_bits(t):
    """Encoded size in bits when every encoding of `t` has the same size and nothing in it needs
    checking (TAO cannot matter then), else None.  A decoder checks that so many bits remain, once,
    and reads the lot; a skip worker steps over such a type by size alone."""
    if t.category in ('primitive', 'void'):
        return t.bitlen
    if t.category == 'array':
        if t.mode == 'dynamic':
            return None
        eb = fixed_bits(t.element)
        return None if eb is None else eb * t.max_size
    return part_fixed_bits(t.request)


def part_fixed_bits(part):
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


def quotient(d, limit):
    """(m, s) with (r * m) >> s == r // d for every 0 <= r < limit in 32-bit arithmetic, or None."""
    for s in range(32):
        m = ((1 << s) + d - 1) // d
        if m * limit >= 1 << 32:
            return None
        # The product is a step function of r: checking both sides of every step checks them all.
        if all((r * m) >> s == r // d for k in range(limit // d + 1) for r in (k * d - 1, k * d) if 0 <= r < limit):
            return m, s
    return None


def length_cap(part):
    """A payload length that longer payloads can be cut to: past the longest message by more than one
    more item of any array, so that what does not fit is still seen not to."""
    need = 2 * part.max_bytes(False) + 8
    return next(c for c in (0xFF, 0xFFFF, 0x0FFFFFFF) if need <= c)


def chunks(n):
    """(offset, size) of the loads or stores that cover n bytes: words, then a halfword, then a byte."""
    k = 0
    for w in (4, 4, 2, 1):
        if k + w <= n:
            yield k, w
            k += w


def at(k):
    """The k-th byte from the current one, as a C expression."""
    return 'b[(bit >> 3) + %d]' % k if k else 'b[bit >> 3]'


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

    def can_fail(self, kind, t, pname):
        """True if a worker can return a negative DC_ERR_*.  Decoding what is not of fixed size always can."""
        return self.can_fail_encode(t, pname) if kind == 'e' else self.fixed_size(kind, t, pname) is None

    def fixed_size(self, kind, t, pname):
        """Bits a part's worker always reads or writes, if it also cannot fail; else None."""
        if kind == 'e' and self.can_fail_encode(t, pname):
            return None
        return part_fixed_bits(part_of(t, pname))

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
        """A part of fixed size that cannot fail gets a function of no result, given the byte its first
        bit is in; any other takes the buffer's start and returns the new bit offset or DC_ERR_*."""
        part = part_of(t, pname)
        mtype = self.view_type(t, pname) if kind == 'v' else 'struct ' + prefix(t, pname)
        fixed = self.fixed_size(kind, t, pname) is not None
        msg = ('const %s* m' if kind == 'e' else '%s* m') % mtype
        buf = ['uint8_t* b' if kind == 'e' else 'const uint8_t* b']
        if not fixed and kind != 'e':
            buf.append('int32_t nbits')
        if not fixed or a is None:
            buf.append('int32_t bit')
        params = [msg] + buf if kind == 'e' else buf + [msg]
        if tao is None:
            params.append('bool tao')
        sig = 'static %s %s(%s)' % ('void' if fixed else 'int32_t', name, ', '.join(params))
        self.protos.append(sig + ';')
        reps = self._decide((t.full_name, pname)) if kind == 'v' else {}
        e = Emitter(self, kind, reps, avail=Emitter.CHECKED if fixed else max(avail, (-a) % 8 if a is not None else 0))
        for x in (['m', 'b'] if fixed or kind == 'e' else ['m', 'b', 'nbits']):
            e.line('(void)%s;' % x)
        if fixed and a is not None:
            e.line('int32_t bit = %d;' % a)
        if tao is None:
            e.line('(void)tao;')
        e.part(part, t, pname, a, tao, 'm->')
        e.line('(void)bit;' if fixed else 'return bit;')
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
                size = self.fixed_size('e', t, pname)
                if size == 0:
                    body = '    (void)msg;\n    (void)buffer;\n    (void)tao;\n    return 0;\n'
                else:
                    w = self.worker('e', t, pname, 0, tao)
                    body = '    (void)tao;\n'
                    if size is not None:
                        body += '    %s(msg, buffer);\n    return %d;\n' % (w, (size + 7) // 8)
                    else:
                        body += '    const int32_t r = %s(msg, buffer, 0%s);\n' % (w, targ)
                        if self.can_fail_encode(t, pname):
                            body += '    if (r < 0) return r;\n'
                        body += '    return (int32_t)(((uint32_t)r + 7U) >> 3);\n'
            else:
                s = 'int32_t dc_%s_%s(const uint8_t* payload, size_t length, %s* msg, bool tao)' % (mode, p, mtype)
                if interp:
                    helpers.add('decode')
                    decl.append('static inline %s {\n    (void)tao;\n    return dc_interp_decode(%s, payload, length, msg);\n}'
                                % (s, packed))
                    continue
                kind = 'd' if mode == 'decode' else 'v'
                size = self.fixed_size(kind, t, pname)
                if size == 0:
                    body = '    (void)payload;\n    (void)length;\n    (void)msg;\n    (void)tao;\n    return 0;\n'
                elif size is not None:
                    n = (size + 7) // 8
                    body = ('    (void)tao;\n    if (length < %dU) return DC_ERR_SHORT;\n    %s(payload, msg);\n'
                            '    return %d;\n' % (n, self.worker(kind, t, pname, 0, tao), n))
                else:
                    cap = length_cap(part_of(t, pname))
                    body = ('    (void)tao;\n    const int32_t nbits = (int32_t)((length > %dU ? %dU : (uint32_t)length) * 8U);\n'
                            '    const int32_t r = %s(payload, nbits, 0, msg%s);\n    if (r < 0) return r;\n'
                            '    return (int32_t)(((uint32_t)r + 7U) >> 3);\n'
                            % (cap, cap, self.worker(kind, t, pname, 0, tao), targ))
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
    """Builds one worker body.

    Decoding checks the payload's length as rarely as it can: once for each run of fields whose
    size is fixed (with the length field or union tag that ends the run), and once for a whole
    array of fixed-size items.  `avail` is the number of bits known to remain at the current
    position; reading a field spends it."""

    CHECKED = 1 << 40          # `avail` in a worker whose caller has checked the length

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

    @property
    def enc(self):
        return self.kind == 'e'

    # ---- payload length ------------------------------------------------------------------

    def ensure(self, k, a):
        """Check that k bits remain, unless that is known.  The payload is whole bytes, so a check
        that passes at a known alignment also vouches for the rest of the byte it ends in."""
        if self.enc or k <= self.avail:
            return
        self.line('if (nbits - bit < %d) return DC_ERR_SHORT;' % k)
        self.avail = k + ((-(a + k)) % 8 if a is not None else 0)

    def advance(self, k):
        if k:
            self.line('bit += %d;' % k)
            self.avail -= k

    def settle(self, a):
        """After something of varying size that ends at alignment `a`: only the byte's rest is known."""
        self.avail = 0 if a is None else (-a) % 8
        return a

    @staticmethod
    def run_bits(fields, tao):
        """Bits that `fields` always start with, up to where the first of them can vary or fail."""
        total = 0
        for i, f in enumerate(fields):
            fb = fixed_bits(f.type)
            if fb is None:
                ft = f.type
                elided = ft.category == 'array' and ft.tao_eligible() and i == len(fields) - 1 and tao is not False
                if ft.category == 'array' and ft.mode == 'dynamic' and not elided:
                    total += ft.length_bits()
                break
            total += fb
        return total

    # ---- parts --------------------------------------------------------------------------

    def part(self, part, t, pname, a, tao, acc):
        if part.union:
            return self.union(part, t, pname, a, tao, acc)
        fields = part.fields
        i = 0
        while i < len(fields):
            self.ensure(self.run_bits(fields[i:], tao), a)
            group = self.group(fields, i, a)
            if group:
                a = self.emit_group(group, acc, a)
                i += len(group)
                continue
            a = self.field(fields[i], i, a, FastPath.field_tao(tao, i == len(fields) - 1), acc)
            i += 1
        return a

    @staticmethod
    def group(fields, i, a):
        """The run of scalars of 8 bits or fewer (and voids) from i that is packed or unpacked in
        one go: up to the first byte boundary, or to the run's end, within a 32-bit word."""
        if a is None:
            return None
        end, total = i, a
        for j in range(i, len(fields)):
            ft = fields[j].type
            small = ft.category == 'void' or (ft.category == 'primitive' and ft.bitlen <= 8)
            if not small or total + ft.bitlen > 32:
                break
            total += ft.bitlen
            end = j + 1
            if total % 8 == 0:
                break
        return fields[i:end] or None

    def emit_group(self, fields, acc, a):
        total = sum(f.type.bitlen for f in fields)
        named = [(f, a + sum(x.type.bitlen for x in fields[:k])) for k, f in enumerate(fields) if f.name is not None]
        if self.enc:
            nbytes = (a + total + 7) // 8
            terms = [(self.enc_value(f.type, acc + cname(f.name)), 8 * nbytes - s - f.type.bitlen) for f, s in named]
            self.put_word(terms, nbytes, a)
        elif named:
            nbytes = max(s + f.type.bitlen + 7 for f, s in named) // 8
            if len(named) > 1:
                g = self.var('g')
                self.open('{')
                self.line('const uint32_t %s = %s;' % (g, self.get_word(nbytes)))
            else:
                g = '(%s)' % self.get_word(nbytes)
            for f, s in named:
                self.store(f.type, acc + cname(f.name), self.word_field(g, nbytes, s, f.type.bitlen))
            if len(named) > 1:
                self.close()
        self.advance(total)
        return (a + total) % 8

    @staticmethod
    def get_word(nbytes):
        """The next `nbytes` bytes, first in the most significant place."""
        return ' | '.join('(uint32_t)%s%s' % (at(k), ' << %d' % (8 * (nbytes - 1 - k)) if k < nbytes - 1 else '')
                          for k in range(nbytes))

    @staticmethod
    def word_field(g, nbytes, start, n):
        """Bits start..start+n of the get_word() word `g`."""
        shift = 8 * nbytes - start - n
        v = '(%s >> %d)' % (g, shift) if shift else g
        return v if start == 0 else '(%s & 0x%XU)' % (v, (1 << n) - 1)

    def put_word(self, terms, nbytes, a):
        """Write (value, left shift) terms as `nbytes` bytes, keeping the first byte's `a` leading bits."""
        word = '0U'
        for k, (v, s) in enumerate(terms):       # ((a << i | b) << j | c) << k: a shift and an OR per value
            word = '(uint32_t)(%s)' % v if k == 0 else '(%s << %d) | (uint32_t)(%s)' % (word, terms[k - 1][1] - s, v)
            word = '(%s)' % word
        if terms and terms[-1][1]:
            word = '(%s << %d)' % (word, terms[-1][1])
        op = '%s = (uint8_t)(%s | %s);' if a else '%s = (uint8_t)(%s%s);'
        if nbytes == 1:
            self.line(op % (at(0), at(0) if a else '', word))
            return
        g = self.var('g')
        self.open('{')
        self.line('const uint32_t %s = %s;' % (g, word))
        self.line(op % (at(0), at(0) if a else '', '(%s >> %d)' % (g, 8 * (nbytes - 1))))
        for k in range(1, nbytes):
            self.line('%s = (uint8_t)%s;' % (at(k), '(%s >> %d)' % (g, 8 * (nbytes - 1 - k)) if k < nbytes - 1 else g))
        self.close()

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
            self.ensure(tb, a)
            self.line('const uint32_t %s = %s;' % (tg, self.read_raw(tb, a)))
            if n < (1 << tb):
                self.line('if (%s >= %dU) return DC_ERR_UNION_TAG;' % (tg, n))
            self.line('%sunion_tag = (enum %s_type_t)%s;' % (acc, prefix(t, pname), tg))
            self.advance(tb)
        a = add(a, tb)
        arm_avail = self.avail
        ends = set()
        self.open('switch (%s) {' % tg)
        for i, f in enumerate(part.fields):
            self.avail = arm_avail
            self.open('default: {' if i == n - 1 else 'case %d: {' % i)
            self.ensure(self.run_bits([f], tao), a)
            ends.add(self.field(f, i, a, tao, acc))
            self.line('break;')
            self.close()
        self.close()
        self.close()
        return self.settle(ends.pop() if len(ends) == 1 else None)

    # ---- fields --------------------------------------------------------------------------

    def field(self, f, idx, a, tao, acc):
        """One field; a decoder has checked the length as far as run_bits([f]) goes."""
        ft = f.type
        if ft.category == 'void':
            if self.enc:
                self.write_raw('0U', ft.bitlen, a)
            else:
                self.advance(ft.bitlen)
            return add(a, ft.bitlen)
        lv = acc + cname(f.name)
        if ft.category == 'primitive':
            self.scalar(ft, lv, a)
            return add(a, ft.bitlen)
        if ft.category == 'compound':
            self.call(ft, '&' + lv, a, tao, self.reps.get(idx) == 'view')
        elif ft.mode == 'static':
            self.elements(ft, lv, a, tao, self.reps.get(idx, 'plain'), str(ft.max_size))
        else:
            self.dynamic(ft, lv, a, tao, self.reps.get(idx, 'plain'))
        a_out = add(a, both(lambda x: residue(ft, x), tao))
        return a_out if fixed_bits(ft) is not None else self.settle(a_out)

    def call(self, t, ptr, a, tao, as_view):
        """Encode or decode a nested structure with its worker."""
        kind = 'v' if (self.kind == 'v' and as_view) else ('e' if self.enc else 'd')
        size = self.fp.fixed_size(kind, t, 'message')
        if size == 0:
            return
        w = self.fp.worker(kind, t, 'message', a, tao)
        if size is not None:            # whole: the caller has checked the length, and nothing can fail
            args = ['&' + at(0)] + ([] if a is not None else ['bit & 7'])
            args = [ptr] + args if self.enc else args + [ptr]
            self.line('%s(%s);' % (w, ', '.join(args)))
            self.advance(size)
            return
        args = [ptr, 'b', 'bit'] if self.enc else ['b', 'nbits', 'bit', ptr]
        if self.fp.eff_tao(t, 'message', tao) is None:
            args.append('tao')
        self.line('bit = %s(%s);' % (w, ', '.join(args)))
        if self.fp.can_fail(kind, t, 'message'):
            self.line('if (bit < 0) return bit;')
        self.avail = 0

    def dynamic(self, ft, lv, a, tao, rep):
        """A dynamic array: its length field, unless TAO leaves that out, then its items."""
        n = self.var('n')
        self.open('{')
        if self.enc:
            self.line('const uint32_t %s = (uint32_t)%s.len;' % (n, lv))
            if ft.max_size < (1 << storage_bits(ft.length_bits())) - 1:
                self.line('if (%s > %dU) return DC_ERR_ARRAY_LENGTH;' % (n, ft.max_size))
        last_tao = False                     # TAO off in items after a length field, and in elided arrays
        if not ft.tao_eligible():            # except that an ineligible array passes TAO on to its last item
            last_tao, tao = tao, False
        if tao is None:
            avail = self.avail
            if self.enc and self.one_loop(ft):
                self.open('if (!tao) {')
                self.length_field(ft, n, a)
                self.close()
                self.items(ft, lv, self.either(ft, a), last_tao, rep, n)
            elif self.one_loop(ft):          # the items are read alike either way: only the count differs
                self.line('uint32_t %s;' % n)
                self.open('if (tao) {')
                self.count_items(ft, n, '')
                self.close('} else {')
                self.depth += 1
                self.avail = avail
                self.length_field(ft, n, a, '')
                self.close()
                self.items(ft, lv, self.either(ft, a), last_tao, rep, n)
            else:
                self.open('if (tao) {')
                self.dynamic_items(ft, lv, a, True, last_tao, rep, n)
                self.close('} else {')
                self.depth += 1
                self.avail = avail
                self.dynamic_items(ft, lv, a, False, last_tao, rep, n)
                self.close()
        else:
            self.dynamic_items(ft, lv, a, tao, last_tao, rep, n)
        self.close()

    def one_loop(self, ft):
        """Whether one copy of the item code serves an array both with and without its length field,
        at no cost in speed: byte runs, items that are never byte-aligned, or a whole-byte length."""
        el = ft.element
        if fixed_bits(el) is None:
            return False
        return is_byte_int(el) or fixed_bits(el) % 8 != 0 or ft.length_bits() % 8 == 0

    @staticmethod
    def either(ft, a):
        return a if ft.length_bits() % 8 == 0 else None

    def dynamic_items(self, ft, lv, a, elided, last_tao, rep, n):
        if elided and not self.enc:
            if fixed_bits(ft.element) is None:
                self.open_tao_array(ft, lv, a, rep, n)
                return
            self.count_items(ft, n)
        elif not elided:
            self.length_field(ft, n, a)
            a = add(a, ft.length_bits())
        self.items(ft, lv, a, last_tao, rep, n)

    def length_field(self, ft, n, a, decl='const uint32_t '):
        """Write the length `n`; or read and check it, and that so many items remain."""
        lb = ft.length_bits()
        if self.enc:
            self.write_raw(n, lb, a)
            return
        self.ensure(lb, a)
        self.line('%s%s = %s;' % (decl, n, self.read_raw(lb, a)))
        self.advance(lb)
        if ft.max_size < (1 << lb) - 1:
            self.line('if (%s > %dU) return DC_ERR_ARRAY_LENGTH;' % (n, ft.max_size))
        eb = fixed_bits(ft.element)
        if eb is not None:
            self.line('if ((uint32_t)(nbits - bit) < %s * %dU) return DC_ERR_SHORT;' % (n, eb))

    def count_items(self, ft, n, decl='const uint32_t '):
        """The number of whole fixed-size items left in the payload (TAO); part of one more is dropped."""
        eb = fixed_bits(ft.element)
        limit = (ft.max_size + 1) * eb
        q = quotient(eb, limit)
        rem = '(uint32_t)(nbits - bit)'
        if q is None or q[0] == 1:
            self.line('%s%s = %s %s;' % (decl, n, rem, '>> %d' % q[1] if q else '/ %dU' % eb))
            self.line('if (%s > %dU) return DC_ERR_ARRAY_LENGTH;' % (n, ft.max_size))
            return
        # A range check, then a multiplication exact in that range: a Cortex-M0 has no divide.
        self.line('if (%s >= %dU) return DC_ERR_ARRAY_LENGTH;' % (rem, limit))
        self.line('%s%s = (%s * %dU) >> %d;      /* / %d */' % (decl, n, rem, q[0], q[1], eb))

    def open_tao_array(self, ft, lv, a, rep, n):
        """Decode a TAO array of structures of varying size: items until fewer than 8 bits remain;
        a partial item is dropped."""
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
        self.store_length(ft, lv, n, rep)

    def store_length(self, ft, lv, n, rep):
        if not self.enc:
            lt = 'uint16_t' if rep == 'ptr' else 'uint%d_t' % storage_bits(ft.length_bits())
            self.line('%s.len = (%s)%s;' % (lv, lt, n))

    def items(self, ft, lv, a, last_tao, rep, n):
        """The `n` items of a dynamic array.  When they are of fixed size a decoder has checked that
        they are all there."""
        self.store_length(ft, lv, n, rep)
        self.elements(ft, lv, a, last_tao, rep, n)

    def elements(self, ft, lv, a, last_tao, rep, n):
        """Encode or decode `n` items.  last_tao: TAO state of the last item (None: the part's run-time state)."""
        el = ft.element
        data = lv if ft.mode == 'static' else lv + '.data'
        eb = fixed_bits(el)
        avail, self.avail = self.avail, (0 if eb is None else self.CHECKED)
        if el.category == 'primitive' and is_byte_int(el):
            self.byte_items(data, a, rep, n, el)
        else:
            i = self.var('i')
            ea = a if eb is not None and eb % 8 == 0 or eb is None and residue(el, False) == 0 else None
            as_view = rep == 'view'
            same = el.category == 'primitive' or self.fp.eff_tao(el, 'message', last_tao) is False
            if same:                         # every item is coded alike
                self.open('for (uint32_t %s = 0U; %s < %s; %s++) {' % (i, i, n if ft.mode == 'dynamic' else n + 'U', i))
                if el.category == 'primitive':
                    self.scalar(el, '%s[%s]' % (data, i), ea)
                else:
                    self.call(el, '&%s[%s]' % (data, i), ea, False, as_view)
                self.close()
            elif ft.mode == 'static':
                if ft.max_size > 1:
                    self.open('for (uint32_t %s = 0U; %s < %dU; %s++) {' % (i, i, ft.max_size - 1, i))
                    self.call(el, '&%s[%s]' % (data, i), ea, False, as_view)
                    self.close()
                if ft.max_size > 0:
                    self.call(el, '&%s[%d]' % (data, ft.max_size - 1), ea, last_tao, as_view)
            else:
                self.open('for (uint32_t %s = 0U; %s + 1U < %s; %s++) {' % (i, i, n, i))
                self.call(el, '&%s[%s]' % (data, i), ea, False, as_view)
                self.close()
                self.open('if (%s > 0U) {' % n)
                self.call(el, '&%s[%s - 1U]' % (data, n), ea, last_tao, as_view)
                self.close()
        if ft.mode == 'static' and eb is not None:
            self.avail = avail - eb * ft.max_size

    def byte_items(self, data, a, rep, n, el):
        """A run of 8-bit integers: a copy, or in a view a pointer into the payload."""
        if rep == 'ptr':
            self.line('%s = %s&%s;' % (data, '(const int8_t*)' if el.kind == 'int' else '', at(0)))
        elif a == 0:
            args = ('&' + at(0), data) if self.enc else (data, '&' + at(0))
            self.line('dc_copy(%s, %s, (size_t)%s);' % (args + (n,)))
        else:
            cast = '' if el.kind != 'int' else '(const uint8_t*)' if self.enc else '(uint8_t*)'
            self.line('dc_%s_bytes(b, bit, %s%s, (size_t)%s);' % ('wr' if self.enc else 'rd', cast, data, n))
        self.line('bit += (int32_t)((uint32_t)%s * 8U);' % n)

    # ---- skipping (the trial item of a full TAO array) --------------------------------------

    def skip_fields(self, fields):
        """Step over fields, checking what a decoder would.  Alignment is not tracked here."""
        i = 0
        while i < len(fields):
            self.ensure(self.run_bits(fields[i:], False), None)
            run = 0
            while i < len(fields) and fixed_bits(fields[i].type) is not None:
                run += fixed_bits(fields[i].type)
                i += 1
            self.advance(run)
            if i < len(fields):
                self.skip_variable(fields[i].type)
                self.avail = 0
                i += 1

    def skip_part(self, part):
        if not part.union:
            self.skip_fields(part.fields)
            return
        tg = self.var('t')
        tb = part.tag_bits()
        full_tags = len(part.fields) == (1 << tb)
        self.open('{')
        self.ensure(tb, None)
        self.line('const uint32_t %s = %s;' % (tg, self.read_raw(tb, None)))
        self.advance(tb)
        arm_avail = self.avail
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

    def skip_variable(self, ft):
        if ft.category == 'compound':
            self.line('bit = %s(b, nbits, bit);' % self.fp.skip_worker(ft, top=False))
            self.line('if (bit < 0) return bit;')
            return
        el = ft.element
        self.open('{')
        n = '%dU' % ft.max_size
        if ft.mode == 'dynamic':
            n = self.var('n')
            self.length_field(ft, n, None)
        eb = fixed_bits(el)
        if eb is not None:
            self.line('bit += (int32_t)(%s * %dU);' % (n, eb))
        else:
            i = self.var('i')
            self.open('for (uint32_t %s = 0U; %s < %s; %s++) {' % (i, i, n, i))
            self.avail = 0
            self.skip_variable(el)
            self.close()
        self.close()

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

    def scalar(self, ft, lv, a):
        n = ft.bitlen
        if self.enc:
            self.write_raw(self.enc_value(ft, lv), n, a)
            return
        self.store(ft, lv, self.read_raw(n, a))
        self.advance(n)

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

    def read_raw(self, n, a):
        """C expression for the next n bits: plain byte loads where they are whole bytes or few enough."""
        if a == 0 and n % 8 == 0:
            ut = 'uint64_t' if n > 32 else 'uint32_t'
            return '(%s)' % ' | '.join(
                ('(%s)%s' % (ut, at(k)) if w == 1 else '(%s)dc_ld%d(&%s)' % (ut, 8 * w, at(k)))
                + (' << %d' % (8 * k) if k else '') for k, w in chunks(n // 8))
        if a is not None and n <= 8:
            nbytes = (a + n + 7) // 8
            return self.word_field('(%s)' % self.get_word(nbytes), nbytes, a, n)
        return ('dc_rd(b, bit, %d)' if n > 32 else 'dc_rd_u32(b, bit, %d)') % n      # no 64-bit shifts if <= 32

    def write_raw(self, value, n, a):
        if a == 0 and n % 8 == 0:
            whole = n in (8, 16, 32)
            v = '(%s)' % value
            if not whole:
                ut = 'uint64_t' if n > 32 else 'uint32_t'
                v = self.var('v')
                self.open('{')
                self.line('const %s %s = (%s)(%s);' % (ut, v, ut, value))
            for k, w in chunks(n // 8):
                x = '(%s >> %d)' % (v, 8 * k) if k else v
                self.line('%s = (uint8_t)%s;' % (at(k), x) if w == 1 else
                          'dc_st%d(&%s, (uint32_t)%s);' % (8 * w, at(k), x))
            if not whole:
                self.close()
        elif a is not None and n <= 8:
            nbytes = (a + n + 7) // 8
            self.put_word([(value, 8 * nbytes - a - n)], nbytes, a)
        elif n > 32:
            self.line('dc_wr(b, bit, (dc_raw_t)(%s), %d);' % (value, n))
        else:
            self.line('dc_wr_u32(b, bit, (uint32_t)(%s), %d);' % (value, n))
        self.advance(n)
