"""Build configuration: profile, frame format, and which directions each type needs.

A configuration names the message and service types an application uses and, for each
part, the directions it needs:

    encode        the application sends it
    decode        the application receives it into a struct
    view          the application receives it into a view struct, whose byte arrays point
                  into the receive buffer instead of being copied

Everything else is derived: nested types inherit the directions of every part that
contains them, a type no configured part reaches is left out, and the generated header
switches off every core feature none of the remaining code needs.

JSON form (all keys optional except "types"):

    {
      "profile": "full",                 # or "bootloader"
      "frame": "both",                   # "classic", "fd" or "both" (bootloader: one of the first two)
      "names": false,                    # add signatures and names to the schema blob, for tools
      "services": ["node", "allocation"], # built-in NodeStatus + GetNodeInfo, allocation client
      "dsdlc": false,                    # also emit dronecan_dsdlc's API (needs libcanard's canard.h)
      "canard_shim": false,              # with dsdlc: provide libcanard's API too, on this transport
      "types": {
        "uavcan.protocol.NodeStatus": "encode",
        "uavcan.protocol.file.Read": {"request": "encode", "response": "view"},
        "uavcan.protocol.dynamic_node_id.Allocation": "encode+decode"
      }
    }

A direction string is one or more of encode, decode and view joined by "+"; "both" means
encode+decode and "all" means encode+decode+view.  For a service, a plain string applies to
both parts.  The command line form is NAME or NAME=SPEC, where SPEC is a direction string or,
for services, "request:DIRS,response:DIRS".
"""

import json

PROFILES = ('full', 'bootloader')
FRAMES = ('classic', 'fd', 'both')
MODES = ('encode', 'decode', 'view')
CODECS = ('fast', 'interpreter')
SERVICES = ('node', 'allocation', 'allocator')
# Types and directions each built-in service needs.
SERVICE_TYPES = {
    'node': {'uavcan.protocol.NodeStatus': {'*': {'encode'}},
             'uavcan.protocol.GetNodeInfo': {'request': {'decode'}, 'response': {'encode'}}},
    'allocation': {'uavcan.protocol.dynamic_node_id.Allocation': {'*': {'encode', 'decode'}}},
    'allocator': {'uavcan.protocol.dynamic_node_id.Allocation': {'*': {'encode', 'decode'}},
                  'uavcan.protocol.NodeStatus': {'*': {'decode'}},
                  'uavcan.protocol.GetNodeInfo': {'request': {'encode'}, 'response': {'decode'}}},
}


class ConfigError(Exception):
    pass


def parse_dirs(text):
    text = text.strip()
    if text == 'both':
        return {'encode', 'decode'}
    if text == 'all':
        return set(MODES)
    out = set()
    for tok in text.split('+'):
        tok = tok.strip()
        if tok not in MODES:
            raise ConfigError('unknown direction %r (use encode, decode, view, both or all)' % tok)
        out.add(tok)
    return out


class Config:
    def __init__(self, profile='full', frame=None, names=False, types=None, codecs=None, dsdlc=False,
                 selection=None, services=(), canard_shim=False, reflective=None):
        if profile not in PROFILES:
            raise ConfigError('profile must be one of %s' % ', '.join(PROFILES))
        frame = frame or ('classic' if profile == 'bootloader' else 'both')
        if frame not in FRAMES:
            raise ConfigError('frame must be one of %s' % ', '.join(FRAMES))
        if profile == 'bootloader' and frame == 'both':
            raise ConfigError('the bootloader profile needs one frame format: classic or fd')
        self.profile, self.frame, self.names = profile, frame, names
        # full name -> 'fast' or 'interpreter'; unlisted types use generated code
        self.codecs = dict(codecs or {})
        for name, codec in self.codecs.items():
            if codec not in CODECS:
                raise ConfigError('codec for %s must be one of %s' % (name, ', '.join(CODECS)))
            if codec == 'interpreter' and profile == 'bootloader':
                raise ConfigError('the bootloader profile has no interpreter (codec for %s)' % name)
        if dsdlc and profile == 'bootloader':
            raise ConfigError('dsdlc compatibility needs libcanard, so it cannot use the bootloader profile')
        self.dsdlc = bool(dsdlc)
        self.canard_shim = bool(canard_shim)
        if self.canard_shim and not self.dsdlc:
            raise ConfigError('the libcanard shim is part of dsdlc compatibility mode; add --dsdlc')
        self.services = tuple(sorted(set(services or ())))
        for sv in self.services:
            if sv not in SERVICES:
                raise ConfigError('unknown service %r (use %s)' % (sv, ', '.join(SERVICES)))
        if ('allocation' in self.services or 'allocator' in self.services) and 'node' not in self.services:
            raise ConfigError('the allocation/allocator services need the node service')
        if self.services and profile == 'bootloader':
            raise ConfigError('the built-in services need the full profile')
        # The value-list API (dc_encode_values, dc_decode_values) and the schema's data type ID
        # index (dc_type_find, dc_type_id), for tools and reflective clients.  Firmware calling
        # generated per-type functions needs neither; dsdlc's API never uses them.
        self.reflective = (not self.dsdlc) if reflective is None else bool(reflective)
        self.selection = selection      # size-selection report, recorded in the generated banner
        # full name -> {part name or '*': set of modes}; None means "every type, all directions"
        self.requested = types

    def codec(self, name):
        return self.codecs.get(name, 'fast')

    def to_json(self):
        out = {'profile': self.profile, 'frame': self.frame, 'names': self.names, 'dsdlc': self.dsdlc}
        if self.services:
            out['services'] = list(self.services)
        if self.canard_shim:
            out['canard_shim'] = True
        if self.reflective != (not self.dsdlc):
            out['reflective'] = self.reflective
        if self.requested is not None:
            types = {}
            for name, spec in sorted(self.requested.items()):
                # A lone wildcard stays compact; with part overrides the whole mapping is kept.
                types[name] = '+'.join(sorted(spec['*'])) if set(spec) == {'*'} else \
                    {k: '+'.join(sorted(v)) for k, v in spec.items()}
            out['types'] = types
        if self.codecs:
            out['codecs'] = dict(sorted(self.codecs.items()))
        if self.selection:
            out['selection'] = self.selection
        return out

    @property
    def tao_modes(self):
        """TAO states the generated code must handle."""
        return {'classic': (True,), 'fd': (False,), 'both': (True, False)}[self.frame]

    @classmethod
    def from_json(cls, path):
        with open(path) as f:
            data = json.load(f)
        types = {}
        for name, spec in data.get('types', {}).items():
            types[name] = parse_spec(spec)
        return cls(data.get('profile', 'full'), data.get('frame'), bool(data.get('names', False)),
                   types if 'types' in data else None, data.get('codecs'), bool(data.get('dsdlc', False)),
                   data.get('selection'), data.get('services', ()), bool(data.get('canard_shim', False)),
                   data.get('reflective'))

    @classmethod
    def from_args(cls, profile, frame, names, type_args, codec_args=None, dsdlc=False, services=None,
                  canard_shim=False, reflective=None):
        types = None
        if type_args:
            types = {}
            for arg in type_args:
                name, _, spec = arg.partition('=')
                types[name.strip()] = parse_spec(spec or 'all')
        codecs = {}
        for arg in codec_args or ():
            name, _, codec = arg.partition('=')
            codecs[name.strip()] = codec.strip()
        svc = [x.strip() for x in (services or '').split(',') if x.strip()]
        return cls(profile or 'full', frame, names, types, codecs, dsdlc, None, svc, canard_shim, reflective)


def parse_spec(spec):
    """{part or '*': modes} from a JSON value or command line spec."""
    if isinstance(spec, dict):
        return {k: parse_dirs(v) for k, v in spec.items()}
    if ':' in spec:
        out = {}
        for item in spec.split(','):
            part, _, dirs = item.partition(':')
            out[part.strip()] = parse_dirs(dirs)
        return out
    return {'*': parse_dirs(spec)}


class Plan:
    """What gets generated: types, per-part modes, and feature switches."""

    def __init__(self, ns, config):
        self.ns, self.config = ns, config
        self.modes = {}            # full name -> {part name: set(modes)}
        requested = config.requested
        if requested is None:
            requested = {n: {'*': set(MODES)} for n in ns.types}
        else:
            requested = {k: {p: set(m) for p, m in v.items()} for k, v in requested.items()}
        for sv in config.services:
            for name, spec in SERVICE_TYPES[sv].items():
                if name not in ns.types:
                    raise ConfigError('the %s service needs %s; add the uavcan namespace' % (sv, name))
                have = requested.setdefault(name, {})
                for part, modes in spec.items():
                    have[part] = set(have.get(part, set())) | modes
        for name, spec in requested.items():
            if name not in ns.types:
                raise ConfigError('unknown type %s' % name)
        for name in config.codecs:
            if name not in requested:
                raise ConfigError('codec given for %s, which is not a configured type' % name)
        for name, spec in requested.items():
            t = ns.types[name]
            parts = [p for p, _ in t.parts()]
            if config.dsdlc and '*' not in spec:
                for p in parts:              # dsdlc's API has both halves of a service
                    spec.setdefault(p, set())
            for key, modes in list(spec.items()):
                if config.dsdlc:
                    modes = set(modes) | {'encode', 'decode'}     # dsdlc's API has both for every part
                    spec[key] = modes
                targets = parts if key == '*' else [key]
                for p in targets:
                    if p not in parts:
                        raise ConfigError('%s has no part %r (parts: %s)' % (name, p, ', '.join(parts)))
                    self._add(t, p, modes)
        self.requested = None if config.requested is None and not config.services else requested
        # Every part of a selected type is declared (structs, schema fields), so the types nested
        # in an unselected service part are needed too, though no codec is generated for them.
        for name in list(self.modes):
            self._declare(ns.types[name])
        self.types = [ns.types[n] for n in sorted(self.modes)]
        self.features = self._features()

    def _add(self, t, part_name, modes):
        have = self.modes.setdefault(t.full_name, {}).setdefault(part_name, set())
        new = set(modes) - have
        if not new:
            return
        have |= new
        part = t.response if part_name == 'response' else t.request
        for f in part.fields:
            ft = f.type.element if f.type.category == 'array' else f.type
            if ft.category == 'compound':
                self._add(ft, 'message', new)

    def _declare(self, t):
        for _, part in t.parts():
            for f in part.fields:
                ft = f.type.element if f.type.category == 'array' else f.type
                if ft.category == 'compound' and ft.full_name not in self.modes:
                    self.modes[ft.full_name] = {}
                    self._declare(ft)

    def part_modes(self, t, part_name):
        return self.modes.get(t.full_name, {}).get(part_name, set())

    def _features(self):
        f = dict(wide=False, float16=False, float16_encode=False, float16_decode=False, union=False,
                 struct_arrays=False, tao_open=False, encode=False, decode=False, view=False,
                 truncated=False, services='node' in self.config.services,
                 allocation='allocation' in self.config.services,
                 allocator='allocator' in self.config.services, canard_shim=self.config.canard_shim,
                 max_payload=0)
        for t in self.types:
            for pname, part in t.parts():
                modes = self.part_modes(t, pname)
                if not modes:
                    continue
                f['encode'] |= 'encode' in modes
                f['decode'] |= bool(modes & {'decode', 'view'})
                f['view'] |= 'view' in modes
                f['union'] |= part.union
                for fld in part.fields:
                    ft = fld.type
                    el = ft.element if ft.category == 'array' else ft
                    if ft.category == 'array' and el.category == 'compound':
                        f['struct_arrays'] = True
                        if ft.tao_eligible() and modes & {'decode', 'view'} and True in self.config.tao_modes:
                            f['tao_open'] = True
                    if el.category == 'primitive':
                        if el.bitlen > 32:
                            f['wide'] = True
                        if el.cast == 'truncated':
                            f['truncated'] = True
                        if el.kind == 'float' and el.bitlen == 16:
                            f['float16'] = True
                            f['float16_encode'] |= 'encode' in modes
                            f['float16_decode'] |= bool(modes & {'decode', 'view'})
                    elif el.category == 'void' and el.bitlen > 32:
                        f['wide'] = True
                f['max_payload'] = max(f['max_payload'], part.max_bytes(tao=False))
        if f['canard_shim']:
            f['float16'] = True       # canardConvertNativeFloatToFloat16 and friends
        if self.config.profile != 'bootloader':
            # The schema blob carries every part of every type, selected or not, and the
            # checker refuses fields needing a switch the build left out: turn those on.
            for t in self.types:
                for _, part in t.parts():
                    f['union'] |= part.union
                    for fld in part.fields:
                        ft = fld.type
                        el = ft.element if ft.category == 'array' else ft
                        if ft.category == 'array' and el.category == 'compound':
                            f['struct_arrays'] = True
                        if el.category in ('primitive', 'void') and el.bitlen > 32:
                            f['wide'] = True
                        if el.category == 'primitive' and el.kind == 'float' and el.bitlen == 16:
                            f['float16'] = True
        return f
