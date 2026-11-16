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
      "names": false,                    # keep names in the schema blob (full profile only)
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
    def __init__(self, profile='full', frame=None, names=False, types=None):
        if profile not in PROFILES:
            raise ConfigError('profile must be one of %s' % ', '.join(PROFILES))
        frame = frame or ('classic' if profile == 'bootloader' else 'both')
        if frame not in FRAMES:
            raise ConfigError('frame must be one of %s' % ', '.join(FRAMES))
        if profile == 'bootloader' and frame == 'both':
            raise ConfigError('the bootloader profile needs one frame format: classic or fd')
        self.profile, self.frame, self.names = profile, frame, names
        # full name -> {part name or '*': set of modes}; None means "every type, all directions"
        self.requested = types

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
        return cls(data.get('profile', 'full'), data.get('frame'), bool(data.get('names', False)), types)

    @classmethod
    def from_args(cls, profile, frame, names, type_args):
        types = None
        if type_args:
            types = {}
            for arg in type_args:
                name, _, spec = arg.partition('=')
                types[name.strip()] = parse_spec(spec or 'all')
        return cls(profile or 'full', frame, names, types)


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
        for name, spec in requested.items():
            if name not in ns.types:
                raise ConfigError('unknown type %s' % name)
            t = ns.types[name]
            parts = [p for p, _ in t.parts()]
            for key, modes in spec.items():
                targets = parts if key == '*' else [key]
                for p in targets:
                    if p not in parts:
                        raise ConfigError('%s has no part %r (parts: %s)' % (name, p, ', '.join(parts)))
                    self._add(t, p, modes)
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

    def part_modes(self, t, part_name):
        return self.modes.get(t.full_name, {}).get(part_name, set())

    def _features(self):
        f = dict(wide=False, float16=False, float16_encode=False, float16_decode=False, union=False,
                 struct_arrays=False, tao_open=False, encode=False, decode=False, view=False,
                 truncated=False)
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
        return f
