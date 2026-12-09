"""Command line: python3 -m sfwa_dronecan <command> ...

  generate  Compile DSDL into one dronecan.c and one dronecan.h.
  select    Measure generated code against the interpreter for the configured types with a
            cross compiler, and write a configuration (or the library) using the smaller.
  compat    Compare two DSDL trees and report wire-incompatible changes.
"""

import argparse
import sys

import json

from . import cgen, config, dsdl, sizing


def load(args):
    ns = dsdl.load(args.dsdl)
    for w in ns.warnings:
        print('warning: ' + w, file=sys.stderr)
    if args.config:
        cfg = config.Config.from_json(args.config)
    else:
        cfg = config.Config.from_args(args.profile, args.frame, args.names, args.types, args.codecs, args.dsdlc,
                                      args.services, args.canard_shim, args.reflective)
    return ns, cfg


def emit(ns, cfg, out):
    plan = config.Plan(ns, cfg)
    header, source = cgen.generate(ns, plan)
    extra = cgen.dsdlc_headers(plan) if cfg.dsdlc else {}
    if not cfg.canard_shim:
        extra['dronecan_node_template.c'] = cgen.node_template(plan)
    cgen.write(out, header, source, extra or None)
    files = ['%s/dronecan.h' % out, '%s/dronecan.c' % out]
    if 'dronecan_node_template.c' in extra:
        files.append('%s/dronecan_node_template.c' % out)
    print('%d types, profile %s, frames %s -> %s'
          % (len(plan.types), cfg.profile, cfg.frame, ', '.join(files)))


def cmd_generate(args):
    ns, cfg = load(args)
    emit(ns, cfg, args.out)
    return 0


def cmd_select(args):
    ns, cfg = load(args)
    if not args.out and not args.write:
        print('note: neither --out nor --write given; reporting only', file=sys.stderr)
    codecs, report = sizing.select(ns, cfg, args.cc, args.size, args.cflags, args.ldflags, log=print)
    print(report)
    cfg.codecs, cfg.selection = codecs, report
    if args.write:
        with open(args.write, 'w') as f:
            json.dump(cfg.to_json(), f, indent=2)
            f.write('\n')
        print('configuration -> %s' % args.write)
    if args.out:
        emit(ns, cfg, args.out)
    return 0


def cmd_compat(args):
    old, new = dsdl.load(args.old), dsdl.load(args.new)
    problems = []
    for name, t in sorted(old.types.items()):
        n = new.types.get(name)
        if n is None:
            problems.append('removed: %s' % name)
            continue
        if n.data_type_signature() != t.data_type_signature():
            problems.append('signature changed: %s %016X -> %016X' % (name, t.data_type_signature(), n.data_type_signature()))
        elif n.computed_signature() != t.computed_signature():
            # OVERRIDE_SIGNATURE pins the wire signature, so a reordered or retyped field leaves
            # it unchanged: compare the structure the signature would have been computed from.
            problems.append('structure changed under OVERRIDE_SIGNATURE: %s %016X -> %016X'
                            % (name, t.computed_signature(), n.computed_signature()))
        if n.default_id != t.default_id:
            problems.append('ID changed: %s %s -> %s' % (name, t.default_id, n.default_id))
        for (pn, po), (_, pnew) in zip(t.parts(), n.parts()):
            if po.max_bytes() != pnew.max_bytes():
                problems.append('maximum size changed: %s %s %d -> %d bytes' % (name, pn, po.max_bytes(), pnew.max_bytes()))
    for p in problems:
        print(p)
    print('%d incompatible change(s)' % len(problems))
    return 1 if problems else 0


def main(argv=None):
    ap = argparse.ArgumentParser(prog='python3 -m sfwa_dronecan')
    sub = ap.add_subparsers(dest='command', required=True)
    g = sub.add_parser('generate', help='compile DSDL into dronecan.c and dronecan.h')
    g.add_argument('--out', '-o', required=True, help='output directory')
    add_config_args(g)
    g.set_defaults(func=cmd_generate)
    s = sub.add_parser('select', help='pick generated code or the interpreter by measured size')
    s.add_argument('--cc', default='arm-none-eabi-gcc', help='C compiler for the target (default arm-none-eabi-gcc)')
    s.add_argument('--size', help='size tool printing Berkeley format (default: from --cc)')
    s.add_argument('--cflags', help='target flags, e.g. "-Os -mcpu=cortex-m0 -mthumb" (default -Os)')
    s.add_argument('--ldflags', help='link flags (default for arm-none-eabi: nano and nosys specs)')
    s.add_argument('--write', '-w', help='write the resolved JSON configuration here')
    s.add_argument('--out', '-o', help='also generate the library here')
    add_config_args(s)
    s.set_defaults(func=cmd_select)
    c = sub.add_parser('compat', help='report wire-incompatible changes between two DSDL trees')
    c.add_argument('--old', nargs='+', required=True)
    c.add_argument('--new', nargs='+', required=True)
    c.set_defaults(func=cmd_compat)
    args = ap.parse_args(argv)
    try:
        return args.func(args)
    except (dsdl.DsdlError, config.ConfigError, sizing.SizingError) as ex:
        print('error: %s' % ex, file=sys.stderr)
        return 2


def add_config_args(g):
    g.add_argument('dsdl', nargs='+', help='root namespace directories')
    g.add_argument('--type', '-t', action='append', dest='types', metavar='NAME[=DIRS]',
                   help='include a type and what it contains; DIRS is encode, decode, view, both or all '
                        '(joined with +), or request:DIRS,response:DIRS for services (repeatable; default: '
                        'every type, every direction)')
    g.add_argument('--config', '-c', help='JSON configuration (see sfwa_dronecan/config.py); replaces -t')
    g.add_argument('--profile', choices=config.PROFILES, help='full (default) or bootloader')
    g.add_argument('--frame', choices=config.FRAMES, help='classic, fd or both (bootloader: classic or fd)')
    g.add_argument('--names', action='store_true', help='add type signatures and type and field names to the schema blob, for tools')
    g.add_argument('--codec', action='append', dest='codecs', metavar='NAME=fast|interpreter',
                   help='implement a type with generated code (default) or the interpreter (repeatable)')
    g.add_argument('--services', metavar='node[,allocation][,allocator]',
                   help='built-in node services: node (NodeStatus, GetNodeInfo), allocation (ID allocation client), allocator (ID allocator server)')
    g.add_argument('--dsdlc', action='store_true',
                   help='also emit dronecan_dsdlc-compatible functions, headers and libcanard C++ wrappers')
    g.add_argument('--reflective', dest='reflective', action='store_true', default=None,
                   help='keep the value-list API and data type ID index (default, except with --dsdlc)')
    g.add_argument('--no-reflective', dest='reflective', action='store_false',
                   help='leave out the value-list API and data type ID index (firmware using generated functions)')
    g.add_argument('--canard-shim', action='store_true',
                   help='with --dsdlc: provide libcanard\'s API (canard.h) on this transport instead of libcanard')


if __name__ == '__main__':
    sys.exit(main())
