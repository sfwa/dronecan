"""Command line: python3 -m sfwa_dronecan <command> ...

  generate  Compile DSDL into one dronecan.c and one dronecan.h.
  compat    Compare two DSDL trees and report wire-incompatible changes.
"""

import argparse
import sys

from . import cgen, config, dsdl


def cmd_generate(args):
    ns = dsdl.load(args.dsdl)
    for w in ns.warnings:
        print('warning: ' + w, file=sys.stderr)
    if args.config:
        cfg = config.Config.from_json(args.config)
    else:
        cfg = config.Config.from_args(args.profile, args.frame, args.names, args.types)
    plan = config.Plan(ns, cfg)
    header, source = cgen.generate(ns, plan)
    cgen.write(args.out, header, source)
    print('%d types, profile %s, frames %s -> %s/dronecan.h, %s/dronecan.c'
          % (len(plan.types), cfg.profile, cfg.frame, args.out, args.out))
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
    g.add_argument('dsdl', nargs='+', help='root namespace directories')
    g.add_argument('--out', '-o', required=True, help='output directory')
    g.add_argument('--type', '-t', action='append', dest='types', metavar='NAME[=DIRS]',
                   help='include a type and what it contains; DIRS is encode, decode, view, both or all '
                        '(joined with +), or request:DIRS,response:DIRS for services (repeatable; default: '
                        'every type, every direction)')
    g.add_argument('--config', '-c', help='JSON configuration (see sfwa_dronecan/config.py); replaces -t')
    g.add_argument('--profile', choices=config.PROFILES, help='full (default) or bootloader')
    g.add_argument('--frame', choices=config.FRAMES, help='classic, fd or both (bootloader: classic or fd)')
    g.add_argument('--names', action='store_true', help='keep type and field names in the schema blob')
    g.set_defaults(func=cmd_generate)
    c = sub.add_parser('compat', help='report wire-incompatible changes between two DSDL trees')
    c.add_argument('--old', nargs='+', required=True)
    c.add_argument('--new', nargs='+', required=True)
    c.set_defaults(func=cmd_compat)
    args = ap.parse_args(argv)
    try:
        return args.func(args)
    except (dsdl.DsdlError, config.ConfigError) as ex:
        print('error: %s' % ex, file=sys.stderr)
        return 2


if __name__ == '__main__':
    sys.exit(main())
