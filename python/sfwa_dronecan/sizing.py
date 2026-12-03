"""Choose generated code or the interpreter for the configured types, whichever links smaller.

The interpreter has a fixed cost (the interpreter itself, the schema blob and the struct layout
tables, which cover every configured type so the reflective API works for all of them) and almost
no per-type cost: each type adds a wrapper call.  Generated code costs nothing fixed and more per
type.  So once any type uses the interpreter, moving the rest there too is nearly free, and the
choice is all or nothing: a firmware that names a few types is smaller with generated code, one
that names many is smaller with the interpreter.  Where the line falls depends on the types and
the target, so this module measures both instead of guessing.  (A per-type pass was tried and
never found a mixed build smaller than the better of the two; --codec still allows one by hand.)

Each build links a stub that calls every public function, with section garbage collection, and
counts text + data.  Views always use generated code and are not affected.  In dsdlc mode the
compatibility wrappers cost the same whichever codec sits beneath them, so they are left out of
the measurement.
"""

import os
import shlex
import shutil
import subprocess
import tempfile

from . import cgen, config

GC = ['-ffunction-sections', '-fdata-sections', '-Wl,--gc-sections']


class SizingError(Exception):
    pass


def usage_stub(plan):
    from .fastpath import FastPath
    lines = ['#include "dronecan.h"', 'static uint8_t buf[65536];', 'volatile int32_t sink;',
             'volatile size_t len;', 'int main(void) {']
    for mode, _t, _pname, p, mtype in FastPath(plan).functions():
        if mode == 'encode':
            call = 'dc_encode_%s(&m, buf, len != 0U)' % p
        else:
            call = 'dc_%s_%s(buf, len, &m, len != 0U)' % (mode, p)
        lines.append('    { static %s m; sink += %s; }' % (mtype, call))
    if plan.config.profile == 'bootloader':
        lines.insert(1, 'void dc_frame_send(const dc_frame_t* f) { sink += (int32_t)f->id; }')
    lines += ['    return (int)sink;', '}']
    return '\n'.join(lines) + '\n'


class Measurer:
    def __init__(self, ns, cfg, cc, size=None, cflags=None, ldflags=None, keep=None):
        if cfg.profile == 'bootloader':
            raise SizingError('the bootloader profile has no interpreter, so there is nothing to choose')
        if cfg.requested is None:
            raise SizingError('size selection needs the configured types (-t or a config file)')
        self.ns, self.cfg, self.cc = ns, cfg, shlex.split(cc)
        self.size = size or self._guess_size(self.cc[0])
        self.cflags = shlex.split(cflags if cflags is not None else '-Os')
        default_ld = '--specs=nano.specs --specs=nosys.specs' if 'none-eabi' in self.cc[0] else ''
        self.ldflags = shlex.split(ldflags if ldflags is not None else default_ld)
        self.tmp = keep or tempfile.mkdtemp(prefix='dc_select_')
        self.builds = 0
        # What the final build generates: the types the services add, and in dsdlc mode both
        # directions of every part (both halves of a service). The measured builds leave out only
        # the compatibility wrappers, which cost the same whichever codec sits beneath them.
        self.types = config.Plan(ns, cfg).requested

    @staticmethod
    def _guess_size(cc):
        base = os.path.basename(cc)
        for suffix in ('gcc', 'cc', 'clang'):
            if base.endswith(suffix):
                cand = os.path.join(os.path.dirname(cc), base[:-len(suffix)] + 'size')
                found = shutil.which(cand) if os.path.dirname(cc) else shutil.which(base[:-len(suffix)] + 'size')
                if found:
                    return found
        found = shutil.which('size')
        if not found:
            raise SizingError('cannot find a size tool for %s; pass --size' % cc)
        return found

    def _config(self, codecs):
        c = self.cfg
        return config.Config(c.profile, c.frame, c.names, {k: {p: set(m) for p, m in v.items()}
                                                           for k, v in self.types.items()}, codecs, False,
                             None, c.services, reflective=c.reflective)

    def cost(self, codecs):
        plan = config.Plan(self.ns, self._config(codecs))
        d = os.path.join(self.tmp, 'b%d' % self.builds)
        self.builds += 1
        header, source = cgen.generate(self.ns, plan)
        cgen.write(d, header, source)
        with open(os.path.join(d, 'main.c'), 'w') as f:
            f.write(usage_stub(plan))
        elf = os.path.join(d, 'prog.elf')
        cmd = self.cc + self.cflags + ['-std=c11', '-w'] + GC + ['-I' + d, os.path.join(d, 'main.c'),
                                                                 os.path.join(d, 'dronecan.c'), '-o', elf] + self.ldflags
        r = subprocess.run(cmd, capture_output=True, text=True)
        if r.returncode != 0:
            raise SizingError('build failed: %s\n%s' % (' '.join(cmd), r.stderr[-3000:]))
        out = subprocess.run([self.size, elf], capture_output=True, text=True)
        try:
            text, data = out.stdout.splitlines()[1].split()[:2]
            n = int(text) + int(data)
        except (IndexError, ValueError):
            raise SizingError('cannot read Berkeley-format output from %s (an ELF toolchain is needed):\n%s'
                              % (self.size, out.stdout + out.stderr))
        return n


def select(ns, cfg, cc, size=None, cflags=None, ldflags=None, log=None):
    """Return (codecs, report) for the smaller of the two builds."""
    m = Measurer(ns, cfg, cc, size, cflags, ldflags)
    # The plan's types: the configured ones and those the built-in services add (NodeStatus,
    # GetNodeInfo, Allocation), which would otherwise always stay generated code.
    names = sorted(m.types)
    say = log or (lambda s: None)
    fast = m.cost({})
    interp_all = {n: 'interpreter' for n in names}
    interp = m.cost(interp_all)
    say('all generated code: %d bytes' % fast)
    say('all interpreter:    %d bytes' % interp)
    best = {} if fast <= interp else interp_all
    target = ' '.join([os.path.basename(m.cc[0])] + m.cc[1:] + m.cflags)
    report = ('%s: generated code %d B, interpreter %d B; chose %s for %d types'
              % (target, fast, interp, 'the interpreter' if best else 'generated code', len(names)))
    shutil.rmtree(m.tmp, ignore_errors=True)
    return best, report
