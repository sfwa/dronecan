"""Helpers shared by tests: types whose part ends in a TAO array of structures."""


def tao_struct_tails(ns):
    out = []
    for name in sorted(ns.types):
        t = ns.types[name]
        for pname, part in t.parts():
            if part.fields and not part.union:
                f = part.fields[-1].type
                if f.category == 'array' and f.mode == 'dynamic' and f.element.category == 'compound' and \
                        f.tao_eligible():
                    out.append((t, pname, f))
    return out
