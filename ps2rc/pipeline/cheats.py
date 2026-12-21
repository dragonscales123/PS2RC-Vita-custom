"""Program-patch cheats built into a translation: a fixed list of PCSX2 .pnach codes that write into the program's
code, each translated both ways behind a run-time flag (pack.toml [translate] cheats = "<list>.pnach").

The run-time cheat engine (hle/core/hle_cheats.c) applies a player's .pnach to guest RAM once per vblank, the way
PCSX2 applies pnach patches. On a recompiled program a write into the code range changes nothing (the code is C) and
on the PSP / Vita that range holds runtime buffers, so the engine refuses such writes - except the ones this module
built in: a code word written by an active .pnach line that matches a built-in (address, value) pair counts towards
its cheat, and once every word of a cheat has been written the cheat's bit in `rc_cheat_bits` is set (it stays set:
the console's code would stay patched too).

How a cheat is built in (whole-function versions):
  - every function F that contains a patched word gets, for each non-empty subset S of the cheats patching it, a
    second translation fn_<F>__ck<mask of S> of F's code with the words of S applied, made in the same unit-wide
    context as the main translation (backend_c.LAST_EMIT: lowonly, vsh_safe, exempt ...) with its own per-function
    analyses (CFG, liveness, constants, narrowing, nocs, VU0 / FPU cleanliness) run on the patched code, so both
    control paths of a branch / jump / delay-slot patch are translated as such;
  - F's own translation is unchanged except for one line at its entry:
        { uint32_t ck_ = rc_cheat_bits & <mask of F's cheats>; if (ck_) { rc_ck_<F>(c, ck_); return; } }
    rc_ck_<F> (main_cheats.c) runs the version of the cheats that are on. With every flag off the program runs the
    original translation (one load + test per call of F);
  - the version's interface must fit the whole-program analyses the callers were translated with: its argument
    liveness is within F's, it passes / returns no non-canonical (64-bit) value F does not, the argument slots F's
    callers write as one word are still read as one word, and (lever vshx) it keeps c->vu0 if F was a vu0-safe callee.
    A cheat whose version breaks one of these, or that patches a function the HLE / a pack native replaces (hooks.def,
    natives, patch_dir, textpatch, call sites) is not built in and is reported (stats.json "cheats", the log).

The list is a .pnach (PCSX2 format, raw / decrypted codes): every uncommented `patch=` line of an EE 32-bit write into
the code range ([memory] code) is a program-patch word; [group] names are the cheats. Other lines (conditions, data
writes) are ignored here (the run-time engine applies them from the player's file).
"""
import os
import re

from ps2rc import backend_c
from ps2rc.image import Image, Segment

MAX_CHEATS = 32                  # bits of rc_cheat_bits
MAX_PER_FUNCTION = 4             # 2^n - 1 versions of a function


class Cheat:
    def __init__(self, k, name):
        self.k, self.name = k, name
        self.words = []          # [(addr, new, orig)]
        self.notes = []          # why words / the cheat were left out
        self.built = False


def _strip(line):
    i = line.find("//")
    return (line[:i] if i >= 0 else line).strip()


def parse_list(path, code_lo, code_hi):
    """[Cheat] of a .pnach list: the EE 32-bit writes into [code_lo, code_hi) of each group (unlabelled lines form a
    group named after the file)."""
    cheats, cur = [], None
    more = [0, False]                                # data lines still to come of a multi-line code; 6-code count next
    for raw in open(path, encoding="utf-8", errors="replace"):
        s = raw.strip()
        if s.startswith("[") and "]" in s:
            name = s[1:s.index("]")].strip()
            cur = Cheat(len(cheats), name)
            cheats.append(cur)
            more = [0, False]
            continue
        s = _strip(raw)
        m = re.match(r"patch\s*=\s*(\d+)\s*,\s*(\w+)\s*,\s*([0-9a-fA-F]+)\s*,\s*(\w+)\s*,\s*([0-9a-fA-F]+)$", s)
        if not m:
            continue
        place, cpu, addr, typ, val = m.group(1), m.group(2).upper(), int(m.group(3), 16), m.group(4).lower(), \
            int(m.group(5), 16)
        if cur is None:
            cur = Cheat(len(cheats), os.path.basename(path))
            cheats.append(cur)
        if cpu != "EE":
            continue
        if typ == "extended":
            if more[1]:                              # 000Xnnnn iiiiiiii: n pointers, two offsets a line after this
                n = (addr & 0xFFFF) or 1
                more = [(n - 1 + 1) // 2 if n > 1 else 0, False]
                continue
            if more[0]:                              # the value / offset line of a multi-line code: data
                more[0] -= 1
                continue
            if addr >> 28 in (4, 5) or addr >> 16 in (0x3040, 0x3050):
                more = [1, False]
            elif addr >> 28 == 6:
                more = [0, True]
            kind, a = addr >> 28, addr & 0x0FFFFFFF
        elif typ == "word":
            kind, a = 2, addr
        elif typ in ("byte", "short"):
            kind, a = (0 if typ == "byte" else 1), addr
        else:
            continue
        if not code_lo <= (a & 0x1FFFFFFF) < code_hi:
            continue
        if kind != 2 or a & 3:
            cur.notes.append("%08x: %s write into the code (only aligned 32-bit writes can be built in)"
                             % (a, typ if typ != "extended" else "type %X" % kind))
            continue
        cur.words.append((a & 0x1FFFFFFF, val & 0xFFFFFFFF, None))
    return [c for c in cheats if c.words or c.notes]


def patched_image(img, words):
    """A copy of img with the 32-bit words {addr: value} written."""
    segs = []
    for s in img.segments:
        mine = [(a, v) for a, v in words.items() if s.vaddr <= a and a + 4 <= s.vaddr + s.filesz]
        if not mine:
            segs.append(s)
            continue
        data = bytearray(s.data)
        for a, v in mine:
            data[a - s.vaddr:a - s.vaddr + 4] = v.to_bytes(4, "little")
        segs.append(Segment(s.vaddr, s.filesz, s.memsz, s.flags, bytes(data)))
    return Image(img.path, img.entry, img.gp, segs, list(img.overlay_slots))


def _fn_with(fn, addrs):
    import copy
    f2 = copy.copy(fn)
    f2.addrs = set(addrs)
    return f2


def _call_targets(f):
    out = set()
    for x in f.addrs:
        for _t, e in f.succ[x]:
            if e is not None:
                out.add(e[1])
        for e in f.exits[x]:
            if e[0] in ("tail", "call"):
                out.add(e[1])
    return out


class _InEmit:
    """backend_c._LOCAL as the main unit's _emit_parts had it (backend_c.LAST_EMIT)."""
    def __enter__(self):
        self.saved = dict(backend_c._LOCAL)
        backend_c._LOCAL.clear()
        backend_c._LOCAL.update(backend_c.LAST_EMIT["local"])
        return backend_c._LOCAL

    def __exit__(self, *a):
        backend_c._LOCAL.clear()
        backend_c._LOCAL.update(self.saved)


def build(p, img, funcs, code, list_path, opts, narrow_args, checks, files, unit="main", log=print):
    """Translate the program-patch cheats of list_path into `files` (the main unit's {name: text}, changed in place:
    the dispatch line in each patched function, <unit>_cheats.c added). opts: the main unit's variant_opts;
    narrow_args: (livein, wide_args, wide_rets, exact starts) as the main narrowing used; checks: {reason: set of
    guest addresses} of functions a cheat may not patch. Returns the stats.json record."""
    from ps2rc.analysis.functions import discover_functions
    from ps2rc.analysis.width import narrowable
    from ps2rc.pipeline import translate as tr
    if backend_c.LAST_EMIT.get("unit") != unit:
        raise SystemExit("cheats: the main unit's emit context is missing (backend_c.LAST_EMIT)")
    if backend_c.RLIVE.get("on"):
        raise SystemExit("cheats: not supported with lever rlive (callers' return demand is not checked)")
    checks = dict(checks)
    named = checks.pop("_named", set())
    lo, hi = code[0]
    cheats = parse_list(list_path, lo, hi)
    if len(cheats) > MAX_CHEATS:
        raise SystemExit("cheats: %d program-patch cheats in %s, at most %d" % (len(cheats), list_path, MAX_CHEATS))
    starts = set(funcs)
    sorted_starts = sorted(funcs)
    import bisect

    def owner(a):
        i = bisect.bisect_right(sorted_starts, a) - 1
        while i >= 0 and sorted_starts[i] > a - 0x100000:
            if a in funcs[sorted_starts[i]].addrs:
                return sorted_starts[i]
            i -= 1
        return None
    # words -> functions; refusals by function
    by_fn = {}                                       # function -> {cheat k: {addr: new}}
    for ch in cheats:
        keep = []
        for a, new, _o in ch.words:
            orig = img.word(a)
            if new == orig:
                continue                             # writes the original word: nothing to build
            f = owner(a)
            if f is None:
                ch.notes.append("%08x: not in a translated function" % a)
                continue
            if f in named:
                log("  cheats: note: fn_%08x (%s, %08x) is named in the HLE / pack sources - check by hand that they "
                    "do not replace or re-implement it" % (f, ch.name, a))
            why = [r for r, s in checks.items() if f in s]
            if why:
                ch.notes.append("%08x: in fn_%08x, %s" % (a, f, ", ".join(why)))
                continue
            keep.append((a, new, orig, f))
        ch.words = [(a, n, o) for a, n, o, _f in keep]
        if not keep and not ch.notes:
            ch.notes.append("writes only the original code words")
        if ch.notes:                                 # a cheat is built in whole or not at all
            continue
        for a, new, orig, f in keep:
            by_fn.setdefault(f, {}).setdefault(ch.k, {})[a] = new
    for f, d in list(by_fn.items()):
        if len(d) > MAX_PER_FUNCTION:
            for k in sorted(d)[MAX_PER_FUNCTION:]:
                cheats[k].notes.append("fn_%08x: more than %d cheats patch it" % (f, MAX_PER_FUNCTION))
    ok = {ch.k for ch in cheats if not ch.notes and ch.words}
    # function extents of the patched code (a patch can make code reachable that was not, e.g. a removed return)
    all_words = {a: n for ch in cheats if ch.k in ok for a, n, _o in ch.words}
    ext = {}
    if all_words:
        pimg = patched_image(img, all_words)
        pfuncs = discover_functions(pimg, code, extra_seeds=[img.entry]).functions
        for f in by_fn:
            if f in pfuncs:
                ext[f] = pfuncs[f].addrs
    livein, wide_args, wide_rets, exact = narrow_args
    cache, fpu_fast, abi, v5 = opts.get("cache", False), opts.get("fpu_fast", False), opts.get("abi", False), \
        opts.get("v5")
    exempt = frozenset(opts.get("abi_exempt") or ()) if cache else frozenset()
    levers = backend_c._levers(v5, cache, fpu_fast, abi)
    plan = opts.get("narrow") or {}
    versions = {}                                    # function -> {mask: C text}
    failed = {}                                      # cheat k -> reason
    for f in sorted(by_fn):
        ks = sorted(k for k in by_fn[f] if k in ok)
        if not ks:
            continue
        fn = funcs[f]
        jt = {jr: targets for jr, _table, targets in fn.jump_tables}
        texts = {}
        for sub in range(1, 1 << len(ks)):
            S = [ks[i] for i in range(len(ks)) if sub >> i & 1]
            words = {a: n for k in S for a, n in by_fn[f][k].items()}
            simg = patched_image(img, words)
            addrs = set(fn.addrs) | set(ext.get(f, ()))
            sfn = _fn_with(fn, addrs)
            mask = sum(1 << k for k in S)
            why = _interface(tr, simg, img, f, fn, sfn, jt, starts, livein, wide_args, wide_rets, exact, plan, levers,
                             cache, exempt, abi, narrowable)
            if why:
                for k in S:
                    failed.setdefault(k, "fn_%08x version with %s: %s" % (
                        f, "+".join(cheats[j].name for j in S), why))
                continue
            nr = narrowable(simg, sfn, starts, livein, wide_args, wide_rets, abi=f not in exact) if abi else \
                frozenset()
            try:
                with _InEmit():
                    text = backend_c.translate_function(simg, f, sfn.addrs, jt, starts, cache, nr, fpu_fast,
                                                        abi and f not in exempt, livein, program_abi=abi, v5=v5)
            except backend_c.Unsupported as e:
                for k in S:
                    failed.setdefault(k, "fn_%08x: %s" % (f, e))
                continue
            head = "void %s(R5900Ctx *c)" % backend_c.fname(f)
            if not text.startswith(head + "\n"):
                raise SystemExit("cheats: unexpected translation head for fn_%08x" % f)
            texts[mask] = "void %s__ck%x(R5900Ctx *c)" % (backend_c.fname(f), mask) + text[len(head):]
        versions[f] = texts
    for k, why in failed.items():
        cheats[k].notes.append(why)
    built = {ch.k for ch in cheats if not ch.notes and ch.words}
    # a function keeps the versions of built cheats only (every subset of them must exist)
    disp, bodies, entry_lines = [], [], {}
    for f in sorted(versions):
        ks = sorted(k for k in by_fn[f] if k in built)
        if not ks:
            continue
        fmask = sum(1 << k for k in ks)
        name = backend_c.fname(f)
        cases = []
        for sub in range(1, 1 << len(ks)):
            m = sum(1 << ks[i] for i in range(len(ks)) if sub >> i & 1)
            bodies.append(versions[f][m])
            cases.append("    case 0x%xu: %s__ck%x(c); return;" % (m, name, m))
        disp += ["void rc_ck_%s(R5900Ctx *c, uint32_t on)" % name, "{", "    switch (on) {"] + cases + \
                ["    default: break;", "    }", "}", ""]
        entry_lines[name] = ("    { extern uint32_t rc_cheat_bits; extern void rc_ck_%s(R5900Ctx *, uint32_t); "
                             "uint32_t ck_ = rc_cheat_bits & 0x%xu; if (__builtin_expect(ck_ != 0, 0)) "
                             "{ rc_ck_%s(c, ck_); return; } }" % (name, fmask, name))
    # the dispatch lines into the main units
    placed = set()
    for fname_c, text in list(files.items()):
        if not fname_c.endswith(".c"):
            continue
        changed = False
        for name, line in entry_lines.items():
            head = "\nvoid %s(R5900Ctx *c)\n{\n" % name
            i = text.find(head)
            if i < 0:
                continue
            j = i + len(head)
            text = text[:j] + line + "\n" + text[j:]
            placed.add(name)
            changed = True
        if changed:
            files[fname_c] = text
    missing = sorted(set(entry_lines) - placed)
    if missing:
        raise SystemExit("cheats: no definition found for %s" % ", ".join(missing))
    words = [(a, n, o, ch.k) for ch in cheats if ch.k in built for a, n, o in ch.words]
    tab = ["const uint32_t *rc_cheat_prog(int *nwords, int *ncheats, const char *const **names)", "{",
           "    static const uint32_t w[] = {      /* guest address, patched word, original word, cheat */"]
    tab += ["        0x%08xu, 0x%08xu, 0x%08xu, %du," % w for w in words] or ["        0u, 0u, 0u, 0u,"]
    tab += ["    };", "    static const char *const n[] = {"]
    tab += ["        \"%s\"," % _c_str(ch.name) for ch in cheats] or ["        \"\","]
    tab += ["    };", "    *nwords = %d;" % len(words), "    *ncheats = %d;" % len(cheats), "    *names = n;",
            "    return w;", "}", ""]
    unit_text = ["/* generated by ps2rc/pipeline/cheats.py - program-patch cheats built in from %s (game-derived: "
                 "local only) */" % os.path.basename(list_path), '#include "%s.h"' % unit, ""]
    unit_text += ["void %s__ck%x(R5900Ctx *c);" % (backend_c.fname(f), m) for f in sorted(versions)
                  for m in sorted(versions[f]) if versions[f][m] in bodies]
    unit_text += [""] + bodies + [""] + disp + tab
    files["%s_cheats.c" % unit] = "\n".join(unit_text)
    rec = {"list": os.path.basename(list_path), "cheats": []}
    for ch in cheats:
        r = {"bit": ch.k, "name": ch.name, "built_in": ch.k in built,
             "words": ["%08x %08x (was %08x)" % (a, n, o) for a, n, o in ch.words],
             "functions": sorted({"fn_%08x" % f for f in by_fn for k in by_fn[f] if k == ch.k})}
        if ch.notes:
            r["not_built_in"] = ch.notes
        rec["cheats"].append(r)
        log("  cheats: [%d] %-40s %s" % (ch.k, ch.name, "built in (%s)" % ", ".join(r["functions"])
                                          if ch.k in built else "NOT built in: " + "; ".join(ch.notes)))
    rec["versions"] = sum(len([m for m in versions[f] if versions[f][m] in bodies]) for f in versions)
    rec["c_bytes"] = len(files["%s_cheats.c" % unit])
    log("  cheats: %d of %d built in, %d function versions, %d bytes of C (%s_cheats.c)"
        % (len(built), len(cheats), rec["versions"], rec["c_bytes"], unit))
    return rec


def _c_str(s):
    return "".join(ch if 32 <= ord(ch) < 127 and ch not in "\"\\?" else "_" for ch in s)


def _interface(tr, simg, img, f, fn, sfn, jt, starts, livein, wide_args, wide_rets, exact, plan, levers, cache,
               exempt, abi, narrowable):
    """None if the patched version of f fits the interface the program was translated with, else why not."""
    if not abi:
        return None                                  # exact translation: everything goes through the context
    sf = tr.build_fns(simg, {f: sfn})
    of = tr.build_fns(img, {f: fn})
    if f not in sf or sfn.start not in sf[f].insn:
        return "its patched code does not start a function"
    li = tr._livein_fn(sf[f], livein)[0]
    lo = tr._livein_fn(of[f], livein)[0]                 # the original, the same way (the program's livein is a
    extra = li & ~lo & ~livein.get(f, tr.ARGS)           # bounded number of rounds: compare like with like)
    if extra:
        return "reads argument registers its callers do not pass (mask %x)" % extra
    wa = set(wide_args)
    sargs, sret = tr._wide_fn(f, sf[f], wa, wide_rets, livein)
    oargs, _oret = tr._wide_fn(f, of[f], wa, wide_rets, livein)
    more = set(sargs) - set(oargs) - wa
    if more:
        return "passes a 64-bit argument to %s" % ", ".join("fn_%08x" % t for t in sorted(more) if t is not None)
    if sret and f not in wide_rets:
        return "returns a 64-bit v0 its callers narrow"
    with _InEmit() as loc:
        nr = narrowable(simg, sfn, starts, livein, wide_args, wide_rets, abi=f not in exact)
        cf, nrf, _d, _c, _q = backend_c._plan(simg, f, sfn.addrs, jt, starts, nr, levers, cache)
        low = loc.get("lowonly", {}).get(f, 0)
        if low:
            slow = backend_c._lowonly_args(cf, jt, nrf, livein)
            if low & ~slow:
                return "reads the upper word of an argument its callers write as one word (mask %x)" % (low & ~slow)
        safe = loc.get("vsh_safe") or frozenset()
        if f in safe:
            own = backend_c._vsh_safe(simg, {f: sfn}, [f], starts)    # its own instructions (callees: below)
            if f not in own or any(t != f and t not in safe for t in _call_targets(cf)):
                return "may change c->vu0 where its callers keep VU0 shadows (vshx)"
    return None
