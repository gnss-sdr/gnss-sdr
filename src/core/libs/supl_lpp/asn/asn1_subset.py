#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 Carles Fernandez-Prades <cfernandez(at)cttc.es>
# SPDX-License-Identifier: GPL-3.0-or-later
"""Cut ASN.1 modules down to the types reachable from a set of roots, after
dropping components by rule, without changing the PER encoding of what stays.

What happens to a dropped component depends on where it sits:

* an extension addition (or a whole addition group) with nothing kept after
  it is removed. A PER decoder skips additions it does not know, so a message
  that carries one still decodes;
* anything else (root component, root alternative, addition followed by a
  kept one, member of a kept group) keeps its place and gets the placeholder
  type. Its presence bit or choice index is still decoded; its content is
  not, so a message that carries one must be rejected by the caller. A
  mandatory SEQUENCE component cannot be dropped;
* an extension alternative of a CHOICE that is removed makes the decoder
  fail on a message that selects it.

Types left unreachable are not emitted. Several input modules are merged
into one output module (IMPORTS and EXPORTS are discarded).

Rules file, one rule per line, '#' starts a comment:

    module     <name of the output module>
    root       <type name>
    stub       <name of the placeholder type, defined as NULL>
    drop       <regex on Type.component[.component]>
    drop-type  <regex on the name of the type a component refers to>
    keep       <regex on a path, exempt from drop and drop-type>
    keep-type  <regex on a type name, exempt from drop-type>
"""

import argparse
import collections
import re
import sys

TOKEN = re.compile(
    r"""
    (?P<ws>\s+)
  | (?P<assign>::=)
  | (?P<lgroup>\[\[)
  | (?P<rgroup>\]\])
  | (?P<ellipsis>\.\.\.)
  | (?P<range>\.\.)
  | (?P<string>"[^"]*")
  | (?P<number>-?\d+)
  | (?P<ident>[A-Za-z](?:-?[A-Za-z0-9])*)
  | (?P<punct>.)
""",
    re.X | re.S,
)

Tok = collections.namedtuple("Tok", "kind text start end")
STOP = (",", "}", "]]", "OPTIONAL", "DEFAULT")
BUILTIN = ("INTEGER", "BOOLEAN", "ENUMERATED", "OCTET", "BIT", "NULL")


class SubsetError(Exception):
    pass


def strip_comments(text):
    """Blank out comments: from '--' to the next '--' or the end of the line."""
    out = []
    for line in text.split("\n"):
        res = []
        i = 0
        while True:
            j = line.find("--", i)
            if j < 0:
                res.append(line[i:])
                break
            res.append(line[i:j])
            k = line.find("--", j + 2)
            if k < 0:
                res.append(" " * (len(line) - j))
                break
            res.append(" " * (k + 2 - j))
            i = k + 2
        out.append("".join(res))
    return "\n".join(out)


class Module:
    def __init__(self, path):
        self.path = path
        with open(path, encoding="utf-8") as f:
            self.text = strip_comments(f.read())
        self.toks = [
            Tok(m.lastgroup, m.group(), m.start(), m.end())
            for m in TOKEN.finditer(self.text)
            if m.lastgroup != "ws"
        ]
        self.types = collections.OrderedDict()
        self.values = collections.OrderedDict()
        self.order = []
        self.parse()

    def src(self, a, b):
        return " ".join(self.text[self.toks[a].start : self.toks[b - 1].end].split())

    def fail(self, pos, what):
        line = self.text.count("\n", 0, self.toks[pos].start) + 1
        raise SubsetError("%s:%d: %s (at '%s')" % (self.path, line, what, self.toks[pos].text))

    def parse(self):
        t = self.toks
        begin = next(k for k, x in enumerate(t) if x.text == "BEGIN")
        self.name = t[0].text
        self.header = self.src(0, begin + 1)
        pos = begin + 1
        while t[pos].text in ("EXPORTS", "IMPORTS"):
            while t[pos].text != ";":
                pos += 1
            pos += 1
        end = max(k for k, x in enumerate(t) if x.text == "END")
        marks = [k for k in range(pos, end) if t[k].kind == "assign"]
        starts = []
        for k in marks:
            if t[k - 1].text in BUILTIN:
                starts.append((k - 2, k, "value"))
            else:
                starts.append((k - 1, k, "type"))
        if starts and starts[0][0] != pos:
            self.fail(pos, "unexpected text before the first assignment")
        for n, (a, k, kind) in enumerate(starts):
            b = starts[n + 1][0] if n + 1 < len(starts) else end
            name = t[a].text
            if kind == "value":
                if not name[0].islower():
                    self.fail(a, "value name expected")
                self.values[name] = self.src(a + 1, b)
            else:
                if not name[0].isupper():
                    self.fail(a, "type name expected")
                node, p = self.parse_type(k + 1, b)
                if p != b:
                    self.fail(p, "trailing text after the type")
                if name in self.types:
                    self.fail(a, "duplicate type")
                self.types[name] = node
            self.order.append((kind, name))

    def parse_type(self, pos, end):
        t = self.toks
        kw = t[pos].text
        if kw in ("SEQUENCE", "SET", "CHOICE") and t[pos + 1].text == "{":
            items, p = self.parse_items(pos + 2, end)
            if p < end and t[p].text not in STOP:
                self.fail(p, "constraint after a constructed type is not supported")
            return {"kind": "CHOICE" if kw == "CHOICE" else "SEQ", "kw": kw, "items": items}, p
        if kw in ("SEQUENCE", "SET"):
            depth = 0
            p = pos + 1
            while not (depth == 0 and t[p].text == "OF"):
                if t[p].text in ("(", "{"):
                    depth += 1
                elif t[p].text in (")", "}"):
                    depth -= 1
                p += 1
                if p >= end:
                    self.fail(pos, "OF expected")
            elem, p2 = self.parse_type(p + 1, end)
            return {"kind": "OF", "head": self.src(pos, p + 1), "elem": elem}, p2
        depth = 0
        p = pos
        while p < end:
            x = t[p].text
            if depth == 0 and x in STOP:
                break
            if x in ("(", "{"):
                depth += 1
            elif x in (")", "}"):
                depth -= 1
            p += 1
        if p == pos:
            self.fail(pos, "type expected")
        return {"kind": "RAW", "text": self.src(pos, p)}, p

    def parse_items(self, pos, end):
        t = self.toks
        items = []
        while True:
            if pos >= end:
                self.fail(end - 1, "'}' expected")
            x = t[pos].text
            if x == "}":
                return items, pos + 1
            if x == ",":
                pos += 1
            elif x == "...":
                items.append({"ext": True})
                pos += 1
            elif x == "[[":
                comps = []
                pos += 1
                if t[pos + 1].text == ":":
                    self.fail(pos, "version number in an addition group is not supported")
                while t[pos].text != "]]":
                    if t[pos].text == ",":
                        pos += 1
                        continue
                    c, pos = self.parse_comp(pos, end)
                    comps.append(c)
                items.append({"group": comps})
                pos += 1
            else:
                c, pos = self.parse_comp(pos, end)
                items.append(c)

    def parse_comp(self, pos, end):
        t = self.toks
        if t[pos].kind != "ident" or not t[pos].text[0].islower():
            self.fail(pos, "component name expected")
        name = t[pos].text
        node, pos = self.parse_type(pos + 1, end)
        opt = None
        if t[pos].text == "OPTIONAL":
            opt = "OPTIONAL"
            pos += 1
        elif t[pos].text == "DEFAULT":
            depth = 0
            p = pos + 1
            while not (depth == 0 and t[p].text in (",", "}", "]]")):
                if t[p].text in ("(", "{"):
                    depth += 1
                elif t[p].text in (")", "}"):
                    depth -= 1
                p += 1
            opt = self.src(pos, p)
            pos = p
        return {"name": name, "type": node, "opt": opt}, pos


IDENT = re.compile(r"[A-Za-z](?:-?[A-Za-z0-9])*")


def idents(node):
    """Every identifier a type mentions, nested types included."""
    if node["kind"] == "RAW":
        return IDENT.findall(node["text"])
    if node["kind"] == "OF":
        return IDENT.findall(node["head"]) + idents(node["elem"])
    out = []
    for c in comps_of(node):
        out += idents(c["type"])
        if c["opt"] and c["opt"] != "OPTIONAL":
            out += IDENT.findall(c["opt"])
    return out


def comps_of(node):
    for it in node["items"]:
        if "group" in it:
            for c in it["group"]:
                yield c
        elif "name" in it:
            yield it


def primary_ref(node):
    """Name of the type a component refers to, through SEQUENCE OF."""
    while node["kind"] == "OF":
        node = node["elem"]
    if node["kind"] == "RAW":
        m = IDENT.match(node["text"])
        return m.group() if m else None
    return None


class Rules:
    def __init__(self, path):
        self.module = None
        self.roots = []
        self.stub = "Unsupported"
        self.drop = []
        self.drop_type = []
        self.keep = []
        self.keep_type = []
        with open(path, encoding="utf-8") as f:
            for n, line in enumerate(f, 1):
                line = line.split("#", 1)[0].strip()
                if not line:
                    continue
                key, _, val = line.partition(" ")
                val = val.strip()
                if key == "module":
                    self.module = val
                elif key == "root":
                    self.roots.append(val)
                elif key == "stub":
                    self.stub = val
                elif key in ("drop", "drop-type", "keep", "keep-type"):
                    getattr(self, key.replace("-", "_")).append(re.compile(val))
                else:
                    raise SubsetError("%s:%d: unknown rule '%s'" % (path, n, key))
        self.hits = collections.Counter()

    def match(self, regs, s):
        for r in regs:
            if r.search(s):
                self.hits[r.pattern] += 1
                return True
        return False

    def type_dropped(self, name):
        return name is not None and not self.match(self.keep_type, name) and self.match(self.drop_type, name)

    def comp_dropped(self, path, comp):
        if self.match(self.keep, path):
            return False
        return self.match(self.drop, path) or self.type_dropped(primary_ref(comp["type"]))


class Subset:
    def __init__(self, modules, rules):
        self.rules = rules
        self.types = collections.OrderedDict()
        self.values = collections.OrderedDict()
        self.order = []
        for m in modules:
            if "AUTOMATIC TAGS" not in m.header:
                raise SubsetError("%s: only AUTOMATIC TAGS modules are supported" % m.path)
            for kind, name in m.order:
                table, src = (self.types, m.types) if kind == "type" else (self.values, m.values)
                if name in table:
                    raise SubsetError("%s: '%s' is defined in more than one module" % (m.path, name))
                table[name] = src[name]
                self.order.append((kind, name))
        self.removed = []
        self.stubs = []
        self.errors = []
        self.type_errors = []
        for name, node in self.types.items():
            self.prune(node, name)
        self.reach()
        # a rule that cannot be applied only matters in a type that is kept
        self.errors += [e for e in self.type_errors if e.split(".")[0].split(":")[0] in self.kept]

    def prune(self, node, path):
        if node["kind"] == "OF":
            self.prune(node["elem"], path)
            return
        if node["kind"] == "RAW":
            return
        items = node["items"]
        for c in comps_of(node):
            c["drop"] = self.rules.comp_dropped(path + "." + c["name"], c)
        ext = [k for k, it in enumerate(items) if "ext" in it]
        if len(ext) > 1:
            self.type_errors.append("%s: more than one extension marker" % path)
        if ext:
            while len(items) > ext[0] + 1:
                last = items[-1]
                group = last.get("group", [last])
                if not all(c["drop"] for c in group):
                    break
                self.removed.append((path, [c["name"] for c in group], node["kind"]))
                items.pop()
        in_ext = False
        for it in items:
            if "ext" in it:
                in_ext = True
                continue
            for c in it.get("group", [it]):
                cpath = path + "." + c["name"]
                if not c["drop"]:
                    self.prune(c["type"], cpath)
                    continue
                if node["kind"] == "SEQ" and c["opt"] != "OPTIONAL":
                    self.type_errors.append("%s: a mandatory component cannot be dropped" % cpath)
                    continue
                where = "alternative" if node["kind"] == "CHOICE" else "component"
                where = ("group " if "group" in it else "extension " if in_ext else "root ") + where
                self.stubs.append((cpath, primary_ref(c["type"]) or "(inline type)", where))
                c["type"] = {"kind": "RAW", "text": self.rules.stub}

    def reach(self):
        self.kept = set()
        self.kept_values = set()
        via = {}
        queue = collections.deque()
        for r in self.rules.roots:
            if r not in self.types:
                self.errors.append("root '%s' is not defined" % r)
            else:
                queue.append(r)
        while queue:
            name = queue.popleft()
            if name in self.kept:
                continue
            self.kept.add(name)
            for i in idents(self.types[name]):
                if i in self.types:
                    if i not in self.kept and i not in via:
                        via[i] = name
                    queue.append(i)
                elif i in self.values:
                    self.kept_values.add(i)
        self.uses_stub = bool(self.stubs) and any(p.split(".")[0] in self.kept for p, _, _ in self.stubs)
        for name in sorted(self.kept):
            if any(r.search(name) for r in self.rules.drop_type) and not any(
                r.search(name) for r in self.rules.keep_type
            ):
                self.errors.append(
                    "type '%s' matches a drop-type rule but is still used by '%s'" % (name, via.get(name, "a root"))
                )

    def emit_type(self, node, indent):
        if node["kind"] == "RAW":
            return node["text"]
        if node["kind"] == "OF":
            return node["head"] + " " + self.emit_type(node["elem"], indent)
        pad = " " * (indent + 4)
        lines = []
        for it in node["items"]:
            if "ext" in it:
                lines.append(pad + "...")
            elif "group" in it:
                inner = ",\n".join(pad + self.emit_comp(c, indent + 4) for c in it["group"])
                lines.append(pad + "[[\n" + inner + "\n" + pad + "]]")
            else:
                lines.append(pad + self.emit_comp(it, indent + 4))
        return node["kw"] + " {\n" + ",\n".join(lines) + "\n" + " " * indent + "}"

    def emit_comp(self, c, indent):
        s = c["name"] + " " + self.emit_type(c["type"], indent)
        return s + (" " + c["opt"] if c["opt"] else "")

    def emit(self, name, banner):
        out = ["-- " + line for line in banner]
        out += ["", "%s DEFINITIONS AUTOMATIC TAGS ::= BEGIN" % name, ""]
        for kind, n in self.order:
            if kind == "type" and n in self.kept:
                out += ["%s ::= %s" % (n, self.emit_type(self.types[n], 0)), ""]
            elif kind == "value" and n in self.kept_values:
                out += ["%s %s" % (n, self.values[n]), ""]
        if self.uses_stub:
            out += ["%s ::= NULL" % self.rules.stub, ""]
        out += ["END", ""]
        return "\n".join(out)

    def report(self):
        kept_stubs = [s for s in self.stubs if s[0].split(".")[0] in self.kept]
        kept_removed = [r for r in self.removed if r[0].split(".")[0] in self.kept]
        out = [
            "types: %d kept of %d" % (len(self.kept), len(self.types)),
            "values: %d kept of %d" % (len(self.kept_values), len(self.values)),
            "extension additions removed from kept types: %d components in %d types"
            % (sum(len(n) for _, n, _ in kept_removed), len(set(p for p, _, _ in kept_removed))),
            "placeholders in kept types: %d" % len(kept_stubs),
            "",
            "Placeholders (a message carrying one must be rejected):",
        ]
        out += ["  %-70s %-22s was %s" % (p, w, t) for p, t, w in kept_stubs]
        out += ["", "Extension additions removed (skipped on decode, or decode failure for a CHOICE):"]
        by_type = collections.OrderedDict()
        for p, names, kind in kept_removed:
            by_type.setdefault((p, kind), []).insert(0, names)
        for (p, kind), groups in by_type.items():
            out.append("  %s%s:" % (p, " (CHOICE)" if kind == "CHOICE" else ""))
            for g in groups:
                out.append("      " + ", ".join(g))
        unused = [
            r.pattern
            for regs in (self.rules.drop, self.rules.drop_type, self.rules.keep, self.rules.keep_type)
            for r in regs
            if not self.rules.hits[r.pattern]
        ]
        out += ["", "Rules that matched nothing: " + (", ".join(unused) if unused else "none"), ""]
        return "\n".join(out)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--rules", required=True)
    ap.add_argument("--out", required=True, help="output ASN.1 file")
    ap.add_argument("--report", help="report file")
    ap.add_argument("--kept", help="file to receive the kept type names")
    ap.add_argument("--banner", action="append", default=[], help="comment line for the output header")
    ap.add_argument("--all-roots", action="store_true", help="keep every type (round-trip check)")
    ap.add_argument("inputs", nargs="+")
    a = ap.parse_args()
    try:
        rules = Rules(a.rules)
        modules = [Module(p) for p in a.inputs]
        if a.all_roots:
            rules.roots = [n for m in modules for n in m.types]
        sub = Subset(modules, rules)
        if sub.errors:
            raise SubsetError("\n".join(sub.errors))
    except SubsetError as e:
        sys.stderr.write(str(e) + "\n")
        return 1
    name = rules.module or modules[0].name
    with open(a.out, "w", encoding="utf-8") as f:
        f.write(sub.emit(name, a.banner))
    rep = sub.report()
    if a.report:
        with open(a.report, "w", encoding="utf-8") as f:
            f.write(rep)
    if a.kept:
        with open(a.kept, "w", encoding="utf-8") as f:
            f.write("".join(n + "\n" for kind, n in sub.order if kind == "type" and n in sub.kept))
    sys.stdout.write(rep.split("\n\n")[0] + "\n")
    return 0


if __name__ == "__main__":
    sys.exit(main())
