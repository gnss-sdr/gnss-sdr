#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 Carles Fernandez-Prades <cfernandez(at)cttc.es>
# SPDX-License-Identifier: GPL-3.0-or-later
"""Extract the ASN.1 modules of OMA-TS-ULP from the text of its PDF.

Input: the output of "pdftotext -layout -nopgbrk <pdf>". Each module, from its
"<name> DEFINITIONS AUTOMATIC TAGS ::=" line to its END, is written to
<output dir>/<name>.asn. Page headers and footers are dropped.

The page layout wraps long lines, which the text keeps as line breaks. Two
repairs are made, and each one is printed so that it can be reviewed:

* a line that follows a line ending in a comment and that is not ASN.1 is the
  rest of that comment: it gets its own "--";
* a line that ends in a name with a trailing hyphen (not valid ASN.1) is joined
  with the next line;
* a line that ends inside a character string is joined with the next line.

Usage: extract_oma_ulp_asn1.py <text file> <output dir> [first line of each file]
"""
import os
import re
import sys

HEAD = re.compile(r"^\s*([A-Za-z][A-Za-z0-9-]*) DEFINITIONS AUTOMATIC TAGS ::=\s*$")
FURNITURE = [
    re.compile(r"^\s*OMA-TS-ULP-\S+\s+Page \d+ \(\d+\)\s*$"),
    re.compile(r"Open Mobile Alliance"),
]


NAME = r"[A-Za-z][A-Za-z0-9-]*"
ASN1_LINE = re.compile(
    r"^\s*(?:--|\.\.\.|[{}\],;|]|\[\[|(?:END|BEGIN|IMPORTS|EXPORTS|FROM)\b"
    r"|" + NAME + r"\s*::="  # type assignment
    r"|[a-z][A-Za-z0-9-]*\s+[A-Z][A-Za-z0-9-]*\s*::="  # value assignment
    r"|[a-z][A-Za-z0-9-]*\s+(?:BIT STRING|OCTET STRING|SEQUENCE|CHOICE|ENUMERATED|INTEGER|BOOLEAN|NULL|IA5String|VisibleString|UTCTime)\b"
    r"|[a-z][A-Za-z0-9-]*\s+[A-Z][A-Za-z0-9-]*\s*(?:,|\(|\{|\}|--|$|OPTIONAL\b|DEFAULT\b)"  # component
    r"|[a-z][A-Za-z0-9-]*\s*\(\s*-?\d+\s*\)"  # enumeration item or named number
    r")"
)
ITEM = r"(?:" + NAME + r"|\.\.\.)(?:\s*\(\s*-?\d+\s*\))?"
LIST_LINE = re.compile(r"^\s*(?:" + ITEM + r"\s*,\s*)*" + ITEM + r"\s*[,;}]?\s*(?:--.*)?$")


def is_asn1(line):
    """A line that can stand as ASN.1 after a line that ends in a comment."""
    if ASN1_LINE.match(line):
        return True
    # A list of names needs a comma, a closing brace or a semicolon: a bare word is comment text.
    return bool(LIST_LINE.match(line)) and bool(re.search(r"[,;}]", line.split("--")[0]))


def open_comment(line):
    """True when the line ends inside a comment."""
    parts = line.split("--")
    return len(parts) > 1 and len(parts) % 2 == 0


def repair(name, body):
    out = []
    for line in body:
        prev = out[-1] if out else ""
        if prev and open_comment(prev) and line.strip() and not is_asn1(line):
            print("  %s: comment continued: %r" % (name, line.strip()[:90]))
            out.append("-- " + line.strip())
            continue
        if prev and not open_comment(prev) and prev.count('"') % 2 == 1 and line.strip():
            print("  %s: string joined: %r + %r" % (name, prev.strip()[-30:], line.strip()[:30]))
            out[-1] = prev + line.strip()
            continue
        if prev and not open_comment(prev) and re.search(r"[A-Za-z0-9]-$", prev) and line.strip():
            print("  %s: name joined: %r + %r" % (name, prev.strip()[-40:], line.strip()[:40]))
            out[-1] = prev + line.strip()
            continue
        out.append(line)
    return out


def main():
    lines = open(sys.argv[1], encoding="utf-8", errors="replace").read().split("\n")
    os.makedirs(sys.argv[2], exist_ok=True)
    banner = "-- " + sys.argv[3] + "\n\n" if len(sys.argv) > 3 else ""
    name, body, dropped, modules = None, [], 0, []
    for line in lines:
        m = HEAD.match(line)
        if m and name is None:
            name, body = m.group(1), []
        if name is None:
            continue
        if any(f.search(line) for f in FURNITURE):
            dropped += 1
            continue
        body.append(line.rstrip().replace("≤", "<="))
        if line.strip() == "END":
            indent = min(len(l) - len(l.lstrip()) for l in body if l.strip())
            body = repair(name, [l[indent:] for l in body])
            text = banner + "\n".join(body) + "\n"
            odd = sorted(set(c for c in text if ord(c) > 126 or (ord(c) < 32 and c != "\n")))
            open(os.path.join(sys.argv[2], name + ".asn"), "w", encoding="utf-8").write(text)
            modules.append(name)
            print("%-36s %4d lines%s" % (name, len(body), "; odd characters: " + ", ".join("U+%04X" % ord(c) for c in odd) if odd else ""))
            name = None
    print("modules: %d; page header and footer lines dropped: %d" % (len(modules), dropped))


main()
