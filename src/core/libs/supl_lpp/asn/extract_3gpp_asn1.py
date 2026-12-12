#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 Carles Fernandez-Prades <cfernandez(at)cttc.es>
# SPDX-License-Identifier: GPL-3.0-or-later
"""Extract the ASN.1 of a 3GPP specification from its Word file.

3GPP marks every ASN.1 fragment with the comment lines "-- ASN1START" and
"-- ASN1STOP". This writes the text between those markers, in document order,
one file per module: <output dir>/<module name>.asn.

Usage: extract_3gpp_asn1.py <spec.zip or spec.docx> <output dir> [first line of each file]

The input is read in memory and nothing is unpacked to disk. Text deleted
under change tracking is left out.
"""
import io
import os
import re
import sys
import zipfile
import xml.etree.ElementTree as ET

W = "{http://schemas.openxmlformats.org/wordprocessingml/2006/main}"
LIMIT = 200 * 1024 * 1024


def document_xml(path):
    z = zipfile.ZipFile(path)
    names = [i for i in z.infolist() if i.filename.lower().endswith(".docx")]
    if names:
        if len(names) != 1 or names[0].file_size > LIMIT:
            sys.exit("unexpected archive content")
        z = zipfile.ZipFile(io.BytesIO(z.read(names[0])))
    info = z.getinfo("word/document.xml")
    if info.file_size > LIMIT:
        sys.exit("document.xml too large")
    data = z.read(info)
    if b"<!DOCTYPE" in data or b"<!ENTITY" in data:
        sys.exit("document.xml declares a DTD or entities")
    return data


def paragraph_lines(p):
    """Text of one paragraph as a list of lines (a paragraph can hold line breaks)."""
    out = [""]

    def walk(e):
        for c in e:
            tag = c.tag
            if tag in (W + "del", W + "moveFrom", W + "pPr", W + "rPr"):
                continue
            if tag == W + "t":
                out[-1] += c.text or ""
            elif tag == W + "tab":
                out[-1] += "\t"
            elif tag in (W + "br", W + "cr"):
                out.append("")
            elif tag == W + "noBreakHyphen":
                out[-1] += "-"
            elif tag == W + "softHyphen":
                pass
            else:
                walk(c)

    walk(p)
    return out


def main():
    root = ET.fromstring(document_xml(sys.argv[1]))
    lines = []
    for p in root.iter(W + "p"):
        lines.extend(paragraph_lines(p))
    out = []
    inside = False
    blocks = 0
    notes = []
    for n, raw in enumerate(lines):
        line = raw.replace(" ", " ").rstrip()
        key = line.strip()
        if key == "-- ASN1START":
            if inside:
                notes.append("line %d: ASN1START inside a fragment" % n)
            inside = True
            blocks += 1
            continue
        if key == "-- ASN1STOP":
            if not inside:
                notes.append("line %d: ASN1STOP outside a fragment" % n)
            inside = False
            out.append("")
            continue
        if inside:
            out.append(line)
        elif "ASN1START" in key or "ASN1STOP" in key:
            notes.append("line %d: marker text outside a fragment: %r" % (n, key[:80]))
    if inside:
        notes.append("end of document inside a fragment")
    text = "\n".join(out) + "\n"
    bad = sorted(set(ch for ch in text if ord(ch) > 126 or (ord(ch) < 32 and ch not in "\n\t")))
    print("paragraph lines: %d; fragments: %d; ASN.1 lines: %d" % (len(lines), blocks, len(out)))
    # A module runs from its name, on the line before DEFINITIONS, to its END.
    os.makedirs(sys.argv[2], exist_ok=True)
    banner = "-- " + sys.argv[3] + "\n\n" if len(sys.argv) > 3 else ""
    start = None
    for n, line in enumerate(out):
        if line.strip().startswith("DEFINITIONS") and start is None:
            k = n - 1
            while not out[k].strip():
                k -= 1
            if not re.fullmatch(r"[A-Za-z][A-Za-z0-9-]*", out[k].strip()):
                sys.exit("no module name before line %d" % n)
            start = k
        elif line.strip() == "END" and start is not None:
            name = out[start].strip()
            body = "\n".join(out[start : n + 1]) + "\n"
            body = re.sub(r"\n{3,}", "\n\n", body).expandtabs(4)
            body = "\n".join(l.rstrip() for l in body.split("\n"))
            open(os.path.join(sys.argv[2], name + ".asn"), "w", encoding="utf-8").write(banner + body)
            print("module %s: %d lines" % (name, body.count("\n")))
            start = None
    if start is not None:
        notes.append("module without END")
    print("characters outside printable ASCII: %s" % (", ".join("U+%04X x%d" % (ord(c), text.count(c)) for c in bad) or "none"))
    for t in notes:
        print("note:", t)


main()
