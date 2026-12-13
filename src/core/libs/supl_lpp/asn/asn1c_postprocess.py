#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 Carles Fernandez-Prades <cfernandez(at)cttc.es>
# SPDX-License-Identifier: GPL-3.0-or-later
"""Prepare the output of asn1c for the GNSS-SDR tree.

Usage: asn1c_postprocess.py <lpp dir> <ulp dir> <runtime dir> <output dir>

Writes <output dir>/asn-lpp, asn-ulp2, asn-runtime and asn_sources.cmake:

* the makefile fragment and asn_constant.h, which nothing includes, are left
  out;
* asn_config.h, which holds the switches the runtime is built with, goes to
  the runtime directory, where the runtime sources look for it first;
* every file gets its licence tag. Runtime files keep their copyright notice;
  generated files and the runtime files without one get the notice of the
  asn1c LICENSE file;
* tabs are expanded and trailing white space removed;
* what cpplint reports in the headers is fixed: blank lines before a closing
  brace, "//" inside or run into a comment, and the offsetof() fallback of
  asn_system.h, which gets a NOLINT mark;
* groups of #include lines are fenced from clang-format, which would sort
  them: the runtime headers depend on their order.

The C code itself is not changed. Formatting is left to clang-format.
"""
import os
import re
import sys

# Tags written to the generated files, not those of this script
# REUSE-IgnoreStart
LICENSE = "SPDX-License-Identifier: BSD-2-Clause"
NOTICE = "SPDX-FileCopyrightText: (c) 2003-2017 Lev Walkin <vlm@lionet.info> and contributors. All rights reserved."
# REUSE-IgnoreEnd
LEFT_OUT = ("Makefile.am.libasncodec", "asn_constant.h")


def lint_clean(line):
    """Returns the line without the comment forms cpplint objects to."""
    line = line.replace("; // (Use -fall-defs-global to expose) */", "; (Use -fall-defs-global to expose) */")
    line = re.sub(r"^/{3,}(?=\S)", "// ", line)
    if line.startswith("#define offsetof(s, m)"):
        line += "  // NOLINT(runtime/casting)"
    return line


def fenced(lines):
    """Returns the lines with every group of #include lines kept from clang-format."""
    out = []
    i = 0
    while i < len(lines):
        if not lines[i].startswith("#include"):
            out.append(lines[i])
            i += 1
            continue
        last = i
        j = i + 1
        while j < len(lines) and (lines[j].startswith("#include") or not lines[j]):
            if lines[j]:
                last = j
            j += 1
        group = lines[i : last + 1]
        if last > i:
            group = ["/* clang-format off */"] + group + ["/* clang-format on */"]
        out.extend(group)
        i = last + 1
    return out


def tagged(text, name):
    """Returns the text with licence information in its first comment."""
    lines = [lint_clean(line.expandtabs(8).rstrip()) for line in text.split("\n")]
    lines = [line for i, line in enumerate(lines) if line or not lines[i + 1 : i + 2] or not lines[i + 1].lstrip().startswith("}")]
    head = lines[0]
    if head.startswith("/*") and "*/" not in head:
        end = next(i for i, line in enumerate(lines) if "*/" in line)
        if any("Copyright" in line for line in lines[: end + 1]):
            lines.insert(1, " * " + LICENSE)
        else:
            lines[1:1] = [" * " + NOTICE, " * " + LICENSE]
    else:
        lines[0:0] = ["/*", " * " + NOTICE, " * " + LICENSE, " */", ""]
    if "SPDX-License-Identifier" not in "\n".join(lines[:8]):
        sys.exit("no licence tag written to " + name)
    lines = fenced(lines)
    return "\n".join(lines).rstrip("\n") + "\n"


def main():
    if len(sys.argv) != 5:
        sys.exit(__doc__)
    lpp, ulp, runtime, out = sys.argv[1:]
    config = None
    seen = {}
    lists = {}
    for src, dst in ((runtime, "asn-runtime"), (lpp, "asn-lpp"), (ulp, "asn-ulp2")):
        os.makedirs(os.path.join(out, dst))
        names = []
        for name in sorted(os.listdir(src)):
            if name in LEFT_OUT or not name.endswith((".c", ".h")):
                continue
            text = open(os.path.join(src, name), encoding="utf-8").read()
            if name == "asn_config.h":
                if config is not None and config != text:
                    sys.exit("asn_config.h differs between the two codecs")
                config = text
                continue
            if name in seen:
                sys.exit("%s is in %s and in %s" % (name, seen[name], dst))
            seen[name] = dst
            open(os.path.join(out, dst, name), "w", encoding="utf-8").write(tagged(text, name))
            names.append(name)
        lists[dst] = names
    if config is None:
        sys.exit("asn_config.h not found")
    open(os.path.join(out, "asn-runtime", "asn_config.h"), "w", encoding="utf-8").write(tagged(config, "asn_config.h"))
    lists["asn-runtime"] = sorted(lists["asn-runtime"] + ["asn_config.h"])

    with open(os.path.join(out, "asn_sources.cmake"), "w", encoding="utf-8") as f:
        f.write("# GNSS-SDR is a Global Navigation Satellite System software-defined receiver.\n")
        f.write("# This file is part of GNSS-SDR.\n#\n")
        # REUSE-IgnoreStart
        f.write("# SPDX-FileCopyrightText: 2026 C. Fernandez-Prades cfernandez(at)cttc.es\n")
        f.write("# SPDX-License-Identifier: BSD-3-Clause\n\n")
        # REUSE-IgnoreEnd
        f.write("# Written by asn/generate.sh. Do not edit.\n")
        for dst, var in (("asn-runtime", "RUNTIME"), ("asn-lpp", "LPP"), ("asn-ulp2", "ULP2")):
            for ext, kind in ((".c", "SOURCES"), (".h", "HEADERS")):
                f.write("\nset(SUPL_LPP_ASN_%s_%s\n" % (var, kind))
                for name in lists[dst]:
                    if name.endswith(ext):
                        f.write("    %s/%s\n" % (dst, name))
                f.write(")\n")
    for dst in ("asn-runtime", "asn-lpp", "asn-ulp2"):
        print("%s: %d files" % (dst, len(lists[dst])))


if __name__ == "__main__":
    main()
