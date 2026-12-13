<!-- prettier-ignore-start -->
[comment]: # (
SPDX-License-Identifier: GPL-3.0-or-later
)

[comment]: # (
SPDX-FileCopyrightText: 2026 Carles Fernandez-Prades <cfernandez(at)cttc.es>
)
<!-- prettier-ignore-end -->

# ULP and LPP codecs

The C code in `../asn-lpp`, `../asn-ulp2` and `../asn-runtime` is generated. Do
not edit it: change the rules here and generate it again.

| Directory     | Content                                                    |
| ------------- | ---------------------------------------------------------- |
| `asn-lpp`     | A-GNSS subset of LPP, 3GPP TS 37.355 V18.4.0               |
| `asn-ulp2`    | SET-initiated subset of ULP, OMA-TS-ULP-V2_0_6-20200804-A  |
| `asn-runtime` | asn1c runtime files that those two codecs need (UPER only) |

The ASN.1 modules are not stored in this repository. They are extracted from the
two specifications, which are free to download:

- `37355-i40.zip` from the 3GPP archive of the 37.355 series.
- `OMA-TS-ULP-V2_0_6-20200804-A.pdf` from the OMA SUPL 2.0.6 release.

## How to generate the code

Tools: `python3`, `pdftotext` (poppler), `clang-format` and asn1c built from
<https://github.com/mouse07410/asn1c> at commit
`940dd5fa9f3917913fd487b13dfddfacd0ded06e`, with no patches.

```
./extract.sh 37355-i40.zip OMA-TS-ULP-V2_0_6-20200804-A.pdf modules
./generate.sh <asn1c install prefix> modules out
```

`extract.sh` writes the ASN.1 modules and checks them against the checksums of
the ones the code in the tree was generated from. `generate.sh` cuts the
subsets, runs asn1c and prepares the result. Then replace `../asn-lpp`,
`../asn-ulp2`, `../asn-runtime` and `../asn_sources.cmake` by the ones in `out`.

The code in those three directories is kept as generated. It is formatted with
clang-format by `generate.sh`, and it is left out of the clang-tidy job of the
CI workflow: do not apply clang-tidy fixes to it. Some of them rename the
feature-test macros of the runtime, and all of them only reach the codecs that
are compiled.

## Files

| File                      | Purpose                                                                |
| ------------------------- | ---------------------------------------------------------------------- |
| `extract_3gpp_asn1.py`    | Takes the ASN.1 out of a 3GPP specification in Word format             |
| `extract_oma_ulp_asn1.py` | Takes the ASN.1 out of the text of the OMA ULP specification           |
| `asn1_subset.py`          | Cuts a module down to what a rules file keeps                          |
| `lpp-agnss.rules`         | What is kept of LPP                                                    |
| `ulp-set-initiated.rules` | What is kept of ULP                                                    |
| `asn1c_postprocess.py`    | Licence tags, lint fixes, include fences and the source list for CMake |

## What the subsets leave out

A component that is cut becomes a placeholder of type `LPP-Unsupported` or
`ULP-Unsupported`. A received message is accepted only if it decodes, every
octet is consumed, the ASN.1 constraints hold and no placeholder is present.
Extension additions that are cut are skipped by the decoder, as an older
receiver would do.
