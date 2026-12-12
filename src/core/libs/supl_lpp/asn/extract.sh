#!/bin/bash
# Extracts the ASN.1 modules of LPP and ULP from the two specification files
# and checks them against the checksums of the modules the codec in this
# directory tree was generated from.
#
# Usage: extract.sh <37355-i40.zip> <OMA-TS-ULP-V2_0_6-20200804-A.pdf> <new output directory>
#
# Needs python3 and pdftotext (poppler). The two files are only read.
#
# SPDX-FileCopyrightText: 2026 Carles Fernandez-Prades <cfernandez(at)cttc.es>
# SPDX-License-Identifier: GPL-3.0-or-later

set -e
if [ $# -ne 3 ]; then
    sed -n '2,8p' "$0"
    exit 1
fi
HERE=$(cd "$(dirname "$0")" && pwd)
SPEC_3GPP=$1
SPEC_OMA=$2
OUT=$3

if command -v sha256sum > /dev/null; then
    SHA256="sha256sum"
else
    SHA256="shasum -a 256"
fi

mkdir "$OUT"
mkdir "$OUT/lpp" "$OUT/ulp"

check() {
    # check <expected> <file>
    actual=$($SHA256 "$2" | cut -d' ' -f1)
    if [ "$actual" != "$1" ]; then
        echo "checksum mismatch: $2"
        return 1
    fi
}

check ee1def56561ba17329237cd356ace8e981835b56e69f826a38c30fb056c614be "$SPEC_3GPP" ||
    echo "warning: not the 3GPP file this codec was generated from"
check 707875de51f586373519f9185e59b0ae52653ecc5290a573698c1a112cc3049a "$SPEC_OMA" ||
    echo "warning: not the OMA file this codec was generated from"

python3 -I "$HERE/extract_3gpp_asn1.py" "$SPEC_3GPP" "$OUT/lpp" \
    "Extracted from 37355-i40.docx, 3GPP TS 37.355 V18.4.0 (2024-12), by extract_3gpp_asn1.py"
pdftotext -layout -nopgbrk "$SPEC_OMA" "$OUT/ulp.txt"
python3 -I "$HERE/extract_oma_ulp_asn1.py" "$OUT/ulp.txt" "$OUT/ulp" \
    "Extracted from OMA-TS-ULP-V2_0_6-20200804-A.pdf, section 11, by extract_oma_ulp_asn1.py" > "$OUT/extract_oma.log"
echo "Layout repairs made in the OMA text are listed in $OUT/extract_oma.log"

failed=0
while read -r sum name; do
    check "$sum" "$OUT/$name" || failed=$((failed + 1))
done << EOF
f51dfdfe449ee641983d12dcce354dad74eba16ae0a5270007cb765064a04fab lpp/LPP-Broadcast-Definitions.asn
9716167245dcf67928a472e5b4de7b277212f0f687842958fbadc95e72bd6c07 lpp/LPP-PDU-Definitions.asn
5dc9101fc30cd72b724235d48ffdcc3090c7ba741ae95a46a59562a1359ff3f3 ulp/SUPL-AUTH-REQ.asn
e4224630d5e4e17a2ab9e67ce71415cc22301aeb8233137f41577a8b12048f47 ulp/SUPL-AUTH-RESP.asn
4934ad487dd69df3c685f532dd17b252a71ad53b96a19d8db389293cd503d355 ulp/SUPL-END.asn
d2514f634d8a5653cb8f17fefba54ee78b64ebe1df0a821c4ad6bc3de21de0d4 ulp/SUPL-INIT.asn
bf8572d9f086fa0ff2293826c0f999bca064ec79b0b6162052154705bccc0af6 ulp/SUPL-NOTIFY-RESPONSE.asn
1f3622b8e7ff0918776171eee7ef5bf5d6d19d1ebc9f72bc57661dd1bbfa0235 ulp/SUPL-NOTIFY.asn
89b2f4ad5c5a58e768fe97371df6800d00b13e1f9b9ca06ec1886c8a64d0a9f9 ulp/SUPL-POS-INIT.asn
5785f4a5347b77ce722e2b4989b5e95e9d49a1642ab37177b03095f312a752fa ulp/SUPL-POS.asn
60fc929c721c99a795bcbc7412eee579448d1434c66616c98600a603de511fd9 ulp/SUPL-REPORT.asn
3c49d61a0d6d98ede7c57e4f35b5213ff85ec268f3770ee0453737ae3bda8747 ulp/SUPL-RESPONSE.asn
65097ce34b943031db5088236272859eccd6bc5c44c04012ebc0e3954b6ad59d ulp/SUPL-SET-INIT.asn
c8dd2268a79240423ea5f9e5f1ee1565071dd52dbfa720f28338e7a4909a07d9 ulp/SUPL-START.asn
d54c50c5b5421b0f56bdd9cd1702cb2540425b56dcc9c3d315dab3d679d145d7 ulp/SUPL-TRIGGERED-RESPONSE.asn
923ff7cff0efb6f28338e5df924d764e042e823aef6e889e95f6a490167c1b5d ulp/SUPL-TRIGGERED-START.asn
0037e8b536f473e1d717abbedc2861848df753b5d8c38929eecb18d55f9faba7 ulp/SUPL-TRIGGERED-STOP.asn
e09fd6a5fa5b21420b89227ce6e2e65a0a1f88693438d20b3e52b624f936130d ulp/ULP-Components.asn
661460c4d1659c8e28a6b46cd1d2961ca15a6c3f11d8df0782b074abcac52b1d ulp/ULP-Version-2-message-extensions.asn
0cab1a2d390d746c5a69818728a7870d83699bbf7bc29512ff5b04f3d91ce6da ulp/ULP-Version-2-parameter-extensions.asn
84a6f76c5fcc602cb5b1d67ac22c104a64cb8f3280c7218b009a3089afaff964 ulp/ULP.asn
d6e94ae82e0f0217bf487aa02cbff96d5de728909bfcb994217e5ee22d5b30c9 ulp/Ver2-ULP-Components.asn
EOF
if [ "$failed" -ne 0 ]; then
    echo "$failed modules differ from the ones the codec was generated from"
    exit 1
fi
echo "22 modules extracted, all equal to the ones the codec was generated from"
