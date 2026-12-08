#!/bin/sh
# SPDX-License-Identifier: GPL-3.0-only
# Copyright (C) 2026 dspaudio
# Ported to the M-Vave SMK-37 by andrii.tsyhanok (ra5ta).
# Build MC-1 firmware and Sincoota .fwsc packages:
#   ./build.sh                 -> FM-1 (build/mc-1.app.bin, build/mc-1-EXPERIMENTAL.fwsc)
#   ./build.sh smk37           -> SMK-37 Pro (build/mc-1-smk37.fwsc)
#   ./build.sh smk37 elite     -> SMK-37 Elite (build/mc-1-smk37-elite.fwsc)
#   ./build.sh smk37 mke       -> MKE-P37 (build/mc-1-smk37-mke.fwsc)
#   ./build.sh smk37 all       -> all three SMK-37 model packages
set -eu

CDPATH= cd -- "$(dirname -- "$0")"

export JIELI_TOOLCHAIN="${JIELI_TOOLCHAIN:-$HOME/.jieli/toolchain}"
export AC79_SDK="${AC79_SDK:-$HOME/fw-AC79_AIoT_SDK}"
PYTHON="${PYTHON:-$HOME/.venv-fw/bin/python3}"
if [ ! -x "$PYTHON" ]; then
    PYTHON=python3
fi

BOARD="${1:-${BOARD:-fm1}}"
MODEL="${2:-${MODEL:-pro}}"

if [ "$BOARD" = "smk37" ] && [ "$MODEL" = "all" ]; then
    for m in pro elite mke; do
        "$PYTHON" tools/build_package.py --board smk37 --model "$m"
    done
else
    "$PYTHON" tools/build_package.py --board "$BOARD" --model "$MODEL"
fi
