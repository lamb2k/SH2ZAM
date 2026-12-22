#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-2.0-or-later
# Copyright (c) 2026 SH2ZAM Contributors.
# cell4z-fast bridge (cell4z-fast-1) for the executed-instruction model. The
# library object must hold the hand-written row loop and call no libc function.
# Phases and environment: saturn/benchmarks/ci/suites.sh and ci/lib.sh.
source "$(dirname "$0")/../ci/lib.sh"
case "${1:?usage: ci.sh phases|build|model}" in
  phases) echo build model ;;
  build)
    sh2z_bridge saturn/benchmarks/cell4z-fast-model/bridge.c build/sh2/cell4z-fast-bridge.o
    "$SH2Z_OBJDUMP" -dr build/sh2/sh2zam_cell4z_fast.o > sh2-cell4z-fast-disassembly.txt
    "$SH2Z_NM" -u build/sh2/sh2zam_cell4z_fast.o | tee sh2-cell4z-fast-undefined.txt
    sh2z_require_no_mem_calls sh2-cell4z-fast-undefined.txt
    sh2z_require_per_symbol_sections saturn/src/sh2zam_cell4z_fast.c
    grep -q "<_sh2zi_cell4z_fast_rows>:" sh2-cell4z-fast-disassembly.txt
    grep -q "<_sh2z_cell4z_fast_decode>:" sh2-cell4z-fast-disassembly.txt
    sh2z_model_elf build/sh2/cell4z-fast-bridge.o build/sh2/cell4z-fast-model.elf
    ;;
  model)
    sh2z_model_env
    bash saturn/benchmarks/cell4z-fast-model/run.sh \
      build/sh2/cell4z-fast-model.elf \
      build/sh2-model/cell4z-fast-results.json
    ;;
  *) echo "ci.sh: unknown phase $1" >&2; exit 2 ;;
esac
