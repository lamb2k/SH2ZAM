#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-2.0-or-later
# Copyright (c) 2026 SH2ZAM Contributors.
# rbg-plane bridge (rbg-plane-1) for the executed-instruction model. The
# library object must call no libc function.
# Phases and environment: saturn/benchmarks/ci/suites.sh and ci/lib.sh.
source "$(dirname "$0")/../ci/lib.sh"
case "${1:?usage: ci.sh phases|build|model}" in
  phases) echo build model ;;
  build)
    sh2z_bridge saturn/benchmarks/rbg-plane-model/bridge.c build/sh2/rbg-plane-bridge.o
    "$SH2Z_OBJDUMP" -dr build/sh2/sh2zam_rbg_plane.o > sh2-rbg-plane-disassembly.txt
    "$SH2Z_NM" -u build/sh2/sh2zam_rbg_plane.o | tee sh2-rbg-plane-undefined.txt
    sh2z_require_no_mem_calls sh2-rbg-plane-undefined.txt
    sh2z_require_per_symbol_sections saturn/src/sh2zam_rbg_plane.c
    grep -q "<_sh2z_rbg_plane>:" sh2-rbg-plane-disassembly.txt
    grep -q "<_sh2z_rbg_window_divu>:" sh2-rbg-plane-disassembly.txt
    sh2z_model_elf build/sh2/rbg-plane-bridge.o build/sh2/rbg-plane-model.elf
    ;;
  model)
    sh2z_model_env
    bash saturn/benchmarks/rbg-plane-model/run.sh \
      build/sh2/rbg-plane-model.elf \
      build/sh2-model/rbg-plane-results.json
    ;;
  *) echo "ci.sh: unknown phase $1" >&2; exit 2 ;;
esac
