#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-2.0-or-later
# Copyright (c) 2026 SH2ZAM Contributors.
# sprite-cache bridge (sprite-cache-2) for the executed-instruction model. The
# library object must call no libc function.
# Phases and environment: saturn/benchmarks/ci/suites.sh and ci/lib.sh.
source "$(dirname "$0")/../ci/lib.sh"
case "${1:?usage: ci.sh phases|build|model}" in
  phases) echo build model ;;
  build)
    sh2z_bridge saturn/benchmarks/sprite-cache-model/bridge.c build/sh2/sprite-cache-bridge.o
    "$SH2Z_OBJDUMP" -dr build/sh2/sh2zam_sprite_cache.o > sh2-sprite-cache-disassembly.txt
    "$SH2Z_NM" -u build/sh2/sh2zam_sprite_cache.o | tee sh2-sprite-cache-undefined.txt
    sh2z_require_no_mem_calls sh2-sprite-cache-undefined.txt
    sh2z_require_per_symbol_sections saturn/src/sh2zam_sprite_cache.c
    grep -q "<_sh2z_scache_get_at>:" sh2-sprite-cache-disassembly.txt
    grep -q "<_sh2z_scache_get_indexed>:" sh2-sprite-cache-disassembly.txt
    sh2z_model_elf build/sh2/sprite-cache-bridge.o build/sh2/sprite-cache-model.elf
    ;;
  model)
    sh2z_model_env
    bash saturn/benchmarks/sprite-cache-model/run.sh \
      build/sh2/sprite-cache-model.elf \
      build/sh2-model/sprite-cache-results.json
    ;;
  *) echo "ci.sh: unknown phase $1" >&2; exit 2 ;;
esac
