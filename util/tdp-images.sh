#!/usr/bin/env bash
# Build and flash the TDP 2027 control-board firmware variants (TDP_2027_EXPERIMENTS.md).
#
#   util/tdp-images.sh build              build all variants into build/tdp-images/<commit>/
#   util/tdp-images.sh flash <variant>    flash one variant from the newest build (probe attached)
#   util/tdp-images.sh list               show built images
#
# Variants (controls-simplify cargo features, see CONTROLS_TEST_PLAN.md):
#   shipped        the normal image
#   stage          feature stage-test: radio parameter 10 is the stage bypass mask
#                  (ENC_MODEL 1, ACCEL_FF 2, FRICTION_FF 4, ROT_COMP 8, XY_FB 16, W_FB 32,
#                  ANTI_JITTER 64, SLOPE_LIMIT 128); used for the bypass ablation
#   capture        feature hf-capture-stages: 1 kHz stage capture over RTT (probe attached)
#   stage-capture  both
#
# Each build goes through `make control-board--control` (motor/kicker images and the
# image hash are embedded as usual). Run inside `nix develop`. No boot banner: a stage
# build accepts radio parameter 10, the normal build rejects it ("Invalid parameter name").
# Never drive a match on anything but `shipped`; reflash it when you are done.
#
# Building without the A-Team Wi-Fi credentials: NO_ATEAM_WIFI_CREDENTIALS=true util/tdp-images.sh build

set -euo pipefail
cd "$(dirname "$0")/.."

CHIP=STM32H723ZGTx
OUT_ROOT=build/tdp-images
ELF=control-board/target/thumbv7em-none-eabihf/release/control

declare -A FEATURES=([shipped]="" [stage]="stage-test" [capture]="hf-capture-stages" [stage-capture]="stage-test,hf-capture-stages")
VARIANTS=(shipped stage capture stage-capture)

features_flag() {
    local feats="$1"
    if [[ "${NO_ATEAM_WIFI_CREDENTIALS:-}" == "true" ]]; then
        feats="${feats:+$feats,}no-private-credentials"
    fi
    [[ -n "$feats" ]] && echo "--features=$feats" || echo ""
}

cmd_build() {
    local commit dirty out
    commit=$(git rev-parse --short HEAD)
    dirty=$(git diff --quiet HEAD -- control-board controls software-communication motor-controller kicker-board || echo "-dirty")
    out="$OUT_ROOT/$commit$dirty"
    mkdir -p "$out"
    for v in "${VARIANTS[@]}"; do
        echo "=== building $v"
        make control-board--control additional_control_cargo_flags="$(features_flag "${FEATURES[$v]}")"
        cp "$ELF" "$out/control-$v.elf"
        cp "$ELF.bin" "$out/control-$v.bin"
    done
    {
        echo "commit: $(git rev-parse HEAD)$dirty"
        echo "built:  $(date -Is)"
        for v in "${VARIANTS[@]}"; do echo "$v: features='${FEATURES[$v]}' sha256=$(sha256sum "$out/control-$v.elf" | cut -c1-16)"; done
    } > "$out/MANIFEST.txt"
    ln -sfn "$(basename "$out")" "$OUT_ROOT/latest"
    cat "$out/MANIFEST.txt"
    echo "images in $out (also $OUT_ROOT/latest)"
}

cmd_flash() {
    local v="${1:-}"
    [[ -n "${FEATURES[$v]+x}" ]] || { echo "usage: $0 flash shipped|stage|capture|stage-capture" >&2; exit 2; }
    local elf="$OUT_ROOT/latest/control-$v.elf"
    [[ -f "$elf" ]] || { echo "$elf missing: run '$0 build' first" >&2; exit 1; }
    echo "flashing $elf"
    if [[ "$v" == *capture ]]; then
        # the capture is streamed over RTT: stay attached and keep the log
        echo "staying attached for the RTT capture; tee the output, e.g. '... | tee /tmp/rtt.log'"
        probe-rs run --preverify --chip "$CHIP" "$elf"
    else
        probe-rs download --chip "$CHIP" "$elf"
        probe-rs reset --chip "$CHIP"
        echo "flashed $v"
    fi
}

case "${1:-}" in
    build) cmd_build ;;
    flash) shift; cmd_flash "$@" ;;
    list) ls -l "$OUT_ROOT"/*/ 2>/dev/null || echo "no images yet" ;;
    *) sed -n '2,21p' "$0"; exit 2 ;;
esac
