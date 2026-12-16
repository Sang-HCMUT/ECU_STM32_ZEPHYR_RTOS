#!/usr/bin/env bash
# Builds the Zephyr ztest suites for qemu_cortex_m3 and runs them in QEMU
# on this machine (no board needed):
#   tests/zephyr/ecu_can  - CAN layer on Zephyr's software CAN loopback
#   tests/zephyr/drivers  - wheel encoder on an emulated GPIO, H-bridge on
#                           the FFF fake PWM
#
# Needs west, the Zephyr SDK (ZEPHYR_SDK_INSTALL_DIR), cmake + ninja on PATH
# and qemu-system-arm on PATH or in QEMU_BIN_PATH.
set -u
cd "$(dirname "$0")/.."
REPO="$(pwd)"
TOPDIR="$(cd .. && pwd)"   # west workspace (ecu_stm32 is the manifest repo)
QEMU="${QEMU_BIN_PATH:+$QEMU_BIN_PATH/}qemu-system-arm"
SUITES="ecu_can drivers"
status=0

# CONFIG_QEMU_ICOUNT_SHIFT of a build (qemu_cortex_m3 sets 6)
icount_shift() {
    sed -n 's/^CONFIG_QEMU_ICOUNT_SHIFT=//p' "$1/zephyr/.config"
}

for suite in $SUITES; do
    build="$REPO/build/qemu_$suite"
    echo "=== $suite: build (qemu_cortex_m3) ==="
    if ! (cd "$TOPDIR" && west build -p auto -b qemu_cortex_m3 -d "$build" \
            "$REPO/tests/zephyr/$suite" > "$build.log" 2>&1); then
        echo "[FAIL] build, see $build.log"
        status=1
        continue
    fi

    echo "=== $suite: run ==="
    # Same flags as `west build -t run`: with -icount the guest clock counts
    # instructions (CONFIG_QEMU_ICOUNT_SHIFT), so timing results do not
    # depend on how busy the PC is.
    out="$(timeout 120 "$QEMU" -cpu cortex-m3 -machine lm3s6965evb -nographic \
            -vga none -net none -icount "shift=$(icount_shift "$build"),align=off,sleep=off" \
            -rtc clock=vm -kernel "$build/zephyr/zephyr.elf" < /dev/null 2>&1 | tr -d '\r')"
    echo "$out" | grep -E "Assertion failed|^ (PASS|FAIL|SKIP) - |^SUITE "
    if echo "$out" | grep -q "PROJECT EXECUTION SUCCESSFUL"; then
        echo "[PASS] $suite"
    else
        echo "[FAIL] $suite"
        status=1
    fi
done

exit $status
