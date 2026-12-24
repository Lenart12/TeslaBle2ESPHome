#!/bin/bash
# Usage: qemu.sh esp32|esp32c3 [seconds]   Runs the self-test in Espressif's QEMU. Compile qemu.yaml first.
# QEMU is the folder that holds qemu-system-xtensa's and qemu-system-riscv32's packages from Espressif.
cd "$(dirname "$0")" || exit 1
Q=${QEMU:?set it to that folder}
case $1 in
  esp32) bin=$Q/xtensa/qemu/bin/qemu-system-xtensa timer=timer.esp32.timg ;;
  esp32c3) bin=$Q/riscv32/qemu/bin/qemu-system-riscv32 timer=timer.esp32c3.timg ;;
  *) echo "esp32 or esp32c3?" >&2; exit 2 ;;
esac
flash=$(mktemp); log=$(mktemp); trap 'rm -f "$flash" "$log"' EXIT
cp "${ESPHOME_DATA_DIR:-.esphome}/build/tesla-test-$1/build/firmware.factory.bin" "$flash" || exit 1
truncate -s 4M "$flash"
LD_LIBRARY_PATH=$Q/lib timeout "${2:-40}" "$bin" -nographic -no-reboot -nic none -machine "$1" \
  -drive file="$flash",if=mtd,format=raw -global driver=$timer,property=wdt_disable,value=true </dev/null | tee "$log"
# The last report counts, and nothing may have crashed
tail -n 40 "$log" | grep "SELFTEST" | tail -n 1 | grep -q "SELFTEST PASS" && ! grep -q "SELFTEST FAIL\|Guru\|abort()" "$log"
