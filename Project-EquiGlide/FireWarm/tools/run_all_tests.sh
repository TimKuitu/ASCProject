#!/usr/bin/env bash
# 一次性跑完 SUTP 相关全部 PC 侧测试，并把原始输出写进 ../docs/test-logs/。
# 用法：bash tools/run_all_tests.sh
set -uo pipefail

here="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "${here}"
log_dir="${here}/../docs/test-logs"

mkdir -p build/pc "${log_dir}"
failures=0

run() {
    local name="$1"
    shift
    echo "=== ${name} ==="
    if "$@" 2>&1 | tee "${log_dir}/${name}.log" | tail -20; then
        :
    fi
    if ! grep -qE "0 failures|all (checks )?passed|^PASS" "${log_dir}/${name}.log"; then
        echo ">>> ${name} 未通过"
        failures=$((failures + 1))
    fi
}

sutp_sources=(
    Core/Src/sutp/sutp_crc.c
    Core/Src/sutp/sutp_frame.c
    Core/Src/sutp/sutp_descriptor.c
    Core/Src/sutp/sutp_uart.c
    Core/Src/sutp/sutp_telemetry.c
    Core/Src/sutp/sutp_device.c
)

gcc -std=c11 -Wall -Wextra -O2 -ICore/Inc -o build/pc/sutp_selftest.exe \
    tests/sutp_selftest.c "${sutp_sources[@]}"
gcc -std=c11 -Wall -Wextra -O2 -ICore/Inc -o build/pc/sutp_stress.exe \
    tests/sutp_stress.c "${sutp_sources[@]}"

gcc -std=c11 -Wall -Wextra -O2 -ICore/Inc -o build/pc/speed_pid_selftest.exe \
    tests/speed_pid_selftest.c Core/Src/speed_pid.c -lm
gcc -std=c11 -Wall -Wextra -O2 -ICore/Inc -o build/pc/attitude_selftest.exe \
    tests/attitude_selftest.c Core/Src/attitude.c -lm

run sutp_selftest       ./build/pc/sutp_selftest.exe
run sutp_stress          ./build/pc/sutp_stress.exe 60
run speed_pid_selftest   ./build/pc/speed_pid_selftest.exe
run attitude_selftest    ./build/pc/attitude_selftest.exe

echo "=== host_e2e ==="
bash tools/run_host_e2e.sh 2>&1 | tee "${log_dir}/host_e2e.log" | tail -3
grep -q "0 failures" "${log_dir}/host_e2e.log" || failures=$((failures + 1))

echo
if [ "${failures}" -eq 0 ]; then
    echo "ALL TESTS PASSED"
    exit 0
fi
echo "${failures} 套测试未通过"
exit 1
