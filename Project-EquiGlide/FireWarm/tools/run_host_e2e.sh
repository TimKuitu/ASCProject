#!/usr/bin/env bash
# 固件 ↔ SmartCar Studio Host 的 SUTP 字节级闭环测试。
# 用固件真实源码（不含 HAL 胶水）与 Host 真实的 FrameStream / HandshakeSession /
# DeviceRuntime 对接，验证 HELLO→ACK→Descriptor→DATA→Host 建模全链路。
#
# 用法：
#   SMARTCR_HOME="/path/to/smartcar" bash tools/run_host_e2e.sh
# 未设置 SMARTCR_HOME 时使用下方默认路径（本机开发用）。
set -euo pipefail

here="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
host_home="${SMARTCR_HOME:-D:/Lenovo/Documents/01_Code/04_AIproject/SmartCar Studio/01_source-code/develop-worktree/smartcar}"
out_dir="${here}/build/pc"
obj_dir="${out_dir}/obj"

if [ ! -d "${host_home}/sutp" ]; then
    echo "找不到 Host 源码：${host_home}/sutp" >&2
    echo "请设置 SMARTCR_HOME 指向 smartcar 仓库根目录。" >&2
    exit 1
fi

mkdir -p "${obj_dir}"

fw_sources=(
    "${here}/Core/Src/sutp/sutp_crc.c"
    "${here}/Core/Src/sutp/sutp_frame.c"
    "${here}/Core/Src/sutp/sutp_descriptor.c"
    "${here}/Core/Src/sutp/sutp_uart.c"
    "${here}/Core/Src/sutp/sutp_telemetry.c"
    "${here}/Core/Src/sutp/sutp_device.c"
)
host_sources=(
    "${host_home}/sutp/codec.cpp"
    "${host_home}/sutp/descriptor.cpp"
    "${host_home}/sutp/device_model.cpp"
    "${host_home}/sutp/device_runtime.cpp"
    "${host_home}/sutp/handshake.cpp"
    "${host_home}/sutp/json.cpp"
    "${host_home}/sutp/sample_bridge.cpp"
)

objects=()
for src in "${fw_sources[@]}"; do
    obj="${obj_dir}/$(basename "${src%.c}").o"
    gcc -std=c11 -Wall -Wextra -O2 -I"${here}/Core/Inc" -c "${src}" -o "${obj}"
    objects+=("${obj}")
done

g++ -std=c++20 -Wall -Wextra -O2 \
    -I"${here}/Core/Inc" -I"${host_home}" \
    -o "${out_dir}/sutp_host_e2e.exe" \
    "${here}/tests/sutp_host_e2e.cpp" "${objects[@]}" "${host_sources[@]}"

"${out_dir}/sutp_host_e2e.exe"