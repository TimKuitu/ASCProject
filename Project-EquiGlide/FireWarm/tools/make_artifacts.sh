#!/usr/bin/env bash
# 生成 Release 固件产物（ELF/BIN/HEX）并刷新 SHA-256 清单。
# 产物写在固件目录外的 docs/artifacts（Project-EquiGlide/docs/artifacts）。
# 用法：bash tools/make_artifacts.sh
set -euo pipefail

here="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "${here}"
docs_dir="${here}/../docs"
artifact_dir="${docs_dir}/artifacts"

# 必须用 ARM 工具链自带的 objcopy/size，PATH 里的 MinGW 版本不认识 ELF32-ARM。
tool="${ARM_TOOLCHAIN_PREFIX:-arm-none-eabi-}"
objcopy_bin="${tool}objcopy"
size_bin="${tool}size"
command -v "${objcopy_bin}" >/dev/null || {
    echo "找不到 ${objcopy_bin}，请把 STM32CubeCLT 的 GNU-tools-for-STM32/bin 加入 PATH" >&2
    exit 1
}

cmake --preset Release >/dev/null
cmake --build --preset Release

mkdir -p "${artifact_dir}"
elf="build/Release/FireWarm.elf"
cp "${elf}" "${artifact_dir}/FireWarm-Release.elf"
"${objcopy_bin}" -O binary "${elf}" "${artifact_dir}/FireWarm-Release.bin"
"${objcopy_bin}" -O ihex "${elf}" "${artifact_dir}/FireWarm-Release.hex"

( cd "${artifact_dir}" && sha256sum ./*.bin ./*.hex ./*.elf | sed 's|\*\./|*|' > sha256.txt )
cat "${artifact_dir}/sha256.txt"

"${size_bin}" "${elf}"
