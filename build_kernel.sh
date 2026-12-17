#!/usr/bin/env bash
# ===============================================================================
# build_kernel.sh -- Option 1: build the open-source kernel standalone (no MTK proprietary bits)
#
# Artifacts: vmlinux / Image / Image.gz / System.map / modules.builtin / in-tree .ko / mediatek dtb
# Not done : out-of-tree modules (CONFIG_EXT_MODULES), ABI monitoring (build_abi.sh),
#            dtb.img / dtbo.img / boot.img, GKI compliance check -- these need MTK / AOSP private inputs
#
# Usage:
#   ./build_kernel.sh                            # normal build
#   ./build_kernel.sh --clean                    # remove out/ first, then rebuild
#   CLANG_DIR=/opt/android-clang/clang-r416183b ./build_kernel.sh
#
# Overridable environment variables:
#   CLANG_DIR           clang-r416183b root (must contain bin/clang and bin/ld.lld)
#   KERNEL_SRC          kernel source root (contains Makefile and arch/arm64/configs/gki_defconfig)
#   OUT                 output directory, default out (relative to the kernel source root)
#   JOBS                parallelism, default nproc
#   MAKE_GOALS          build targets, default "Image Image.gz modules dtbs"
#   SKIP_DEPS_CHECK=1   skip the host dependency check
#
# Prerequisite: Linux x86_64 or WSL2 + Ubuntu; source must live on a Linux filesystem (not /mnt/c); RAM >= 32 GB
# ===============================================================================

set -euo pipefail

# ------------------------------- Tunables -------------------------------
CLANG_DIR="${CLANG_DIR:-/opt/android-clang/clang-r416183b}"
OUT="${OUT:-out}"
JOBS="${JOBS:-$( (command -v nproc >/dev/null 2>&1 && nproc) || echo 4 )}"
MAKE_GOALS="${MAKE_GOALS:-Image Image.gz modules dtbs}"

# Project fragment and overlay (from krn_mgk_64_entry_level_k510.mk:
#   KERNEL_DEFCONFIG=mgk_64_k510_defconfig / KERNEL_DEFCONFIG_OVERLAYS=entry_level.config)
PROJECT_DEFCONFIG="${PROJECT_DEFCONFIG:-arch/arm64/configs/mgk_64_k510_defconfig}"
OVERLAY="${OVERLAY:-kernel/configs/entry_level.config}"

# ------------------------------- Helpers -------------------------------
usage() { sed -n '2,22p' "$0"; }

step() { printf '\n\033[1;34m===== %s =====\033[0m\n' "$*"; }
die()  { printf '\033[1;31mERROR: %s\033[0m\n' "$*" >&2; exit 1; }

# ------------------------------- Argument parsing -------------------------------
DO_CLEAN=0
for arg in "$@"; do
  case "$arg" in
    --clean) DO_CLEAN=1 ;;
    -h|--help) usage; exit 0 ;;
    *) die "Unknown argument: $arg (available: --clean / --help)" ;;
  esac
done

# --------------------------- Locate kernel source root ---------------------------
if [ -n "${KERNEL_SRC:-}" ]; then
  KERNEL_SRC="$(cd "${KERNEL_SRC}" && pwd)" || die "KERNEL_SRC directory does not exist: ${KERNEL_SRC}"
else
  SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
  KERNEL_SRC=""
  for d in "${SCRIPT_DIR}" "${SCRIPT_DIR}/kernel-5.10/kernel-5.10" "${SCRIPT_DIR}/kernel-5.10"; do
    if [ -f "${d}/Makefile" ] && [ -f "${d}/arch/arm64/configs/gki_defconfig" ]; then
      KERNEL_SRC="${d}"; break
    fi
  done
fi
[ -n "${KERNEL_SRC}" ] || die "Kernel source root not found (it must contain both Makefile and arch/arm64/configs/gki_defconfig).
      Specify it explicitly: KERNEL_SRC=/path/to/kernel-5.10/kernel-5.10 $0"
cd "${KERNEL_SRC}"
echo "Kernel source root : ${KERNEL_SRC}"

# ----------------------------- Toolchain and host checks -----------------------------
step "0/5 Check toolchain and host dependencies"

# Host memory gate: this config (CONFIG_LTO_CLANG_FULL=y) needs at least 32 GB of RAM.
if [ -r /proc/meminfo ]; then
  MEM_TOTAL_GB=$(awk '/^MemTotal:/{printf "%d", $2/1048576}' /proc/meminfo)
  echo "Host memory        : ${MEM_TOTAL_GB} GB"
  if [ "${MEM_TOTAL_GB}" -lt 32 ]; then
    die "Host memory is too low: detected ${MEM_TOTAL_GB} GB, but at least 32 GB is required.
      The baseline enables CONFIG_LTO_CLANG_FULL=y, whose final vmlinux link is a
      single-point memory spike; building on less than 32 GB would freeze the machine.
      Please use a host with >= 32 GB RAM and re-run this script."
  fi
fi

[ -x "${CLANG_DIR}/bin/clang" ] || die "clang not found at ${CLANG_DIR}/bin/clang.
      Download clang-r416183b (matching BRANCH=android12-5.10 / KMI_GENERATION=9),
      then re-run this script with CLANG_DIR=/actual/path."
export PATH="${CLANG_DIR}/bin:${PATH}"

if [ "${SKIP_DEPS_CHECK:-0}" != "1" ]; then
  MISSING=()
  check_dep() { command -v "$1" >/dev/null 2>&1 || MISSING+=("$2"); }
  check_dep make    make
  check_dep bc      bc
  check_dep flex    flex
  check_dep bison   bison
  check_dep lz4     lz4
  check_dep dtc     device-tree-compiler
  check_dep python3 python3
  check_dep cpio    cpio
  check_dep ld.lld  "clang-r416183b (its bin/ should contain ld.lld)"
  if [ ${#MISSING[@]} -gt 0 ]; then
    echo "Missing host dependencies, please install them first:" >&2
    echo "  sudo apt install -y ${MISSING[*]}" >&2
    exit 1
  fi
fi
echo "clang      : $(clang --version | head -n 1)"
echo "ld.lld     : $(ld.lld --version | head -n 1)"

# ------------------------------- Environment -------------------------------
export ARCH=arm64
export LLVM=1
export LLVM_IAS=1
export CROSS_COMPILE=aarch64-linux-gnu-
export CROSS_COMPILE_COMPAT=arm-linux-gnueabi-
export KCFLAGS="-D__ANDROID_COMMON_KERNEL__"   # from build.config.common, required by GKI

MAKE_ARGS=(
  "O=${OUT}"
  "ARCH=${ARCH}"
  "LLVM=${LLVM}"
  "LLVM_IAS=${LLVM_IAS}"
  "CROSS_COMPILE=${CROSS_COMPILE}"
  "CROSS_COMPILE_COMPAT=${CROSS_COMPILE_COMPAT}"
)

[ -f "${PROJECT_DEFCONFIG}" ] || die "Project fragment not found: ${PROJECT_DEFCONFIG}"
[ -f "${OVERLAY}" ]          || die "overlay not found: ${OVERLAY}"

if [ "${DO_CLEAN}" = "1" ]; then
  step "Clean ${OUT}/"
  rm -rf "${OUT}"
  echo "Removed ${OUT}/"
fi

# ===============================================================================
# 1) Baseline config: gki_defconfig (the only complete baseline; mgk_64_k510_defconfig is just a fragment)
# ===============================================================================
step "1/5 Generate baseline config gki_defconfig"
make "${MAKE_ARGS[@]}" gki_defconfig

# ===============================================================================
# 2) Overlay the project fragment + overlay
#    Equivalent to what gen_build_config.py generates for a GKI project:
#      DEFCONFIG="gki_defconfig <out>/mgk_64_k510.config entry_level.config"
#    Fragments later in the list override earlier ones, so the overlay goes last
# ===============================================================================
step "2/5 Overlay project fragment and overlay"
scripts/kconfig/merge_config.sh -m -O "${OUT}" \
    "${OUT}/.config" \
    "${PROJECT_DEFCONFIG}" \
    "${OVERLAY}"

# ===============================================================================
# 3) Resolve dependencies and finalize .config
# ===============================================================================
step "3/5 Resolve dependencies with olddefconfig"
make "${MAKE_ARGS[@]}" olddefconfig

echo "Key config check:"
grep -E 'CONFIG_(CFI_CLANG|LTO_CLANG_FULL|ARCH_MEDIATEK|ABI_MONITOR|COMPAT)=' "${OUT}/.config" || true

# ===============================================================================
# 4) Build
# ===============================================================================
step "4/5 Build: ${MAKE_GOALS} (-j${JOBS})"
START_TS=$SECONDS
# shellcheck disable=SC2086
make "${MAKE_ARGS[@]}" -j"${JOBS}" ${MAKE_GOALS}
echo "Build time: $(( SECONDS - START_TS )) s"

# ===============================================================================
# 5) Artifact check
# ===============================================================================
step "5/5 Artifact list"
ARTIFACTS=(
  "${OUT}/vmlinux"
  "${OUT}/System.map"
  "${OUT}/vmlinux.symvers"
  "${OUT}/modules.builtin"
  "${OUT}/modules.builtin.modinfo"
  "${OUT}/arch/arm64/boot/Image"
  "${OUT}/arch/arm64/boot/Image.gz"
  "${OUT}/arch/arm64/boot/Image.lz4"
)
FAIL=0
for f in "${ARTIFACTS[@]}"; do
  if [ -e "${f}" ]; then
    printf '  [OK]   %-45s %s\n' "${f}" "$(du -h "${f}" | cut -f1)"
  else
    printf '  [MISS] %s\n' "${f}"
    case "${f}" in
      *Image.lz4) : ;;   # expected when Image.lz4 is not part of MAKE_GOALS
      *) FAIL=1 ;;
    esac
  fi
done

KO_COUNT=$(find "${OUT}" -name '*.ko' 2>/dev/null | wc -l)
DTB_COUNT=$(find "${OUT}/arch/arm64/boot/dts" -name '*.dtb' 2>/dev/null | wc -l)
echo "  In-tree module .ko count : ${KO_COUNT}"
echo "  Device-tree .dtb count   : ${DTB_COUNT}"

if [ "${FAIL}" = "0" ]; then
  printf '\n\033[1;32mOption 1 build succeeded: the open-source kernel builds standalone.\033[0m\n'
else
  printf '\n\033[1;31mBuild command finished, but some artifacts are missing; see the errors above.\033[0m\n' >&2
  exit 1
fi
