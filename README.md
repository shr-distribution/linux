# kernel-5.10 Kernel Source Notes (5.10.246)

---

## 1. Overview

These notes are written for the kernel source tree `kernel-5.10_new/kernel-5.10`. Its kernel version is `5.10.246-android12-5.10`, based on Google AOSP Generic Kernel (GKI), branch `android12-5.10`, with vendor customization by MediaTek Inc.; its build entry points, configuration layering, and toolchain selection all follow AOSP GKI's `build.config.*` system.

**Build-feasibility conclusion**: this source tree contains all configuration fragments (`gki_defconfig` + `mgk_64_k510_defconfig` + `entry_level.config`) and the MTK platform drivers/Kconfig symbols, so it **is capable of building the kernel proper independently of MTK proprietary deliverables**; the only item that must be supplied externally is the clang toolchain (see ¡ì6.1). The build procedure and one-click script are in ¡ì8.

---

## 2. Attribution and product mapping

| Item | Value | Source |
|---|---|---|
| Project/product name (external) | MindOne D01 | ¡ª |
| AOSP product name | `krn_mgk_64_entry_level_k510` | `mgk_64_entry_level_k510/krn_mgk_64_entry_level_k510.mk` |
| `PRODUCT_DEVICE` | `mgk_64_entry_level_k510` | same as above |
| Kernel release-package identifier | `kernel-5.10` | `mgk_64_entry_level_k510/relpkg.txt` |
| Target platform | MediaTek MT6855 | `CONFIG_MTK_DCM_MT6855`, `CONFIG_MTK_COMBO_CHIP_CONSYS_6855` in `mgk_64_k510_defconfig` |
| Vendor | MediaTek Inc. | `kenv.mk`, `Android.mk` copyright headers; `build.config.mtk.*`; `scripts/gen_build_config.py` |
| OS version directory | kernel-5.10 | `LINUX_KERNEL_VERSION` in `KernelConfig.mk` |

Product feature switches in `KernelConfig.mk` (all set to yes): `MTK_BT_SUPPORT`, `MTK_COMBO_SUPPORT`, `MTK_FM_SUPPORT`, `MTK_GPS_SUPPORT`, `MTK_K64_SUPPORT`, `MTK_WLAN_SUPPORT`.

AOSP-side product files (in `mgk_64_entry_level_k510/`):

| File | Role |
|---|---|
| `AndroidProducts.mk` | Registers the product `krn_mgk_64_entry_level_k510.mk` |
| `krn_mgk_64_entry_level_k510.mk` | Product definition; declares `KERNEL_DEFCONFIG=mgk_64_k510_defconfig`, `KERNEL_DEFCONFIG_OVERLAYS=entry_level.config` |
| `KernelConfig.mk` | Kernel version and MTK feature switches |
| `device.mk` / `device-kernel.mk` | Inherits `device/mediatek/vendor/common/device-kernel.mk`; adds `msync2_dms.ko`, `msync2_frd.ko` |
| `BoardConfig.mk` / `BoardConfig-kernel.mk` | Inherits `device/mediatek/vendor/common/BoardConfig-kernel.mk`; recovery partition config |
| `relpkg.txt` | Registers the kernel release package `kernel-5.10` |

The `device/mediatek/*` referenced by these files is not included in this package (see ¡ì9).

---

## 3. Upstream baseline

Based on the source tree `kernel-5.10_new/kernel-5.10`:

- Full version string: `5.10.246-android12-5.10` (`Makefile`, lines 2¨C6)
- GKI branch: `android12-5.10`; KMI generation: `9` (`build.config.common`, lines 1¨C2)
- GKI baseline configuration: `arch/arm64/configs/gki_defconfig` (702 lines); `build.config.gki` (3 lines); `build.config.gki.aarch64` (54 lines)

Key baseline items (`gki_defconfig`):

```makefile
CONFIG_LTO_CLANG_FULL=y     # line 97
CONFIG_CFI_CLANG=y          # line 98
CONFIG_MODVERSIONS=y        # line 101
CONFIG_COMPAT=y             # line 59
CONFIG_DEBUG_INFO=y         # line 671
CONFIG_MEMFD_ASHMEM_SHIM=y
```

---

## 4. Vendor (MediaTek) modifications

| Category | File/directory | Description |
|---|---|---|
| Project defconfig fragment | `arch/arm64/configs/mgk_64_k510_defconfig` (658 lines) | MTK platform/driver config fragment |
| Project overlay | `kernel/configs/entry_level.config` (20 lines) | Entry-level overrides (TrustKernel/TEE, etc.) |
| Other defconfig variants | `mgk_64_kasan_k510_defconfig`, `mgk_64_khwasan_k510_defconfig`, `mgk_64_fpga_k510_defconfig`, `tb8786p1_64_k510_defconfig`, `tb8786p1_64_k510_wifi_defconfig` | Debug / FPGA / other platform variants |
| Build config | `build.config.mtk.aarch64` (25 lines), `build.config.mtk.arm`, `build.config.mtk.aarch64.kasan/.ubsan/.gcc`, `build.config.mtk.check_gki` | MTK build variants; `build.config.mtk.aarch64.gcc` is an **empty file** |
| Build script | `scripts/gen_build_config.py` | Generates `build.config` (with `DEFCONFIG`/`PRE_DEFCONFIG_CMDS`/`EXT_MODULES`) |
| Build entry | `Android.mk`, `kenv.mk` (`Copyright (C) 2019 MediaTek Inc.`) | AOSP-side integration and artifact path definitions |
| Out-of-tree module list | `kernel/configs/ext_modules.list` (4 lines) | Points to `../vendor/mediatek/kernel_modules/*` |
| KMI symbol list | `android/abi_gki_aarch64_mtk` | MTK platform KMI allowlist (`KMI_SYMBOL_LIST` of `build.config.mtk.aarch64`) |
| MTK drivers | `drivers/soc/mediatek/`, `drivers/media/platform/mtk-*/`, `drivers/misc/mediatek/` (imgsensor, etc.), `arch/arm64/boot/dts/mediatek/` | Platform drivers and device trees |
| AOSP-side product files | `mgk_64_entry_level_k510/*.mk` | See ¡ì2 |

Key values of `build.config.mtk.aarch64`:

```makefile
ARCH=arm64
CROSS_COMPILE=aarch64-linux-gnu-
CROSS_COMPILE_COMPAT=arm-linux-gnueabi-
LLVM=1
LLVM_IAS=1
KERNEL_DIR=kernel-5.10
FILES="vmlinux"
ABI_OUT_TAG="mtk"
KMI_SYMBOL_LIST=android/abi_gki_aarch64_mtk
GKI_MODULES_LIST=android/gki_aarch64_modules
ABI_DEFINITION=android/abi_gki_aarch64.xml
SKIP_CP_KERNEL_HDR=1
```

The `android/` directory also contains KMI symbol lists named after various vendors (asus / honor / lenovo / moto / oplus / qcom / rockchip / sunmi / transsion / unisoc / vivo / xiaomi / zebra / exynos / galaxy, etc.); **these are shipped with the Google AOSP common repository** and do not mean this tree contains those vendors' code. This product actually uses `abi_gki_aarch64_mtk` among them.

**Modification boundary**: vendor customization is layered on the GKI baseline as "defconfig fragments + overlay + build.config variants + MTK drivers + a few build scripts", **without rewriting the GKI baseline itself** (the enforced KMI items in `gki_defconfig` and `build.config.gki*` remain intact).

---

## 5. Build configuration (defconfig): three-stage layering

This project does **not** build with a single standalone defconfig; it uses the same three-stage layering as AOSP GKI:

```
gki_defconfig (GKI baseline, complete)
   ¡ý overlay
mgk_64_k510_defconfig (MTK project fragment, incremental only)
   ¡ý overlay
entry_level.config (entry-level overrides, overrides same-named items)
```

Priority: **fragments later in the list override earlier ones.**

AOSP-side declaration source, `mgk_64_entry_level_k510/krn_mgk_64_entry_level_k510.mk`:

```makefile
KERNEL_DEFCONFIG ?= mgk_64_k510_defconfig
KERNEL_DEFCONFIG_OVERLAYS := entry_level.config
```

`scripts/gen_build_config.py` generates the following from it (GKI project branch, around line 98):

```
build_config = 'build.config.mtk.aarch64'
DEFCONFIG="gki_defconfig <OUT_DIR>/mgk_64_k510.config entry_level.config"
PRE_DEFCONFIG_CMDS="cp -p ${KERNEL_DIR}/arch/arm64/configs/mgk_64_k510_defconfig ${OUT_DIR}/mgk_64_k510.config"
```

Equivalent manual form (no file copy needed):

```bash
make O=out ARCH=arm64 LLVM=1 LLVM_IAS=1 gki_defconfig
scripts/kconfig/merge_config.sh -m -O out out/.config \
    arch/arm64/configs/mgk_64_k510_defconfig \
    kernel/configs/entry_level.config
make O=out ARCH=arm64 LLVM=1 LLVM_IAS=1 olddefconfig
```

Key items in the project fragment (excerpt):

| Config item | Role |
|---|---|
| `CONFIG_BUILD_CONFIG_FILE="build.config.mtk.aarch64"` | Declares the build.config in use |
| `CONFIG_ARCH_MEDIATEK=y` | MTK platform master switch |
| `CONFIG_ABI_MONITOR=y` | ABI/KMI monitoring (consumed only by the `build_abi.sh` flow) |
| `CONFIG_MTK_DCM_MT6855=m` | MT6855 DCM |
| `CONFIG_MTK_COMBO_CHIP_CONSYS_6855=y` | MT6855 connectivity subsystem |
| `CONFIG_DRM_PANEL_CH13721C=m` | Panel driver |
| `CONFIG_CUSTOM_KERNEL_IMGSENSOR="imx766g_mipi_raw imx766_mipi_raw imx766gm_mipi_raw imx766gs_mipi_raw"` | imgsensor list |
| `CONFIG_EXT_MODULES="../vendor/mediatek/kernel_modules/..."` | Out-of-tree module path (not included in this package; see ¡ì9) |

---

## 6. Toolchain

### 6.1 Official matching toolchain

`build.config.common`, line 7:

```makefile
CLANG_PREBUILT_BIN=prebuilts-master/clang/host/linux-x86/clang-r416183b/bin
```

| Item | Value |
|---|---|
| Compiler | **Android clang r416183b** |
| Path nature | A path relative to the AOSP build tree root `ROOT_DIR` (`${ROOT_DIR}/${CLANG_PREBUILT_BIN}`); it is a **directory**, not an executable |
| Linker | `ld.lld` (in the same `bin/`) |
| Target triple | Derived from `CROSS_COMPILE` / `CROSS_COMPILE_COMPAT`, not a standalone config item |

### 6.2 Build variables

| Variable | Value | Basis |
|---|---|---|
| `ARCH` | `arm64` | `build.config.aarch64` |
| `LLVM` | `1` | `build.config.common`, `build.config.mtk.aarch64` |
| `LLVM_IAS` | `1` (clang integrated assembler) | `build.config.aarch64`, `build.config.mtk.aarch64` |
| `CROSS_COMPILE` | `aarch64-linux-gnu-` | `build.config.mtk.aarch64` |
| `CROSS_COMPILE_COMPAT` | `arm-linux-gnueabi-` | `build.config.mtk.aarch64` (because of `CONFIG_COMPAT=y`) |
| `KCFLAGS` | `-D__ANDROID_COMMON_KERNEL__` | `build.config.common` |
| `KERNEL_DIR` | `kernel-5.10` | `build.config.mtk.aarch64` |
| `DEPMOD` / `DTC` | `depmod` / `dtc` | `build.config.common` |

### 6.3 Why clang is mandatory

`gki_defconfig` enables `CONFIG_LTO_CLANG_FULL=y` and `CONFIG_CFI_CLANG=y`: the former requires clang's LTO backend, the latter requires `ld.lld`. **GCC cannot build this configuration.** `build.config.mtk.aarch64.gcc` is an empty file and is not a valid substitute.

### 6.4 Host dependencies

```bash
sudo apt install -y git make bc flex bison libssl-dev libelf-dev \
    python3 python3-pip cpio rsync lz4 zip unzip kmod \
    device-tree-compiler curl wget build-essential
```

---

## 7. Build artifacts

`build.config.aarch64` declares `MAKE_GOALS="Image modules"`; `build.config.gki.aarch64` appends `Image.lz4`.

| Artifact | Path (under `OUT_DIR`) | Produced by which target |
|---|---|---|
| `vmlinux` | `vmlinux` | dependency of `Image` |
| `Image` | `arch/arm64/boot/Image` | `Image` |
| `Image.gz` | `arch/arm64/boot/Image.gz` | `Image.gz` |
| `Image.lz4` | `arch/arm64/boot/Image.lz4` | `Image.lz4` |
| `System.map` | `System.map` | alongside `vmlinux` |
| `vmlinux.symvers` | `vmlinux.symvers` | `CONFIG_MODVERSIONS=y` |
| `modules.builtin` / `.modinfo` | same as the left | `modules` |
| In-tree `.ko` | each driver directory | `modules` |
| MTK `.dtb` | `arch/arm64/boot/dts/mediatek/` | `dtbs` |

---

## 8. Build procedure

### 8.1 Toolchain preparation

The official matching compiler is clang-r416183b (see ¡ì6.1). This package does not ship `prebuilts/`, so you must obtain it yourself, place it in any directory, and verify:

```bash
export PATH=/opt/android-clang/clang-r416183b/bin:$PATH
clang --version
ld.lld --version
```

### 8.2 Configuration layering and build

The commands below are equivalent to the AOSP-side `gen_build_config.py` + `build/build.sh` flow:

```bash
cd kernel-5.10_new/kernel-5.10

export ARCH=arm64
export LLVM=1
export LLVM_IAS=1
export CROSS_COMPILE=aarch64-linux-gnu-
export CROSS_COMPILE_COMPAT=arm-linux-gnueabi-
export KCFLAGS="-D__ANDROID_COMMON_KERNEL__"

make O=out ARCH=arm64 LLVM=1 LLVM_IAS=1 gki_defconfig
scripts/kconfig/merge_config.sh -m -O out out/.config \
    arch/arm64/configs/mgk_64_k510_defconfig \
    kernel/configs/entry_level.config
make O=out ARCH=arm64 LLVM=1 LLVM_IAS=1 olddefconfig
make O=out ARCH=arm64 LLVM=1 LLVM_IAS=1 \
     CROSS_COMPILE=aarch64-linux-gnu- \
     CROSS_COMPILE_COMPAT=arm-linux-gnueabi- \
     KCFLAGS="-D__ANDROID_COMMON_KERNEL__" \
     -j$(nproc) Image Image.gz modules dtbs
```

### 8.3 One-click script

The package root ships `build_kernel.sh` and `build_kernel_New.sh` (the latter has English output and a memory-threshold check):

```bash
CLANG_DIR=/opt/android-clang/clang-r416183b ./build_kernel_New.sh --clean
```

| Variable/argument | Role |
|---|---|
| `CLANG_DIR` | clang-r416183b root directory |
| `KERNEL_SRC` | Kernel source root (auto-detected by default) |
| `OUT` | Output directory, defaults to `out` |
| `JOBS` | Concurrency |
| `MAKE_GOALS` | Build targets, default `Image Image.gz modules dtbs` |
| `--clean` | Delete `out/` first, then build |

`build_kernel_New.sh` checks physical memory before building: **if it is below 32 GB, it reports that the configuration is too low and stops** (because the final `vmlinux` link with `CONFIG_LTO_CLANG_FULL=y` is a single-point memory spike).

### 8.4 Memory and disk requirements

- Physical memory ¡Ý 32 GB is comfortable (below that, pair with swap or use the threshold/concurrency limits in `build_kernel_New.sh`)
- Free disk ¡Ý 40 GB (`out/` contains DWARF debug info)
- Disk and memory figures are empirical; the actual build-verification results prevail (see ¡ì10)

---

## 9. Parts not included in this package and required externally

| Missing item | Original use | Impact |
|---|---|---|
| `build/` (the AOSP `kernel/build` repo) | Provides `build.sh` / `build_abi.sh` | Cannot use the official wrapper scripts; plain `make` works directly |
| `prebuilts/` (clang-r416183b) | Toolchain | Must be provided separately |
| `build/build-tools/` | AOSP build tool wrapper scripts | Replaced by host `apt` tools |
| `vendor/mediatek/kernel_modules/*` | `CONFIG_EXT_MODULES` out-of-tree modules | Out-of-tree `.ko` cannot be produced |
| `vendor/aosp_gki/*` | GKI compliance comparison baseline for `build.config.mtk.check_gki` | Cannot run `gki_checker.py` |
| `device/mediatek/*` | `device-kernel.mk`, `BoardConfig-kernel.mk`, `build_dtbimage.mk`, `build_dtboimage.mk` | Cannot produce `dtb.img` / `dtbo.img` / `boot.img` (the `mgk_64_entry_level_k510/*.mk` in this package `include` them) |

---

## 10. Open items (left blank)

| # | Item | Current state |
|---|---|---|
| 1 | External name **MindOne D01** | Provided by the requester; a source-tree search for `mindone` returns **no hits**, so it is not an in-source identifier. **Left blank: naming correspondence to be confirmed by the deliverer** |
| 2 | Internal MTK BSP baseline identifier (e.g., `alps-mp-*`) | A tree search for `alps-mp` / `MTK_BUILD` / `MTK_KERNEL_VERSION` yields **no relevant hits**. **Left blank: to be provided by the deliverer** |
| 3 | End-to-end build-verification results | This note provides only the **method and basis**; a complete end-to-end build verification has not yet been completed. **Left blank: verification record to be added** |

---

## 11. Independent verification methods

Run these from the kernel source root (`kernel-5.10_new/kernel-5.10`):

```bash
# Version
sed -n '1,6p' Makefile

# GKI branch, KMI generation, toolchain
cat build.config.common
cat build.config.mtk.aarch64
cat build.config.aarch64

# Config fragment and overlay
cat arch/arm64/configs/mgk_64_k510_defconfig
cat kernel/configs/entry_level.config
cat kernel/configs/ext_modules.list

# Product declaration
cat ../mgk_64_entry_level_k510/krn_mgk_64_entry_level_k510.mk

# Confirm there is no MindOne identifier
grep -ri 'mindone' . | head
```

---

## 12. Key file index

| File | Location | Role |
|---|---|---|
| `Makefile` | source root | Version definition (5.10.246-android12-5.10) |
| `build.config.common` | source root | GKI branch, KMI generation, clang version, global KCFLAGS |
| `build.config.gki` | source root | GKI baseline defconfig declaration |
| `build.config.gki.aarch64` | source root | GKI aarch64 parameters, enforced KMI checks, `Image.lz4` |
| `build.config.aarch64` | source root | arm64 target, artifact list, `MAKE_GOALS` |
| `build.config.mtk.aarch64` | source root | MTK product build parameters (actually used by this project) |
| `build.config.mtk.check_gki` | source root | MTK GKI compliance check command |
| `arch/arm64/configs/gki_defconfig` | source root | GKI baseline config (702 lines) |
| `arch/arm64/configs/mgk_64_k510_defconfig` | source root | MTK project config fragment (658 lines) |
| `kernel/configs/entry_level.config` | source root | entry-level overlay (20 lines) |
| `kernel/configs/ext_modules.list` | source root | out-of-tree module list (4 lines) |
| `android/abi_gki_aarch64_mtk` | source root | MTK KMI symbol list |
| `scripts/gen_build_config.py` | source root | generates `build.config`, implements config layering |
| `scripts/kconfig/merge_config.sh` | source root | config fragment merging |
| `Android.mk` / `kenv.mk` | source root | MTK AOSP build entry and artifact paths |
| `krn_mgk_64_entry_level_k510.mk` | `mgk_64_entry_level_k510/` | product definition and defconfig declaration |
| `KernelConfig.mk` | `mgk_64_entry_level_k510/` | kernel version and MTK feature switches |
| `AndroidProducts.mk` / `device.mk` / `device-kernel.mk` / `BoardConfig*.mk` | `mgk_64_entry_level_k510/` | AOSP-side product/board configuration |
| `relpkg.txt` | `mgk_64_entry_level_k510/` | kernel release-package identifier (kernel-5.10) |
| `build_kernel.sh` / `build_kernel_New.sh` | package root | one-click build scripts |
