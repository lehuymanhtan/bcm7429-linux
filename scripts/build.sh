#!/usr/bin/env bash
set -euo pipefail

KERNEL_VERSION="${KERNEL_VERSION:-6.12.123}"
KERNEL_MAJOR="${KERNEL_VERSION%%.*}"
KERNEL_URL="https://cdn.kernel.org/pub/linux/kernel/v${KERNEL_MAJOR}.x/linux-${KERNEL_VERSION}.tar.xz"

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
WORK_DIR="${WORK_DIR:-$REPO_ROOT/build}"
OUT_DIR="${OUT_DIR:-$REPO_ROOT/out}"
TARBALL="${TARBALL:-$WORK_DIR/linux-${KERNEL_VERSION}.tar.xz}"
SRC_DIR="$WORK_DIR/linux-${KERNEL_VERSION}"
KBUILD_OUT="$WORK_DIR/kbuild-out"
JOBS="${JOBS:-$(nproc)}"

# Auto-detect MIPS32 cross-compiler if CROSS_COMPILE is not set
if [[ -z "${CROSS_COMPILE:-}" ]]; then
    if command -v mipsel-linux-gnu-gcc >/dev/null 2>&1; then
        CROSS_COMPILE="mipsel-linux-gnu-"
    elif command -v mipsel-linux-musl-gcc >/dev/null 2>&1; then
        CROSS_COMPILE="mipsel-linux-musl-"
    elif command -v mips-linux-gcc >/dev/null 2>&1; then
        CROSS_COMPILE="mips-linux-"
    else
        echo "ERROR: No MIPS cross-compiler found." >&2
        echo "Install kernel.org gcc-*-nolibc-mips-linux or set CROSS_COMPILE=<prefix>." >&2
        exit 1
    fi
fi

export ARCH=mips
export CROSS_COMPILE

echo "=== BCM7429 Mainline Linux ${KERNEL_VERSION} Build ==="
echo "  CROSS_COMPILE : ${CROSS_COMPILE}"
echo "  JOBS          : ${JOBS}"
echo "  WORK_DIR      : ${WORK_DIR}"
echo "  OUT_DIR       : ${OUT_DIR}"

mkdir -p "$WORK_DIR" "$OUT_DIR"

# 1. Fetch upstream Linux tarball if needed
if [[ ! -f "$TARBALL" ]]; then
    echo ">>> Downloading ${KERNEL_URL} ..."
    curl -fL --retry 3 -o "${TARBALL}.part" "$KERNEL_URL"
    mv "${TARBALL}.part" "$TARBALL"
fi

# 2. Extract clean source tree
if [[ ! -f "$SRC_DIR/.bcm7429-patched" ]]; then
    rm -rf "$SRC_DIR"
    echo ">>> Extracting $(basename "$TARBALL") ..."
    tar -xJf "$TARBALL" -C "$WORK_DIR"

    echo ">>> Applying patches ..."
    for p in "$REPO_ROOT"/patches/*.patch; do
        echo "    patch: $(basename "$p")"
        patch -d "$SRC_DIR" -p1 < "$p"
    done

    echo ">>> Copying overlay files ..."
    cp -a "$REPO_ROOT/overlay/." "$SRC_DIR/"

    # Optional local MAC override (never committed to git)
    if [[ -n "${ETH_MAC:-}" ]]; then
        MAC_BYTES="$(echo "$ETH_MAC" | tr '[:upper:]:' '[:lower:] ')"
        echo ">>> Injecting local ETH_MAC=[ $MAC_BYTES ] into bcm7429-stb.dts"
        sed -i "/^&enet0 {/,/^};/ s/status = \"okay\";/mac-address = [ ${MAC_BYTES} ];\n\tstatus = \"okay\";/" \
            "$SRC_DIR/arch/mips/boot/dts/brcm/bcm7429-stb.dts"
    fi

    touch "$SRC_DIR/.bcm7429-patched"
fi

# 3. Configure kernel from defconfig
mkdir -p "$KBUILD_OUT"
cp "$REPO_ROOT/configs/bcm7429_stb_defconfig" "$KBUILD_OUT/.config"
make -C "$SRC_DIR" O="$KBUILD_OUT" olddefconfig

echo ">>> Verifying critical BCM7429 config symbols ..."
REQUIRED_SYMBOLS=(
    CONFIG_BMIPS_GENERIC
    CONFIG_DT_BCM7429_STB
    CONFIG_BCMGENET
    CONFIG_BCM7XXX_PHY
    CONFIG_MMC_SDHCI_BRCMSTB
    CONFIG_AHCI_BRCM
    CONFIG_PHY_BRCM_SATA
    CONFIG_BCM7429_M2MC
    CONFIG_DRM_VC4_RENDER_ONLY
    CONFIG_DRM_VC4
    CONFIG_FB_BCM7429
    CONFIG_BCM7429_AVD_MEM
    CONFIG_VIDEO_BCM7429_AVD
    CONFIG_SND_BCM7429
    CONFIG_GPIO_BRCMSTB
    CONFIG_LEDS_GPIO
)
for sym in "${REQUIRED_SYMBOLS[@]}"; do
    if ! grep -q "^${sym}=y$" "$KBUILD_OUT/.config"; then
        echo "ERROR: Required symbol ${sym}=y is missing from .config!" >&2
        exit 1
    fi
done

# 4. Build DTB, vmlinux, and modules
echo ">>> Building dtbs, vmlinux, and modules (-j${JOBS}) ..."
make -C "$SRC_DIR" O="$KBUILD_OUT" -j"$JOBS" dtbs vmlinux modules

# 5. Strip & gzip ELF for Broadcom CFE (`boot -z -elf`)
echo ">>> Packaging CFE-bootable gzip ELF ..."
"${CROSS_COMPILE}strip" -s -o "$KBUILD_OUT/vmlinux.stripped" "$KBUILD_OUT/vmlinux"
gzip -9 -n -c "$KBUILD_OUT/vmlinux.stripped" > "$OUT_DIR/vmlinuz-${KERNEL_VERSION}-bcm7429.bin"
cp "$KBUILD_OUT/arch/mips/boot/dts/brcm/bcm7429-stb.dtb" "$OUT_DIR/"
cp "$KBUILD_OUT/.config" "$OUT_DIR/config-${KERNEL_VERSION}-bcm7429"

# 6. Install loadable modules & UAPI headers
MOD_STAGE="$WORK_DIR/modules-stage"
rm -rf "$MOD_STAGE"
make -C "$SRC_DIR" O="$KBUILD_OUT" INSTALL_MOD_PATH="$MOD_STAGE" INSTALL_MOD_STRIP=1 modules_install
tar -czf "$OUT_DIR/modules-${KERNEL_VERSION}-bcm7429.tar.gz" -C "$MOD_STAGE" lib

mkdir -p "$OUT_DIR/uapi"
cp "$SRC_DIR/drivers/video/fbdev/bcm7429_fb_uapi.h" "$OUT_DIR/uapi/"
cp "$SRC_DIR/drivers/misc/bcm7429_avd_uapi.h" "$OUT_DIR/uapi/"

# 7. Checksums & ELF verification
(
    cd "$OUT_DIR"
    sha256sum \
        "vmlinuz-${KERNEL_VERSION}-bcm7429.bin" \
        "bcm7429-stb.dtb" \
        "modules-${KERNEL_VERSION}-bcm7429.tar.gz" \
        "config-${KERNEL_VERSION}-bcm7429" \
        > SHA256SUMS
)

echo ">>> Build complete!"
ls -lh "$OUT_DIR"
cat "$OUT_DIR/SHA256SUMS"
"${CROSS_COMPILE}readelf" -h "$KBUILD_OUT/vmlinux.stripped" | grep -E "Class|Data|Machine|Entry point"
