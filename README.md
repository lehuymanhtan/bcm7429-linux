# bcm7429-linux

Mainline **Linux 6.12 LTS** port for **Broadcom BCM7429B0 / BCM7241B0** set-top boxes (dual-core **BMIPS5000** MIPS32r1 LE @ 1305 MHz, 1 GB RAM, 4 GB eMMC).

This repository uses a lightweight **overlay + patches** layout against official upstream Linux `6.12.x` tarballs, with automated builds via GitHub Actions.

## Hardware Support Status

| Subsystem | Driver / Implementation | Status |
| :--- | :--- | :--- |
| **CPU / SMP / IRQ** | `brcm,bmips5000`, `brcm,bcm7038-l1-intc`, `brcm,l2-intc` | Working (2 cores @ 1305 MHz) |
| **UART0..2** | `ns16550a` (`81 MHz`, `ttyS0` console @ `115200n8`) | Working |
| **4 GB eMMC & SDIO** | `brcm,bcm7425-sdhci` (`sdhci1` -> `mmcblk0`, `sdhci0` -> `mmcblk1`) | Working |
| **Ethernet** | `brcm,genet-v3` (`GENET0` + internal 40nm EPHY) | Working |
| **USB 2.0 (4x EHCI/OHCI)** | `generic-ehci` / `generic-ohci` + BMIPS bridge quirks | Working |
| **SATA3 AHCI** | `brcm,bcm7425-ahci` + `brcm,bcm7425-sata-phy` | Working |
| **HDMI Display (`fb0`)** | Open-source `bcm7429_fb` (BVN `GFD_0`/`CMP_0`/`RDC` + `VEC` + `HDMI_TX`, BMIPS5000 `CCA=7` write-combining, `720p60`/`1080p60`, native `YUYV`/`UYVY`, hardware `USCL`/`VSCL` upscaling, zero-copy `MFD_0` plane) | Working |
| **HDMI & Analog RCA Audio** | Open-source `snd-bcm7429` (`AUD_FMM` DMA -> `HDMI MAI` + `HIFIDAC0`, zero DSP firmware) | Working |
| **AVD0 Video Decoder (`v4l2m2m`)** | Open-source `bcm7429-avd` stateful V4L2 M2M multi-codec decoder (`/dev/video0`: `H.264`, `MPEG-2`, `MPEG-1`, `MPEG-4`, `VC-1`, `VP8`, `H.263` -> `NV12`/`YUV420`/`YUYV`, `request_firmware()` + `SVD0_0_CPU_INTR` IRQ, native FFmpeg/mpv `*_v4l2m2m`) | Working |
| **AVD0 H.264 Decoder Memory** | Open-source `bcm7429_avd_mem` (`/dev/bcm7429-avd`, 64 MB cached/uncached mmap + L1/L2 cache sync ioctls) | Working |

## Repository Structure

```text
bcm7429-linux/
├── .github/workflows/build-kernel.yml   # GitHub Actions CI & tag release workflow
├── configs/bcm7429_stb_defconfig        # Minimal savedefconfig
├── overlay/                             # New board DTS, UAPI headers, and drivers
│   ├── arch/mips/boot/dts/brcm/
│   ├── drivers/misc/
│   ├── drivers/video/fbdev/
│   └── sound/mips/
├── patches/                             # Small unified patches against mainline 6.12.x
└── scripts/build.sh                     # Reproducible local & CI build script
```

## Building Locally (Linux / WSL)

Install a MIPS32 little-endian cross-compiler (`gcc-mipsel-linux-gnu` on Debian/Ubuntu, or set `CROSS_COMPILE=mipsel-linux-musl-`) and run:

```bash
./scripts/build.sh
```

Optional environment variables:
- `TARBALL=/path/to/linux-6.12.123.tar.xz` — reuse a local upstream tarball instead of downloading.
- `CROSS_COMPILE=mipsel-linux-musl-` — override the auto-detected cross-compiler prefix.
- `ETH_MAC=02:00:74:29:00:01` — inject a static Ethernet MAC into the local DTB build (never committed to git).

Build outputs are written to `out/`:
- `vmlinuz-6.12.123-bcm7429.bin` — stripped, `gzip -9` MIPS32 ELF ready for Broadcom CFE (`boot -z -elf`).
- `bcm7429-stb.dtb` — standalone Device Tree Blob (also built into `vmlinuz`).
- `modules-6.12.123-bcm7429.tar.gz` — loadable kernel modules.
- `uapi/` — userspace ioctl headers (`bcm7429_fb_uapi.h`, `bcm7429_avd_uapi.h`).
- `SHA256SUMS` — checksums for all artifacts.

## Booting via Broadcom CFE

From the CFE serial prompt (testing safely via `flash0.recovery` or TFTP):

```text
CFE> boot -z -elf flash0.recovery:
```

## License

All kernel patches, Device Tree sources, and drivers in this repository are licensed under **GPL-2.0-only** (UAPI headers under `GPL-2.0-only WITH Linux-syscall-note`). No proprietary firmware blobs are included.
