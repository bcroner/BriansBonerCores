#!/bin/sh
# Build the Linux boot image for the BriansRISCV CPU die:
#   OpenSBI v1.5.1 (generic platform, fw_payload) carrying Linux v6.6, BusyBox
#   and the device tree, as one ELF the testbench loads at 0x8000_0000.
# Needs: riscv64-linux-gnu-gcc (GCC 14 or older: Linux 6.6 does not build with
# GCC 15) with its static C library, dtc, flex, bison, bc, python3.
# Usage: linux/build.sh [work-dir] [harts]   (default: build/linux 2)
set -e
HERE=$(cd "$(dirname "$0")" && pwd)
W=${1:-$HERE/../build/linux}
N=${2:-2}
mkdir -p "$W" && W=$(cd "$W" && pwd)
J=$(nproc)
X=riscv64-linux-gnu-
BB_COMMIT=371fe9f71d445d18be28c82a2a6d82115c8af19d

[ -d "$W/opensbi" ] || git clone -q --depth 1 --branch v1.5.1 https://github.com/riscv-software-src/opensbi.git "$W/opensbi"
[ -d "$W/linux" ]   || git clone -q --depth 1 --branch v6.6   https://github.com/torvalds/linux.git "$W/linux"
if [ ! -d "$W/busybox" ]; then
    git init -q "$W/busybox.tmp"
    git -C "$W/busybox.tmp" fetch -q --depth 1 https://github.com/mirror/busybox.git $BB_COMMIT
    git -C "$W/busybox.tmp" checkout -q FETCH_HEAD
    mv "$W/busybox.tmp" "$W/busybox"
fi

# BusyBox: allnoconfig, then our applets
B="make -C $W/busybox ARCH=riscv CROSS_COMPILE=$X"
$B allnoconfig > /dev/null
grep '^CONFIG_' "$HERE/busybox.config" | while IFS='=' read -r k v; do
    sed -i "s/^# $k is not set\$/$k=$v/" "$W/busybox/.config"
done
yes '' | $B oldconfig > /dev/null
grep '^CONFIG_' "$HERE/busybox.config" | while read -r l; do
    grep -qx "$l" "$W/busybox/.config" || { echo "busybox: $l did not take" >&2; exit 1; }
done
$B -j"$J" busybox

# kernel, with the initramfs inside
sed "s#@W@#$W#; s#@HERE@#$HERE#" "$HERE/initramfs.list" > "$W/initramfs.list"
K="make -C $W/linux ARCH=riscv CROSS_COMPILE=$X O=$W/kbuild"
$K tinyconfig
sed "s#CONFIG_INITRAMFS_SOURCE=\"initramfs.list\"#CONFIG_INITRAMFS_SOURCE=\"$W/initramfs.list\"#" \
    "$HERE/kernel.config" > "$W/kernel.config"
(cd "$W/linux" && ARCH=riscv scripts/kconfig/merge_config.sh -m -O "$W/kbuild" "$W/kbuild/.config" "$W/kernel.config")
$K olddefconfig
$K -j"$J" Image

# device tree
python3 "$HERE/mkdts.py" "$N" > "$W/briansriscv.dts"
dtc -I dts -O dtb -o "$W/briansriscv.dtb" "$W/briansriscv.dts"

# OpenSBI with the kernel and the device tree inside
make -C "$W/opensbi" -j"$J" CROSS_COMPILE=$X PLATFORM=generic \
     PLATFORM_RISCV_ISA=rv64imafdc_zicsr_zifencei PLATFORM_RISCV_ABI=lp64d \
     FW_TEXT_START=0x80000000 FW_PAYLOAD=y FW_PAYLOAD_PATH="$W/kbuild/arch/riscv/boot/Image" FW_FDT_PATH="$W/briansriscv.dtb" \
     O="$W/osbi"
cp "$W/osbi/platform/generic/firmware/fw_payload.elf" "$W/fw_payload.elf"
echo "built $W/fw_payload.elf for $N harts"
