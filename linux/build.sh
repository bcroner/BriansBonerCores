#!/bin/sh
# Build the Linux boot image for the BriansRISCV CPU die:
#   OpenSBI v1.5.1 (generic platform, fw_payload) carrying Linux v6.6 and the
#   device tree, as one ELF the testbench loads at 0x8000_0000.
# Needs: riscv64-linux-gnu-gcc (GCC 14 or older: Linux 6.6 does not build with
# GCC 15), dtc, flex, bison, bc.
# Usage: linux/build.sh [work-dir]   (default: build/linux)
set -e
HERE=$(cd "$(dirname "$0")" && pwd)
W=${1:-$HERE/../build/linux}
mkdir -p "$W" && W=$(cd "$W" && pwd)
J=$(nproc)

[ -d "$W/opensbi" ] || git clone -q --depth 1 --branch v1.5.1 https://github.com/riscv-software-src/opensbi.git "$W/opensbi"
[ -d "$W/linux" ]   || git clone -q --depth 1 --branch v6.6   https://github.com/torvalds/linux.git "$W/linux"

# /init and the initramfs
riscv64-linux-gnu-gcc -march=rv64ima -mabi=lp64 -nostdlib -static -o "$W/init" "$HERE/init.S"
sed "s#^file /init init#file /init $W/init#" "$HERE/initramfs.list" > "$W/initramfs.list"

# kernel
K="make -C $W/linux ARCH=riscv CROSS_COMPILE=riscv64-linux-gnu- O=$W/kbuild"
$K tinyconfig
sed "s#CONFIG_INITRAMFS_SOURCE=\"initramfs.list\"#CONFIG_INITRAMFS_SOURCE=\"$W/initramfs.list\"#" \
    "$HERE/kernel.config" > "$W/kernel.config"
(cd "$W/linux" && ARCH=riscv scripts/kconfig/merge_config.sh -m -O "$W/kbuild" "$W/kbuild/.config" "$W/kernel.config")
$K olddefconfig
$K -j"$J" Image

# device tree
dtc -I dts -O dtb -o "$W/briansriscv.dtb" "$HERE/briansriscv.dts"

# OpenSBI with the kernel and the device tree inside
make -C "$W/opensbi" -j"$J" CROSS_COMPILE=riscv64-linux-gnu- PLATFORM=generic \
     PLATFORM_RISCV_ISA=rv64ima_zicsr_zifencei PLATFORM_RISCV_ABI=lp64 \
     FW_TEXT_START=0x80000000 FW_PAYLOAD=y FW_PAYLOAD_PATH="$W/kbuild/arch/riscv/boot/Image" FW_FDT_PATH="$W/briansriscv.dtb" \
     O="$W/osbi"
cp "$W/osbi/platform/generic/firmware/fw_payload.elf" "$W/fw_payload.elf"
echo "built $W/fw_payload.elf"
