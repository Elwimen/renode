#!/bin/bash
# make_sd.sh [image] : a blank 256 MB FAT32 SD card image for the simulation, if there is none yet.
# The image path is taken from where it is called; without one, out/sd.img next to this script.
IMG=${1:-$(dirname "$0")/out/sd.img}
mkdir -p "$(dirname "$IMG")"
[ -f "$IMG" ] && exit 0
truncate -s 256M "$IMG"
mkfs.vfat -F 32 -n GRIMOIRE "$IMG" > /dev/null
echo "created $IMG (256 MB, FAT32)"
