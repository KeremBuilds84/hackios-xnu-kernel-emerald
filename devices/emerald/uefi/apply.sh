#!/bin/bash
# Put the emerald port into ../../../Mu-Silicium. An existing Mu-Silicium (made for an earlier emerald
# build) is updated in place; without one it is cloned at the same commit as the POCO X5 Pro's port and
# given that port's patch first (the XnuLoader hook in BootManagerLib), then emerald's files on top.
# Then: cd Mu-Silicium && python3 build_uefi.py -d emerald -r DEBUG   (devices/emerald/README.md)
set -e
cd "$(dirname "$(readlink -f "$0")")"
MU=../../../Mu-Silicium
POCO=../../poco-x5-pro/uefi
if [ ! -e $MU ]; then
	git clone https://github.com/Project-Silicium/Mu-Silicium.git $MU
	git -C $MU checkout -q "$(cat $POCO/BASE)"
	git -C $MU submodule update --init --recursive
	git -C $MU apply --whitespace=nowarn "$PWD/$POCO/mu-silicium.patch"
	cp -r $POCO/files/. $MU/
fi
cp -r files/. $MU/
echo "devices/emerald/uefi/apply.sh: emerald's files are in $(cd $MU && pwd)"
