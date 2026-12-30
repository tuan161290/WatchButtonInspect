#!/bin/bash
# Build `ehmi` on this PC, in Ubuntu under WSL, without the NAS (tools/lume.ps1 build without -Nas calls it):
#
#   build_wsl.sh <repo> <LVGL 9.6 source> <output file> <version>
#
# The compiler, cmake and ninja are Ubuntu packages unpacked in /root/lume/root; nothing is installed in the
# system, and deleting /root/lume removes everything. LUME_MIRROR: another Ubuntu mirror.
# Linked statically, because this compiler's glibc is newer than the board's. 32-bit time_t and no
# _FORTIFY_SOURCE, as with the SDK's compiler (Ubuntu's sets both), so files on the board stay the same.
set -euo pipefail
REPO=$1 LVGL=$2 OUT=$3 VERSION=$4
D=/root/lume
export PATH=$D/root/usr/bin:$PATH LD_LIBRARY_PATH=$D/root/usr/lib/x86_64-linux-gnu

if ! { arm-linux-gnueabihf-gcc -dumpversion && cmake --version && ninja --version; } >/dev/null 2>&1; then
    echo "Fetching the compiler (about 65 MB, once)..."
    . /etc/os-release
    mkdir -p $D/{lists,debs}/partial $D/cache $D/root
    echo "deb [signed-by=/usr/share/keyrings/ubuntu-archive-keyring.gpg] ${LUME_MIRROR:-http://mirror.bizflycloud.vn/ubuntu} $VERSION_CODENAME main universe" > $D/m.list
    APT="apt-get -qq -o Dir::Etc::sourcelist=$D/m.list -o Dir::Etc::sourceparts=/dev/null -o Dir::State::lists=$D/lists
         -o Dir::Cache=$D/cache -o Dir::Cache::archives=$D/debs -o Acquire::Languages=none -o APT::Sandbox::User=root"
    $APT update
    $APT -y --no-install-recommends --download-only install gcc-arm-linux-gnueabihf libc6-dev-armhf-cross cmake ninja-build
    for f in $D/debs/*.deb; do dpkg -x "$f" $D/root; done
fi

# The sources go to the Linux disk: much faster than building on /mnt. Compared by content, and what differs gets the
# time of now, so that only it is compiled again. (With the files' own times a build of an older source tree kept the
# objects of the newer one before it.)
rm -rf $D/new && mkdir -p $D/new $D/src
tar -C "$REPO" -cf - luckfox/{CMakeLists.txt,board,cmake,config,hmi,main,port,soem} firmware/components firmware/main | tar -C $D/new -xf -
rsync -rlc --delete $D/new/luckfox $D/new/firmware $D/src/
rsync -a --delete --exclude=/docs --exclude=/demos --exclude=/examples --exclude=/tests --exclude=/scripts "$LVGL/" $D/src/lvgl/

cmake -S $D/src/luckfox -B $D/build -G Ninja -DCMAKE_TOOLCHAIN_FILE=$D/src/luckfox/cmake/lume-toolchain.cmake \
      -DLUME_CROSS=$D/root/usr/bin/arm-linux-gnueabihf- -DLVGL_DIR=$D/src/lvgl -DEHMI_VERSION="$VERSION" \
      -DCMAKE_C_STANDARD=17 -DCMAKE_C_EXTENSIONS=ON -DCMAKE_EXE_LINKER_FLAGS=-static \
      -DCMAKE_C_FLAGS="-mcpu=cortex-a7 -mfpu=neon-vfpv4 -mfloat-abi=hard -U_TIME_BITS -U_FILE_OFFSET_BITS -U_FORTIFY_SOURCE" \
      > $D/cmake.log 2>&1 || { tail -n 30 $D/cmake.log; exit 1; }
nice ninja -C $D/build > $D/build.log 2>&1 || { grep -E 'error|undefined' $D/build.log | head -n 30; tail -n 3 $D/build.log; exit 1; }
{ grep 'warning:' $D/build.log || true; } | sort -u | head -n 20
arm-linux-gnueabihf-strip -o "$OUT" $D/build/ehmi
