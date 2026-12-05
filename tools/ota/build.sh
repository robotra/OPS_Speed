#!/bin/sh
# Builds the Boron firmware locally with Particle's Device OS buildpack (Docker),
# the same compiler the Particle cloud uses, and names the binary after the
# firmware version. Nothing is sent to the cloud or to a device.
#
#   sh tools/ota/build.sh [--bench] [--skip-tests]
#
# Output, in tools/ota/out/:
#   ops_fw<N>_os<DEVICE_OS>.bin        the firmware (N = FIRMWARE_VERSION in the source)
#   ops_fw<N>_os<DEVICE_OS>.txt        size, SHA-256, product version found in the binary
#
# --bench       build with BENCH_MODE=1 (file name ends in _bench); never ship it
# --skip-tests  don't run the host tests first (tests/firmware/run.sh, both modes)
#
# Needs Docker. In Git Bash on Windows the paths are converted for Docker.
set -eu

DEVICE_OS=6.4.1
PLATFORM_ID=13                  # Boron
IMAGE="particle/buildpack-particle-firmware:${DEVICE_OS}-boron"

here=$(cd "$(dirname "$0")" && pwd)
repo=$(cd "$here/../.." && pwd)
src="$repo/OPS_Particle/src/OPS_Particle.cpp"

bench=0
tests=1
for arg in "$@"; do
    case "$arg" in
        --bench) bench=1 ;;
        --skip-tests) tests=0 ;;
        *) echo "unknown option: $arg (see the top of $0)" >&2; exit 2 ;;
    esac
done

version=$(sed -n 's/^#define FIRMWARE_VERSION \([0-9][0-9]*\).*/\1/p' "$src")
if [ -z "$version" ]; then
    echo "no '#define FIRMWARE_VERSION <n>' line in $src" >&2
    exit 1
fi
if ! grep -q '^#define BENCH_MODE 0$' "$src"; then
    echo "BENCH_MODE isn't 0 in $src; set it back (use --bench for a bench build)" >&2
    exit 1
fi

name="ops_fw${version}_os${DEVICE_OS}"
[ "$bench" = 1 ] && name="${name}_bench"
echo "building $name (FIRMWARE_VERSION $version, Device OS $DEVICE_OS, BENCH_MODE=$bench)"

if [ "$tests" = 1 ]; then
    sh "$repo/tests/firmware/run.sh" 0 >/dev/null || { echo "host tests failed (BENCH_MODE=0): sh tests/firmware/run.sh 0" >&2; exit 1; }
    sh "$repo/tests/firmware/run.sh" 1 >/dev/null || { echo "host tests failed (BENCH_MODE=1): sh tests/firmware/run.sh 1" >&2; exit 1; }
    echo "host tests passed"
fi

work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT
mkdir -p "$work/in" "$work/out"
cp -R "$repo/OPS_Particle/src" "$repo/OPS_Particle/lib" "$repo/OPS_Particle/project.properties" "$work/in/"
if [ "$bench" = 1 ]; then
    { echo '#define BENCH_MODE 1'; cat "$src"; } > "$work/in/src/OPS_Particle.cpp"
fi

hostpath() {
    if command -v cygpath >/dev/null 2>&1; then cygpath -w "$1"; else printf '%s\n' "$1"; fi
}
if ! MSYS_NO_PATHCONV=1 docker run --rm --platform linux/amd64 \
        -v "$(hostpath "$work/in"):/input" -v "$(hostpath "$work/out"):/output" \
        -e PLATFORM_ID="$PLATFORM_ID" "$IMAGE" > "$work/build.log" 2>&1; then
    tail -40 "$work/build.log" >&2
    echo "build failed" >&2
    exit 1
fi
if grep -q 'warning:' "$work/build.log"; then
    grep 'warning:' "$work/build.log" >&2
    echo "the build has compiler warnings (above)" >&2
fi

mkdir -p "$here/out"
bin="$here/out/$name.bin"
cp "$work/out/firmware.bin" "$bin"

# The module suffix at the end of the binary (Device OS 6.x) is: product ID (4 bytes),
# product version (PRODUCT_VERSION, 2), reserved (2), SHA-256 (32), suffix size (2),
# CRC (4), little-endian. So the product version starts 42 bytes before the end.
size=$(wc -c < "$bin" | tr -d ' ')
pv=$(od -An -tu2 -j $((size - 42)) -N2 "$bin" | tr -d ' ')
sha=$(sha256sum "$bin" | cut -d' ' -f1)
{
    echo "file:            $name.bin"
    echo "size:            $size bytes"
    echo "sha256:          $sha"
    echo "product version: $pv"
    echo "device os:       $DEVICE_OS (platform $PLATFORM_ID)"
    echo "bench mode:      $bench"
    sed -n '/text.*data.*bss/,$p' "$work/out/memory-use.log" 2>/dev/null || true
} > "$here/out/$name.txt"
cat "$here/out/$name.txt"
if [ "$pv" != "$version" ]; then
    rm -f "$bin"
    echo "the binary's product version ($pv) isn't FIRMWARE_VERSION ($version); binary removed" >&2
    exit 1
fi
echo "wrote $bin"
