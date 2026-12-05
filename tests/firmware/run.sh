#!/bin/sh
# Builds and runs the firmware host tests (tests/firmware/test_fw.cpp).
#
#   tests/firmware/run.sh [BENCH_MODE] [-v] [test ...]
#
# BENCH_MODE is 0 (the field build, default) or 1. With no tests named it runs
# them all, plus each one again with millis() starting just below its wrap.
# "sweep" runs a much denser set of wrap starts. "test@ms" runs one test with
# millis() starting ms before the wrap. Exits non-zero if any test fails.
#
# Environment:
#   SANITIZE=1    build with AddressSanitizer and UndefinedBehaviorSanitizer
#   FW_SRC=path   test another copy of OPS_Particle.cpp instead of the repo's
#   CXX           compiler (default g++)
#   EXTRA_FLAGS   more compiler flags
#   DOCKER=1      run in the gcc:14 Docker image even if g++ is installed;
#   DOCKER=0      never use Docker
#
# In Git Bash on Windows it runs itself inside the gcc:14 Docker image, because
# the test program needs fork().
set -eu

here=$(cd "$(dirname "$0")" && pwd)
repo=$(cd "$here/../.." && pwd)

bench=0
case "${1:-}" in
    0|1) bench=$1; shift ;;
esac

use_docker=${DOCKER:-auto}
if [ "$use_docker" = auto ]; then
    case "$(uname -s)" in
        MINGW*|MSYS*|CYGWIN*) use_docker=1 ;;
        *) if command -v "${CXX:-g++}" >/dev/null 2>&1; then use_docker=0; else use_docker=1; fi ;;
    esac
fi

if [ "$use_docker" = 1 ]; then
    hostpath() {
        if command -v cygpath >/dev/null 2>&1; then cygpath -w "$1"; else printf '%s\n' "$1"; fi
    }
    set -- gcc:14 sh /repo/tests/firmware/run.sh "$bench" "$@"
    if [ -n "${FW_SRC:-}" ]; then
        fw_dir=$(cd "$(dirname "$FW_SRC")" && pwd)
        set -- -v "$(hostpath "$fw_dir"):/fwsrc:ro" -e "FW_SRC=/fwsrc/$(basename "$FW_SRC")" "$@"
    fi
    set -- -v "$(hostpath "$repo"):/repo:ro" -e DOCKER=0 -e "SANITIZE=${SANITIZE:-0}" \
        -e "EXTRA_FLAGS=${EXTRA_FLAGS:-}" "$@"
    MSYS_NO_PATHCONV=1 exec docker run --rm "$@"
fi

cxx=${CXX:-g++}
flags="-std=gnu++17 -Wall -Werror -O1 -g"
if [ "${SANITIZE:-0}" = 1 ]; then
    flags="$flags -fsanitize=address,undefined,float-cast-overflow -fno-sanitize-recover=all -fno-omit-frame-pointer"
    # Leak checking needs ptrace, which containers often don't allow; the
    # firmware never frees its few allocations anyway.
    # With Ubuntu 24.04's g++ (13.3 and 14.2), ASan's stack-use-after-return
    # check, on by default, makes longoffline take minutes instead of a second,
    # so a full run takes most of an hour. The gcc:14 image doesn't have this
    # problem; CI uses it (DOCKER=1). With a distro g++, set
    # ASAN_OPTIONS=detect_leaks=0:detect_stack_use_after_return=0 for a ~20 s
    # run that skips that one check.
    ASAN_OPTIONS=${ASAN_OPTIONS:-detect_leaks=0}
    export ASAN_OPTIONS
fi

tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT

if [ -n "${FW_SRC:-}" ]; then
    fw=$(cd "$(dirname "$FW_SRC")" && pwd)/$(basename "$FW_SRC")
    echo "firmware: $fw"
    # shellcheck disable=SC2086
    "$cxx" $flags ${EXTRA_FLAGS:-} -DBENCH_MODE="$bench" "-DFW_SOURCE=\"$fw\"" -I"$here/mocks" \
        "$here/test_fw.cpp" -o "$tmp/test_fw"
else
    # shellcheck disable=SC2086
    "$cxx" $flags ${EXTRA_FLAGS:-} -DBENCH_MODE="$bench" -I"$here/mocks" \
        "$here/test_fw.cpp" -o "$tmp/test_fw"
fi

rc=0
"$tmp/test_fw" "$@" || rc=$?
exit $rc
