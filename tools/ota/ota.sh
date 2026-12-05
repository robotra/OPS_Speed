#!/bin/sh
# Sends firmware to OPS Speed devices over the air. A thin wrapper around the
# Particle CLI and the Particle Cloud API; see docs/ota.md for when to use each
# command. Every command needs the device or product named explicitly; nothing
# runs against "all devices" by default.
#
# Developer device (not in a product), with the Particle CLI logged in:
#   ota.sh flash <device> <file.bin> [--wait MIN] [--no-awake] [--allow-bench]
#       Waits for the device to come online (low mode: about 1 minute in 6),
#       keeps it awake with the "awake" function, then flashes it.
#       --allow-bench sends a bench build (..._bench.bin), which is refused
#       otherwise: only for a unit you mean to keep in bench mode.
#   ota.sh awake <device> <minutes> [--wait MIN]
#       Only the stay-awake request, retried until the device is online.
#
# Product fleet, with an access token in the PARTICLE_ACCESS_TOKEN environment
# variable (never written to a file by this script):
#   ota.sh upload  <product> <file.bin> <version> <title>
#   ota.sh lock    <product> <device> <version>      (canary: flashes now if online)
#   ota.sh unlock  <product> <device>
#   ota.sh release <product> <version> --group <name> [--group <name> ...]
#   ota.sh release <product> <version> --all          (asks to type the product to confirm)
#   ota.sh force   <device> on|off                    (deliver even if the device turned updates off)
#
# DRY_RUN=1 prints the commands instead of running them.
set -eu

API=https://api.particle.io
DRY_RUN=${DRY_RUN:-0}

die() { echo "ota.sh: $*" >&2; exit 2; }
usage() { sed -n '2,23p' "$0" | sed 's/^# \{0,1\}//'; exit 2; }

show() {
    # Print a command, one argument per word, quoted when needed.
    for a in "$@"; do
        case "$a" in
            *[!A-Za-z0-9_./:=@%+-]*|'') printf "'%s' " "$a" ;;
            *) printf '%s ' "$a" ;;
        esac
    done
    printf '\n'
}

run() {
    if [ "$DRY_RUN" = 1 ]; then printf 'would run: '; show "$@"; return 0; fi
    "$@"
}

need_cli() {
    [ "$DRY_RUN" = 1 ] && return 0
    command -v particle >/dev/null 2>&1 || die "the Particle CLI (particle) isn't installed"
    # Without this, "not logged in" looks like "device offline" and is retried for minutes.
    particle whoami >/dev/null 2>&1 || die "the Particle CLI isn't logged in: run 'particle login' first"
}

# The token goes to curl on stdin (--config -), so it never appears in the
# process list or in the shell history.
api() {
    method=$1; path=$2; shift 2
    if [ "$DRY_RUN" = 1 ]; then
        printf 'would run: curl -X %s %s%s ' "$method" "$API" "$path"; show "$@"
        return 0
    fi
    [ -n "${PARTICLE_ACCESS_TOKEN:-}" ] || die "set PARTICLE_ACCESS_TOKEN (for example from 'particle token create')"
    command -v curl >/dev/null 2>&1 || die "curl isn't installed"
    printf 'header = "Authorization: Bearer %s"\n' "$PARTICLE_ACCESS_TOKEN" |
        curl --silent --show-error --fail-with-body --config - -X "$method" "$API$path" "$@"
    echo
}

check_bin() {
    [ -f "$1" ] || die "no such file: $1"
    case "$1" in *.bin) ;; *) die "$1: expected a .bin built by tools/ota/build.sh" ;; esac
    case "$1" in *_bench.bin)
        [ "${ALLOW_BENCH:-0}" = 1 ] || die "$1 is a bench build (BENCH_MODE=1); don't send it to a field device (--allow-bench to send it anyway)"
        echo "warning: sending a bench build (BENCH_MODE=1): normal mode is forced and the battery isn't protected" >&2 ;;
    esac
}

# Product version in the binary's module suffix (see build.sh).
bin_version() {
    size=$(wc -c < "$1" | tr -d ' ')
    od -An -tu2 -j $((size - 42)) -N2 "$1" | tr -d ' '
}

check_number() {
    case "$2" in ''|*[!0-9]*) die "$1 must be a number, not '$2'" ;; esac
}

# Retries a CLI command every 15 s until it succeeds or the wait runs out.
# Calls the device's "awake" function and checks what it returns: the minutes
# granted, -1 for a bad argument, -2 if the battery is critically low (the
# firmware has probably turned updates off, so a flash would not be installed).
call_awake() {
    out=$(retry_until_online "$3" particle call "$1" awake "$2") || die "$1 didn't answer within $3 min"
    printf '%s
' "$out"
    [ "$DRY_RUN" = 1 ] && return 0
    result=$(printf '%s
' "$out" | tail -1 | tr -d '[:space:]')
    case "$result" in
        -2) die "$1: battery critically low, so firmware updates are off. Let it charge, or use: ota.sh force $1 on" ;;
        -*) die "$1 refused the awake request ($result)" ;;
        ''|*[!0-9]*) die "$1 returned something unexpected from awake: $result" ;;
    esac
}

retry_until_online() {
    wait_min=$1; shift
    deadline=$(( $(date +%s) + wait_min * 60 ))
    while :; do
        if [ "$DRY_RUN" = 1 ]; then printf 'would run (every 15 s until it succeeds): '; show "$@"; return 0; fi
        if out=$("$@" 2>&1); then
            printf '%s\n' "$out"
            return 0
        fi
        if [ "$(date +%s)" -ge "$deadline" ]; then
            printf '%s\n' "$out" >&2
            return 1
        fi
        echo "  not reachable yet ($(printf '%s' "$out" | tail -1)); retrying in 15 s"
        sleep 15
    done
}

[ $# -ge 1 ] || usage
cmd=$1; shift

case "$cmd" in
flash)
    [ $# -ge 2 ] || die "usage: ota.sh flash <device> <file.bin> [--wait MIN] [--no-awake] [--allow-bench]"
    device=$1; bin=$2; shift 2
    wait_min=30; awake=1
    while [ $# -gt 0 ]; do
        case "$1" in
            --wait) [ $# -ge 2 ] || die "--wait needs minutes"; check_number --wait "$2"; wait_min=$2; shift 2 ;;
            --no-awake) awake=0; shift ;;
            --allow-bench) ALLOW_BENCH=1; shift ;;
            *) die "unknown option: $1" ;;
        esac
    done
    check_bin "$bin"
    need_cli
    echo "firmware $(basename "$bin"): product version $(bin_version "$bin")"
    if [ "$awake" = 1 ]; then
        # A device running firmware older than version 3 has no "awake"
        # function: use --no-awake for it.
        echo "waiting up to $wait_min min for $device to come online, then asking it to stay awake for 30 min"
        call_awake "$device" 30 "$wait_min"
        run particle flash "$device" "$bin"
    else
        echo "trying to flash $device until it's online (up to $wait_min min)"
        retry_until_online "$wait_min" particle flash "$device" "$bin" || die "couldn't flash $device within $wait_min min"
    fi
    echo "sent. The device installs it, publishes its current batch, then restarts (up to 5 min"
    echo "in normal mode). Check with: particle subscribe --device $device"
    echo "  expect spark/device/last_reset = update, then ops_status with \"fw\":$(bin_version "$bin")"
    ;;
awake)
    [ $# -ge 2 ] || die "usage: ota.sh awake <device> <minutes> [--wait MIN]"
    device=$1; minutes=$2; shift 2
    check_number minutes "$minutes"
    wait_min=30
    if [ $# -gt 0 ]; then
        [ "$1" = --wait ] && [ $# -ge 2 ] || die "unknown option: $1"
        check_number --wait "$2"; wait_min=$2
    fi
    need_cli
    call_awake "$device" "$minutes" "$wait_min"
    ;;
upload)
    [ $# -eq 4 ] || die "usage: ota.sh upload <product> <file.bin> <version> <title>"
    product=$1; bin=$2; version=$3; title=$4
    check_number version "$version"
    check_bin "$bin"
    v=$(bin_version "$bin")
    [ "$v" = "$version" ] || die "$bin has product version $v, not $version"
    api POST "/v1/products/$product/firmware" -F "file=@$bin" -F "version=$version" --form-string "title=$title"
    ;;
lock)
    [ $# -eq 3 ] || die "usage: ota.sh lock <product> <device> <version>"
    check_number version "$3"
    api PUT "/v1/products/$1/devices/$2" -d "desired_firmware_version=$3" -d flash=true
    ;;
unlock)
    [ $# -eq 2 ] || die "usage: ota.sh unlock <product> <device>"
    api PUT "/v1/products/$1/devices/$2" -d desired_firmware_version=null
    ;;
release)
    [ $# -ge 3 ] || die "usage: ota.sh release <product> <version> --group <name>... | --all"
    product=$1; version=$2; shift 2
    check_number version "$version"
    groups=""; all=0
    while [ $# -gt 0 ]; do
        case "$1" in
            --group) [ $# -ge 2 ] && [ -n "$2" ] || die "--group needs a name"
                     case "$2" in *[!a-z0-9_-]*) die "group names are lower-case letters, digits, - and _" ;; esac
                     groups="$groups $2"; shift 2 ;;
            --all) all=1; shift ;;
            *) die "unknown option: $1" ;;
        esac
    done
    if [ "$all" = 1 ] && [ -n "$groups" ]; then die "use --group or --all, not both"; fi
    if [ "$all" = 0 ] && [ -z "$groups" ]; then die "name the groups (--group beta) or use --all"; fi
    if [ "$all" = 1 ]; then
        if [ "$DRY_RUN" != 1 ]; then
            printf 'Release version %s to every device in product %s? Type the product to confirm: ' "$version" "$product"
            read -r answer
            [ "$answer" = "$product" ] || die "not confirmed"
        fi
        api PUT "/v1/products/$product/firmware/release" -d "version=$version" -d product_default=true -d intelligent=true
    else
        set --
        for g in $groups; do set -- "$@" -d "groups[]=$g"; done
        api PUT "/v1/products/$product/firmware/release" -d "version=$version" "$@" -d intelligent=true
    fi
    ;;
force)
    [ $# -eq 2 ] || die "usage: ota.sh force <device> on|off"
    case "$2" in on) v=true ;; off) v=false ;; *) die "force: on or off, not '$2'" ;; esac
    api PUT "/v1/devices/$1" -d "firmware_updates_forced=$v"
    ;;
-h|--help|help) usage ;;
*) die "unknown command: $cmd (ota.sh --help)" ;;
esac
