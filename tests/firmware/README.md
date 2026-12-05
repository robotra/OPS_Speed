# Firmware host tests

These tests compile the real firmware source, [`OPS_Particle/src/OPS_Particle.cpp`](../../OPS_Particle/src/OPS_Particle.cpp),
on a PC with stand-ins for Device OS and the Solar2S library ([`mocks/`](mocks/)). They drive
it with simulated time, radar lines, battery levels and cloud failures, and check the
events it publishes. Nothing here needs a Boron.

They live outside `OPS_Particle/` because the Particle cloud compiler builds every source
file in the project folder.

## Running

From the repository root:

```sh
sh tests/firmware/run.sh            # field build (BENCH_MODE=0): every test, plus the wraparound variants
sh tests/firmware/run.sh 1          # bench build (BENCH_MODE=1); the power-mode tests are skipped
sh tests/firmware/run.sh 0 low led  # just these tests
sh tests/firmware/run.sh 0 -v led   # also print the events each test published
sh tests/firmware/run.sh 0 -vv led  # also print the firmware's log
sh tests/firmware/run.sh 0 sweep    # wraparound variants every 3.7 s over 12 minutes (about 4,700 runs)
sh tests/firmware/run.sh 0 low@65000  # one test with millis() starting 65 s before it wraps
SANITIZE=1 sh tests/firmware/run.sh # build with AddressSanitizer and UndefinedBehaviorSanitizer
```

The script exits non-zero if any test fails. A full run takes a few seconds (about 20 s
with the sanitizers in the `gcc:14` image).

With a distro `g++`, such as Ubuntu 24.04's, the sanitizer build is much slower: ASan's
stack-use-after-return check makes `longoffline` take minutes, so a full run takes most of an
hour. Either run it in `gcc:14` as CI does, with `DOCKER=1 SANITIZE=1 sh tests/firmware/run.sh`,
or skip that one check with
`ASAN_OPTIONS=detect_leaks=0:detect_stack_use_after_return=0 SANITIZE=1 sh tests/firmware/run.sh`.

- **Linux or CI:** needs `g++` with C++17. The script builds into a temporary folder and
  runs the tests natively.
- **Windows (Git Bash):** needs Docker Desktop. The script runs itself inside the `gcc:14`
  image, because the test program uses `fork()`.

Other settings, as environment variables:

| Variable | Effect |
|---|---|
| `SANITIZE=1` | Build with `-fsanitize=address,undefined,float-cast-overflow` |
| `FW_SRC=path` | Test another copy of `OPS_Particle.cpp`, for example one with a deliberate bug |
| `CXX` | Compiler, default `g++` |
| `EXTRA_FLAGS` | More compiler flags |
| `DOCKER=1` / `DOCKER=0` | Always / never use the `gcc:14` container |

Each test runs in its own process, so it starts with fresh firmware globals, and a crash
fails only that test. Output shows `ok`, `FAIL` or `skip` per test; a failing test's own
output (which checks failed, the events it saw) is printed under it.

## What the tests cover

| Test | Checks |
|---|---|
| `normal`, `survey`, `heavy`, `grouping`, `units`, `led` | Vehicle detection, statistics, histograms, unit conversion, the direction LED |
| `vehicles`, `smalllimit` | The vehicle list, and dropping parts of the event to fit the limit |
| `fail`, `offline`, `samet`, `longoffline` | Failed publishes and offline periods: counts merged, `t` and `w` correct |
| `low`, `nogauge`, `overrun` | Low mode: duty cycle, the 50/55 % hysteresis, a vehicle in view at window end |
| `wrapvehicle`, `wrapwindow`, `wrapcap` | `millis()` wraps while a vehicle is in view, at the window end, and while the overrun limit runs |
| `lowoffline` | Low mode offline: the 6-minute connect timeout, sleep, wake, warm-up |
| `fwupdate`, `otalow`, `otacap` | An OTA download holds off the low-mode sleep (radar off) until it ends, stalls for 2 minutes, or has kept the device awake 10 minutes; it resumes after the next wake |
| `resethold`, `resetdefer`, `resetlimit`, `resetholdlow` | The restart after an installed update waits for the current batch to be published; a failed publish defers it, at most 30 minutes |
| `updatehold`, `updatepending` | Updates turned off below 15 % only while connected, back on at 20 %, with an unknown gauge or after 24 hours; a low-mode device waits for an update the cloud says is pending |
| `awake` | The `awake` cloud function: argument checks, the 2-hour cap, normal mode while it lasts, cancelling, refused or ended on a critical battery |
| `status`, `statuslow` | The `ops_status` event: format, once per boot, retried after a failure |
| `crashloop`, `crashsafe`, `crashclear` | Crash counting across simulated restarts: recovery mode after 3, safe mode after a crash in recovery, the count cleared by a healthy run, an update or a new version, and not raised by brownouts or normal restarts |
| `watchdog` | The longest gap between watchdog refreshes, in every mode (printed), stays under the 8-minute timeout; a publish that hangs fires it |
| `gaugeabsent`, `gaugelate`, `gaugesetup`, `gaugereset`, `gaugeflaky`, `gaugehyst` | Fuel-gauge faults: missing, connected late, set-up failing, losing power, failed reads; set-up retries throttled; the mode recovers |
| `parse` | The radar line parser against a list of good and bad lines, and 300,000 random lines checked against an independent copy of the grammar |
| `radargarbage` | Random bytes, over-long lines, NUL bytes, CR/LF variants, `nan`/`inf`/huge numbers, JSON and unit lines, a stream with no line ends: no vehicles from garbage, real vehicles still counted |
| `eventsize`, `eventworst` | Events at exactly the limit and one byte over, for 622, 782 and 1024 bytes; the largest possible summary |

After every test, each event the firmware tried to publish is checked: it must be valid
JSON (a strict parser in the test), no longer than `Particle.maxEventDataSize()`, and
its vehicle list must be complete or absent. Other events (`ops_status`) are kept apart in
`g_otherEvents` and must be valid JSON of at most 100 bytes.

### `millis()` wraparound

`millis()` wraps to 0 after 49.7 days. A full run repeats most tests with `millis()`
starting just before the wrap (`name@ms`), so it falls in set-up, a window, its end, a
publish, a low-mode sleep and so on. `sweep` does this every 3.7 s over 12 minutes.

On the Boron `unsigned long` is 32 bits; on a 64-bit PC it is 64 bits, so these tests wrap
at 2^64 instead of 2^32. That tests the same thing because the firmware keeps every
`millis()` value in an `unsigned long` and only ever subtracts two of them
(`millis() - start >= interval`). Keep it that way: storing `millis()` in a `uint32_t` or
an `int`, or comparing `millis() >= start + interval`, would break on the Boron.

### The Solar2S stand-in

[`mocks/Solar2S.h`](mocks/Solar2S.h) copies the behaviour of the real library
(`OPS_Particle/lib/Solar2S`, upstream commit `5b1db5e`) that the firmware depends on:
`begin()` fails if the gauge doesn't answer or its set-up fails, a failed set-up blocks for
about 3 s, and `update()` retries the set-up at most every `CONFIG_RETRY_MS` (10 s). If the
library changes, update the stand-in to match.

### OTA, restarts and the watchdog

The Device OS stand-in ([`mocks/Particle.h`](mocks/Particle.h)) models what the update code
depends on, as read from the Device OS 6.4.1 source:

- `System.on(firmware_update, ...)` handlers get the begin, progress, complete and failed
  events that the tests send (`otaBegin()`, `otaProgress()`, `otaComplete()`, `otaFail()`).
  `System.sleep()` cancels a download that is running, as Device OS does.
- An installed update sets a pending reset. `System.process()`, called on every tick like
  the system thread, restarts only if resets are enabled (`System.disableReset()`).
- `System.reset()`, `System.enterSafeMode()`, a pending update restart and a watchdog that
  fires all end the simulated boot (`g_restartHook`) and record its kind.
- `Watchdog` records the longest gap between `refresh()` calls (`maxGap`, `maxGapEnd`) and
  fires when a gap reaches the timeout. `delay()`, a blocking publish and `System.sleep()`
  check it.
- `Particle.publish()` can be made to block for `g_publishBlockMs`, like a slow cellular link.

Tests that span restarts use the boot simulator in `test_fw.cpp`. `boot(reason, data, scenario)`
runs `setup()` and the scenario in a child process with fresh globals, except retained memory,
which is carried from the previous boot as on the Boron. It returns how the boot ended
(`kind`: a restart kind, `END_CRASH` from `crashNow()`, or `END_SCENARIO`). `bootAfter(b, ...)`
starts the next boot with the reset reason that ending gives.

## Adding a test

Write a `static void t_name()` in [`test_fw.cpp`](test_fw.cpp) that sets the scenario
(`g_soc`, `g_connected`, `g_maxEvent`, `g_gauge`, ...), calls `setup()`, schedules radar
lines with `car()` or `at()`, runs time forward with `runFor()` or `waitPublishes()`, and
uses `CHECK()`. Add it to `TESTS` in the same file. Mark it as needing power modes if it
can't run in a bench build. Keep it time-relative (`w0 + 10000`, not `10000`), so the
wraparound variants work.

A new test should fail when the behaviour it checks is broken. One way to see that is to
copy the firmware, break it, and run the copy with `FW_SRC=/path/to/copy.cpp`.
