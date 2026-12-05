# OPS_Speed

A vehicle speed survey. An OmniPreSense **OPS243** radar sends speeds over UART to a
**Particle Boron**, which groups the readings into vehicles. For each listening window the
Boron publishes a summary to the Particle Cloud as a `speed_survey` event: vehicle count,
median, 85th-percentile and top speed, and a 5-mph histogram, for each direction. When
traffic is light the event also lists every vehicle ([format](docs/payload_format.md)).

Two services receive the events from the Particle Cloud's event stream: the
[OPS Speed API](docs/api.md) ([`api/`](api/)), which stores every report and vehicle, and a
Node-RED dashboard ([street-ops-dashboard](https://github.com/robotra/street-ops-dashboard), a private repository).

A **Solar 2S** board powers the system, and its fuel gauge sets the power mode:

| Battery | Mode | Behaviour |
|---|---|---|
| ≥ 50 % | Normal | Radar always on; publishes every 5 min |
| < 50 % | Low | 1:6 duty cycle: listens for 1 min, publishes, radar off, Boron sleeps 5 min |

Low mode ends when the battery is back to 55 %. If the gauge can't be read 3 times in a row, the
Boron uses low mode; a single failed read doesn't change the mode.

While a vehicle is in view, the Boron's RGB LED shows its direction: **red** = coming towards
the sensor, **blue** = going away. These are the same colours as the OPS243's own LED. Between
vehicles the LED shows the usual cloud status. Set `SHOW_DIRECTION_ON_LED` to `false` to turn
this off.

> **Bench builds:** `BENCH_MODE` is `0` by default (the field build). For testing on the desk,
> set it to `1` at the top of the firmware or compile with `-DBENCH_MODE=1`. Bench mode forces
> normal mode even without a fuel gauge, logs every raw radar line over USB, and passes USB
> serial input through to the radar. That's useful on the desk but wastes power in the field.
> Without the Solar 2S connected, a field build reads the battery as unknown and uses low mode:
> the Boron sleeps for 5 minutes between 1-minute windows, and USB disconnects while it sleeps.

## Remote updates

Firmware updates go over the air. `sh tools/ota/build.sh` runs the host tests and builds the
firmware with the Device OS 6.4.1 buildpack; `sh tools/ota/ota.sh flash <device> <file.bin>`
sends it, waiting for a low-mode device to wake. The firmware holds the restart until the
current counts are published, stays awake in low mode while a download runs, has a hardware
watchdog, and goes into a recovery mode (online, radar off) after 3 crashes in a row. After
each restart it publishes an `ops_status` event with its firmware version. How to update one
device, a product fleet later, and how to recover a device: [`docs/ota.md`](docs/ota.md).

## Tests

GitHub Actions runs two suites on every push and pull request to `main` that touches them
([`.github/workflows/tests.yaml`](.github/workflows/tests.yaml)), and compiles the firmware for
the Boron with Device OS 6.4.1 ([`main.yaml`](.github/workflows/main.yaml)). To run them
locally, from the repository root:

| Suite | Command | Needs |
|---|---|---|
| Firmware host tests ([details](tests/firmware/README.md)) | `sh tests/firmware/run.sh 0` and `sh tests/firmware/run.sh 1`; for the sanitizer build, `DOCKER=1 SANITIZE=1 sh tests/firmware/run.sh 0` (as CI does; with a distro `g++` the sanitizer build takes most of an hour, see the details) | `g++` on Linux; in Git Bash on Windows, Docker Desktop (it runs itself in `gcc:14`) |
| API ([details](api/README.md)) | `cd api && pip install -r requirements-dev.txt && python -m pytest -q` | Python 3.11 or later (CI uses 3.13), or the Docker command in the API README |

`sh tools/ota/build.sh` runs the firmware host tests before it builds a release binary.

## Layout

| Path | What it is |
|---|---|
| [`firmware/`](firmware/) | Boron firmware, a Particle Workbench project (open this folder in Workbench). The source is [`src/OPS_Particle.cpp`](firmware/src/OPS_Particle.cpp). Settings (radar power pin, cell capacity, thresholds, window lengths) are constants at the top |
| [`firmware/lib/Solar2S/`](firmware/lib/Solar2S/) | Copy of the [Solar2S](https://github.com/robotra/Solar2S) fuel-gauge library, unchanged from upstream commit `5b1db5e` (its `library.properties` says 1.1.0, but so does the older code before that commit). It's copied in because Particle's cloud compiler and the CI only build files inside the project |
| [`api/`](api/) | OPS Speed API: a FastAPI + SQLite service that stores every report and serves reports, individual vehicles and summaries as JSON or CSV. Running it: [`api/README.md`](api/README.md). Using it: [`docs/api.md`](docs/api.md) |
| [`tests/firmware/`](tests/firmware/) | Host tests for the firmware: the source compiled on a PC with stand-ins for Device OS and the Solar2S library. Run `sh tests/firmware/run.sh` ([details](tests/firmware/README.md)) |
| [`tools/ota/`](tools/ota/) | Remote updates: `build.sh` (local build of a numbered binary) and `ota.sh` (flash a device, or upload and release product firmware). See [`docs/ota.md`](docs/ota.md) |
| [`tools/PublishTest/`](tools/PublishTest/) | Minimal Boron firmware that publishes a test event every 30 s, for checking the cloud connection |
| [`.github/workflows/`](.github/workflows/) | GitHub Actions: [`main.yaml`](.github/workflows/main.yaml) compiles `firmware/` for the Boron (Device OS 6.4.1) and uploads the binary; [`tests.yaml`](.github/workflows/tests.yaml) runs the test suites (see [Tests](#tests)) |
| [`docs/`](docs/) | Notes and reference material |
| ├ [`api.md`](docs/api.md) | API reference: concepts, endpoints, examples |
| ├ [`payload_format.md`](docs/payload_format.md) | The `speed_survey` and `ops_status` event formats, the data budget, and a Node-RED function to read them |
| ├ [`ota.md`](docs/ota.md) | Remote firmware updates: building, flashing one device, product releases and rollback, crash-loop recovery, costs |
| ├ [`particle_boron_nodered_uart_guide.md`](docs/particle_boron_nodered_uart_guide.md) | General Boron → Node-RED guide and the OPS243 wiring table. It predates the `speed_survey` format and describes the older webhook setup |
| ├ [`datasheets/`](docs/datasheets/) | [OPS243 datasheet rev M](docs/datasheets/OmniPreSense_OPS243_Datasheet_OPS-DS-003-M.pdf) (pinout, power, Hibernate mode) and [app note AN-014 rev C](docs/datasheets/OmniPreSense_AN-014-C_UART_and_Arduino_Support.pdf) (UART settings, Arduino examples) |
| └ [`reference/fogsensor_code.ino`](docs/reference/fogsensor_code.ino) | Older Particle sketch that the connect/sleep state machine was copied from. Reference only; not built |

## Related projects (nearby folders)

- `../street-ops-dashboard/`: Node-RED dashboard flow that receives the `speed_survey` events, with its generator, tests and server set-up. Its own (private) repository, [robotra/street-ops-dashboard](https://github.com/robotra/street-ops-dashboard)
- `../../Solar2S/`: solar 2S charger board and its fuel-gauge library, a possible power supply
- `../street-ops-productization/`: the plan for turning this prototype into a product (QR set-up, cloud service, costs, certification, database schema). It was `productization/` here until 2026-12-05; now its own repository, [robotra/street-ops](https://github.com/robotra/street-ops)

## Wiring

The table of OPS243 J3 pins is in
[`docs/particle_boron_nodered_uart_guide.md`](docs/particle_boron_nodered_uart_guide.md#2-hardware-wiring).
In short: J3 pin 9 to a **5–24 V** supply, not the Boron's 3V3. Pin 10 to GND, pin 7 (TxD) to
the Boron's RX/D10, and pin 6 (RxD) to the Boron's TX/D9. The UART lines are 3.3 V.

Solar 2S to Boron:

| Solar 2S | Boron | Notes |
|---|---|---|
| J3 5 V out | `VUSB`, and the radar's switched supply (below) | The 5 V output turns itself off below 6.0 V pack voltage |
| GND | `GND` | |
| SDA / SCL (J4 or a Qwiic socket) | D0 (SDA) / D1 (SCL) | The Boron's own fuel gauge is on a separate internal I²C bus, so the Solar 2S gauge at 0x36 doesn't clash with it |

**Radar power switch.** In low mode the Boron turns the radar off while it sleeps. Without
this the radar keeps drawing about 1.5 W, which is most of the system's power. Fit a high-side
load switch between the 5 V supply and J3 pin 9, rated for at least 0.5 A, with an active-high
enable driven by **D2**. Put a pull-down on the enable so the radar stays off while the Boron
resets. If you don't fit a switch, set `RADAR_POWER_PIN` to `-1` in the firmware. Low mode then
saves only the Boron's own power.

Settings saved in the radar's RAM, rather than its flash, are lost each time it's switched off.
