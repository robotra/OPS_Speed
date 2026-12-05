# Remote firmware updates

How to send new firmware to a Boron in the field, what the device does while it updates,
how to check the result, and how to recover a device whose new firmware crashes. The
firmware side is in [`OPS_Particle/src/OPS_Particle.cpp`](../OPS_Particle/src/OPS_Particle.cpp)
(search for "Remote firmware updates"); the tools are in [`tools/ota/`](../tools/ota/).

Firmware version 3 is the first with everything described here. Updating a device that
runs an older build works too, but that one update is handled by the older firmware (see
[First update to version 3](#first-update-to-version-3)).

## Summary

| Protection | What it does |
|---|---|
| Version number | `FIRMWARE_VERSION` in the source (also `PRODUCT_VERSION`). The `ops_status` event reports it after every restart |
| No lost counts | The restart that installs an update waits until the current batch is published. If publishing keeps failing, the restart goes ahead after 30 minutes |
| Low mode stays reachable | A low-mode device stays awake while an update downloads, up to 10 minutes per wake; sleeping would cancel the download. The download resumes after the next wake |
| Stay-awake request | The `awake` cloud function keeps the device awake, with the radar on and 5-minute windows, for up to 2 hours |
| Hardware watchdog | Restarts the Boron if the firmware stops running for 8 minutes |
| Crash-loop recovery | 3 crashes in a row (panics or watchdog restarts, with no healthy run between them) start recovery mode: radar off, online for 30 minutes waiting for a fix, then a normal restart. A crash in recovery mode enters Device OS safe mode |
| Low-battery hold | Below 15 % battery the device turns updates off, but only while connected, and never for long (see [Low battery](#low-battery)) |

## Before every update

1. Raise `FIRMWARE_VERSION` by one at the top of `OPS_Particle.cpp`. Every build that goes
   to a device gets a new number. Product firmware uploaded to the Console must carry the same
   number.
2. Build it:

   ```sh
   sh tools/ota/build.sh
   ```

   This runs the host tests ([`tests/firmware/`](../tests/firmware/)) in both modes, then
   builds with Particle's Device OS 6.4.1 buildpack in Docker, the same compiler as the
   Particle cloud. Nothing is sent anywhere. The result is
   `tools/ota/out/ops_fw<N>_os6.4.1.bin`, plus a `.txt` with its size, SHA-256 and the
   product version read back from the binary. The script stops if that version isn't
   `FIRMWARE_VERSION`, if `BENCH_MODE` isn't 0, or if a test fails. `--bench` makes a bench build
   (`..._bench.bin`); `ota.sh` refuses to send one.
3. For a change to the connect, sleep or start-up code, run it on a bench Boron first (see
   [Bench checks](#bench-checks)).

## Updating one device now (developer device)

The field unit is a developer device: it isn't in a Particle product yet. It is updated
directly with the Particle CLI, which must be logged in to the account that owns it.

```sh
sh tools/ota/ota.sh flash OPS_Dev tools/ota/out/ops_fw4_os6.4.1.bin
```

The device has to be online when the flash starts. A normal-mode device always is; a
low-mode device is online for about a minute in every six. So `ota.sh flash` first calls
the device's `awake` function every 15 s (for up to 30 minutes; `--wait MIN` changes that)
until the call gets through. That keeps the device awake for 30 minutes. Then it flashes.
Each successful `awake` call costs one data operation; calls that don't reach the device cost
none.

`sh tools/ota/ota.sh awake OPS_Dev 60` sends only the stay-awake request, for example
before reading the device's logs.

### First update to version 3

Older firmware has no `awake` function. Use `--no-awake`, which retries the flash itself
until the device is online:

```sh
sh tools/ota/ota.sh flash OPS_Dev tools/ota/out/ops_fw3_os6.4.1.bin --no-awake
```

The older firmware restarts as soon as the download completes, so the counts of the window in
progress are lost, once. In low mode it normally restarts or goes back to sleep within
2 minutes, but a download that stalls without failing can keep it awake until the download
fails. Watch the first flash with `particle subscribe`.

## What the device does during an update

| Situation | Behaviour |
|---|---|
| Normal mode (battery ≥ 50 %) | Keeps counting while the update downloads in the background. When it's installed, the device publishes the current window at its usual time (up to 5 minutes later) and then restarts |
| Low mode (battery < 50 %) | The download starts during the 1-minute window, within seconds of the cloud connection. At the window end the device publishes as usual. If the download is still running, it stays awake with the radar off, until the download ends, makes no progress for 2 minutes, or 10 minutes have passed. Then it restarts, or it sleeps and the download resumes after the next wake |
| Publish failed with an update installed | The device keeps the counts and tries again at the next window end (normal mode) or wake (low mode), then restarts. If publishing still fails after 30 minutes, it restarts anyway and those counts are lost |
| `awake` request active | Normal-mode behaviour (radar on, 5-minute windows, `"m":0`) until it expires, whatever the battery. It ends early if the battery drops below 15 % |
| Recovery mode | Radar off, online, restarts as soon as an update is installed |

Device OS keeps the old firmware running until a download is complete and checked. A
download cut off by a sleep, a lost link or a power cut leaves the old firmware in place.
On the Boron with Device OS 6.4.1 an application download resumes where it stopped
(resumable OTA); this was checked in the Device OS source, not yet on a device.

### Low battery

Below 15 % (a valid gauge reading, while connected) the device turns updates off with
`System.disableUpdates()`, so a long Device OS download doesn't run the battery down
further. They come back on:

- when the battery reaches 20 %;
- when the gauge can't be read, so a broken gauge never blocks a fix;
- after 24 hours, whatever the battery; they then stay on for at least an hour before they
  can go off again;
- at every restart (Device OS default).

While updates are off, a flash to a developer device fails ("updates disabled"), and a
product release waits in the cloud. To send one anyway:

```sh
PARTICLE_ACCESS_TOKEN=... sh tools/ota/ota.sh force OPS_Dev on    # then flash
PARTICLE_ACCESS_TOKEN=... sh tools/ota/ota.sh force OPS_Dev off   # afterwards
```

When updates come back on and the cloud has one waiting (a product release), a low-mode
device stays awake up to 3 minutes for it to start.

## Checking an update

Watch the device's events while it updates:

```sh
particle subscribe --device OPS_Dev
```

In order:

1. `spark/flash/status` `started`, then `success`. This only means the transfer started;
   it doesn't mean the update is installed.
2. `spark/device/last_reset` `update`: the device restarted into the new firmware.
3. `ops_status` with `"fw"` = the new version and `"rr":70` (restarted for an update). The
   format is in [`payload_format.md`](payload_format.md#ops_status-event).
4. `speed_survey` events again, every 5 minutes (normal mode) or about every 6 (low mode).

Signs of trouble: `last_reset` `panic, ...` or `watchdog`; `ops_status` with `"cc"` above 0
(crashes since the last healthy run) or `"rm":1` (recovery mode); `spark/status/safe-mode`.
All of these except `ops_status` are Particle's own events and cost no data operations.

## Recovering a device in a crash loop

The firmware counts panics (red SOS) and hardware-watchdog restarts in retained memory. A
healthy run clears the count: a survey published, or an hour since the last restart.
Restarts from power loss, brownouts, updates and `System.reset()` aren't counted.

1. **Three crashes in a row → recovery mode.** The firmware doesn't start the radar, the
   fuel gauge or the survey. It connects, publishes `ops_status` with `"rm":1`, and stays
   online for 30 minutes with updates and restarts allowed. Flash the fixed firmware then:

   ```sh
   sh tools/ota/ota.sh flash OPS_Dev tools/ota/out/ops_fw5_os6.4.1.bin --no-awake --wait 60
   ```

   (`--no-awake`, because recovery mode doesn't register the `awake` function; the device
   is online anyway.) If no update arrives, the device restarts normally after 30 minutes
   (40 if a download is still running), with a fresh count. So a crashing build gets 3 tries,
   then 30 minutes in which it can be reached, over and over, until it's fixed. Nothing is
   counted meanwhile.
2. **A crash during recovery mode → Device OS safe mode** (breathing magenta). Only Device
   OS runs: it stays connected and accepts a firmware update, and the radar stays off. Flash
   the fix as above. Safe mode lasts until a firmware update or a restart (a power cut, a
   brownout, or the reset button). After that the firmware starts normally with a fresh count.
3. **A crash before `setup()` runs** (in a global constructor), or firmware that never
   reaches the cloud, can't be fixed remotely. Someone has to put the device in safe mode
   with its buttons, or flash it over USB. Keep start-up and connect changes small, and
   test them on the bench first.

There is no automatic rollback to the previous firmware: Device OS only keeps the old firmware
when a download fails. Rolling back means sending the old build again under a new
version number (see [Rollback](#rollback)).

## Product fleet (later)

When there is more than one unit, put them in a Particle product, so the cloud delivers
releases and devices that are offline get them when they next connect. Commands that
change the fleet need an API token in `PARTICLE_ACCESS_TOKEN`; `ota.sh` passes it to `curl`
on standard input and never writes it to a file. `DRY_RUN=1` shows the call without making it.

**Set-up, once:**

- Create a Boron product in the Console and add the devices
  (`particle product device add <product> e00f0000000000000000abcd`).
- Create device groups `canary` and `beta`.
- Mark bench units as development devices (Console, device list, "..."), so releases
  don't overwrite what's flashed on them.

**Each release:**

1. Build (above). Upload:

   ```sh
   sh tools/ota/ota.sh upload <product> tools/ota/out/ops_fw4_os6.4.1.bin 4 "v4: what changed"
   ```

   It checks that the version in the binary is the one given. An uploaded version can be
   deleted in the Console until it's released.
2. **Canary.** Lock one field unit to the new version. It is flashed at once if it's online,
   otherwise when it next connects:

   ```sh
   sh tools/ota/ota.sh lock <product> e00f0000000000000000abcd 4
   ```

   Watch it for 1–3 days, through at least one low-mode cycle if the weather allows. Check
   the events listed in [Checking an update](#checking-an-update), and that the survey rate and
   battery trend look as before. Particle won't release a version until at least one device
   in the product has run it, and the canary covers that.
3. **Beta group.** `sh tools/ota/ota.sh release <product> 4 --group beta`. Watch for 2–7 days.
4. **Everyone.** `sh tools/ota/ota.sh release <product> 4 --all` (it asks you to type the
   product to confirm). Then unlock the canary: `sh tools/ota/ota.sh unlock <product> e00f0000000000000000abcd`.

`ota.sh` always releases as an *intelligent* release, which the cloud sends to online devices
straight away. A standard release only reaches a device when it next makes a full
connection to the cloud, which an always-on device in normal mode may not do for days.

**Device OS upgrades.** Change `DEVICE_OS` in `tools/ota/build.sh`, and the CI target in
`.github/workflows/main.yaml`, and release that build on its own, with the app unchanged. A
device with an older Device OS gets the new one first, in safe mode, then restarts; this takes
minutes over cellular. Product firmware never downgrades Device OS. Bench-test a Device OS
change first.

### Rollback

- **Preferred:** rebuild the last good source with the next version number, then canary and
  release it like any other version. Version numbers only go up.
- **Faster, for a few devices:** lock them to the previous version
  (`ota.sh lock <product> <device> 3`). A device in recovery or safe mode accepts it while it
  is online.
- Releasing an older version as the product default isn't documented to downgrade devices
  that already run a newer one; don't rely on it.

## Costs

| What | Data operations | Cellular data |
|---|---|---|
| The firmware update itself | 0 | The binary (about 40 KB now); a Device OS upgrade, about 0.4–1 MB |
| `ops_status` | 1 per restart: a few a month. During a crash loop up to about 8 an hour, until it's fixed | Under 100 bytes |
| `awake` call | 1 per call that reaches the device | Small |
| Low-battery hold (turning updates off and on) | 0 | A few hundred bytes per change |
| Waiting for an update, the restart hold, the watchdog, crash counting | 0 | 0 |
| Particle's own events (`spark/...`, `particle/...`) | 0 | Small |

For comparison, the surveys use about 8,600 data operations a month in normal mode. The Free
plan includes 100,000 a month and 100 MB of cellular data, shared by all devices.

## Bench checks

Do these on a spare Boron before the first field update with a new version of this code,
and after changes to start-up, connect or sleep. A field build (`BENCH_MODE` 0) without the
Solar 2S reads the battery as unknown and runs low mode, which is the harder case.

1. Flash it with `ota.sh flash` while it's in low mode. Check the events above.
2. Cut the power during a download; power up; check that it still runs the old firmware and
   that a second flash completes.
3. Force three panics in a row (a test build that calls `System.reset()` is not enough; it
   must panic, for example a null-pointer write in a test function). Check `"rm":1`, then that
   it restarts normally 30 minutes later. Then check that a crash in recovery mode gives
   `spark/status/safe-mode`, and that a flash gets it out. This also confirms
   `System.enterSafeMode()` early in `setup()`, before the cloud connects, works as
   expected; the Device OS docs say safe mode needs a cloud connection.
4. Let it run a day in low mode; check the survey rate and that `ops_status` came only once.

## Not done yet

- **Device OS version** is set in three places that must agree: `DEVICE_OS` in `build.sh`,
  `device-os-version` in `.github/workflows/main.yaml`, and the firmware's `os` check in tests.
  They are all 6.4.1 now.
- **Product Ledger** could carry the stay-awake request and settings to sleeping devices
  without catching them online, but it needs a product (and Device OS 6.1 or later). The
  `awake` function works now on a developer device.
