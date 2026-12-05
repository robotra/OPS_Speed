# `speed_survey` event payload (v2)

The Boron publishes one Particle event, `speed_survey`, per listening window. It is a
speed-survey summary: counts, percentiles and a speed histogram for each direction. When traffic
is light the event also lists every vehicle; on a busy road it carries the summary only. Either
way it's one event, so the data cost is the same however busy the road is. The firmware is
[`OPS_Particle/src/OPS_Particle.cpp`](../OPS_Particle/src/OPS_Particle.cpp). After each
restart it also publishes one small [`ops_status`](#ops_status-event) event.

Busy window (summary only):

```json
{"v":2,"t":1764400000,"w":300,"m":0,"b":87,"mv":7920,"lv":4012,"q":3,
 "in":{"n":42,"p50":27,"p85":33,"max":48,"h":[0,0,0,0,3,10,15,9,4,1]},
 "out":{"n":0}}
```

Light window (with the vehicle list):

```json
{"v":2,"t":1764400000,"w":300,"m":0,"b":87,"mv":7920,"lv":4012,"q":0,
 "in":{"n":1,"p50":34,"p85":34,"max":34,"h":[0,0,0,0,0,0,1]},
 "out":{"n":1,"p50":28,"p85":28,"max":28,"h":[0,0,0,0,0,1]},
 "veh":[[10,34],[20,-28]]}
```

(Line breaks added here; the device sends it on one line.)

| Key | Type | Meaning |
|---|---|---|
| `v` | int | Payload format version. Currently `2` |
| `t` | int | Unix time (seconds) when the batch started. `0` if the Boron's clock wasn't set yet |
| `w` | int | Seconds the radar was listening during this batch. 300 in normal mode, 60 in low mode, more if a failed publish carried the counts into a later window. Time spent publishing isn't included, because the radar's readings aren't collected then |
| `m` | int | Power mode: `0` = normal (radar always on), `1` = low (1:6 duty cycle) |
| `b` | int | Battery state of charge, %, from the Solar 2S fuel gauge. `-1` = gauge not answering |
| `mv` | int | Battery pack voltage (the Solar 2S 2S pack), mV. `-1` = unknown |
| `lv` | int | Voltage of the LiPo on the Boron's own battery connector, mV, from the Boron's fuel gauge. `-1` = no LiPo, or the read failed. Firmware 3 and later; older firmware leaves it out |
| `q` | int | Detections that were too weak to count as vehicles (see below) |
| `in` | object | Vehicles coming **towards** the sensor (positive radar speed) |
| `out` | object | Vehicles going **away** from the sensor (negative radar speed) |
| `veh` | int[][] | Optional. Every counted vehicle, oldest first, as `[seconds after t, mph]`. Speed is whole mph, **negative = going away**. Present only when the whole list fits; if present it is complete (`"veh":[]` = no vehicles). Absent on busy windows |

Each direction object:

| Key | Type | Meaning |
|---|---|---|
| `n` | int | Number of vehicles. If `0`, no other keys are present |
| `p50` | int | Median speed, mph |
| `p85` | int | 85th-percentile speed, mph (the usual traffic-engineering figure) |
| `max` | int | Fastest vehicle, mph |
| `h` | int[] | Speed histogram, 5-mph bins: `h[0]` = 0–4 mph, `h[1]` = 5–9, … `h[15]` = 75–79, `h[16]` = 80 mph and over. Trailing zero bins are left off, so the array can be shorter than 17 |

### How vehicles are counted

- A **detection** is a run of radar readings in the same direction with gaps under 1 s. Its
  speed is the peak reading, rounded to the nearest mph.
- A detection counts as a **vehicle** only if it has at least 2 readings and a peak of at least
  5 mph. Anything else goes into `q`.
- Readings below 0.5 mph are ignored, and so are the distance lines the OPS243-C also sends.
- Lines that aren't a plain number (for example garbled by a wrong baud rate), and readings
  over 500 mph, are ignored as corrupt.
- Runners and cyclists above 5 mph are counted as vehicles. Aim the radar so that any trail
  next to the road is out of its beam.
- Percentiles come from a 1-mph histogram on the Boron (rank = ⌈n × pct / 100⌉), so they're
  exact to the mph. Speeds above 127 mph are counted as 127.

An empty window still publishes, with `"n":0` in both directions, so a missing event means the
device is offline, not that there was no traffic.

## Size and data budget

- The summary is about 90 bytes with no traffic and about 230 bytes on a busy road with most
  bins in use. Even the extreme case stays under 500 bytes, inside the 782-byte limit of Boron
  models with the SARA-R410M modem, so one window is always one event.
- Each listed vehicle adds about 9–11 bytes. The firmware picks the largest form that fits
  `Particle.maxEventDataSize()`, never truncating the JSON:
  1. summary, histograms and vehicle list: up to about 58 vehicles at 782 bytes (it keeps at
     most 96 in memory)
  2. summary and histograms
  3. summary only, if a device ever reports a very small limit
- The vehicle list adds no data operations: the event is one operation either way.
- Each event under 1024 bytes costs one Particle data operation.
  - Normal mode publishes every 5 minutes, about 8,600 a month.
  - Low mode publishes once per 6-minute cycle, about 7,200 a month.
  - The Free plan includes 100,000 a month.

## Failed publishes

If a publish fails or the cloud is unreachable, the counts are kept and merged into the next
window. `t` stays at the original start time and `w` grows to cover both windows, so rates
(vehicles per hour = `n` × 3600 / `w`) stay correct. Vehicle-list offsets stay relative to the
original `t`, so they can be more than 300. They have no upper limit: after a day offline they
are over 86,400 seconds.

A publish reported as failed may still have reached the cloud (the acknowledgement was lost),
so the same counts can arrive twice: first alone, then merged into a later event. Once the clock is
set, every publish of a batch carries exactly the same `t`. A later event with the same `t` and a larger `w`
replaces the earlier one; consumers should keep only the latest. This needs `t` to be set: if the
first attempt went out with `t` = `0` (clock not yet set), the later event carries a real `t`
and the two can't be matched.

## Node-RED: reading an event

The Particle webhook sends the event data as a string in `data`, and the time the event was
published in `published_at`:

```js
const p = JSON.parse(msg.payload.data);
// Batch start, ms. If the clock wasn't set (t = 0), estimate it as the publish
// time minus the listening time, as the API does.
const startMs = p.t > 0 ? p.t * 1000 : Date.parse(msg.payload.published_at) - p.w * 1000;
const dir = d => ({
  count: d.n,
  perHour: p.w ? Math.round(d.n * 3600 / p.w) : null,
  p50: d.p50 ?? null,
  p85: d.p85 ?? null,
  max: d.max ?? null,
  // [{from: 0, to: 4, n: ...}, ..., {from: 80, to: null, n: ...}]
  hist: (d.h || []).map((n, i) => ({ from: i * 5, to: i < 16 ? i * 5 + 4 : null, n }))
});
msg.payload = {
  ts: startMs,                    // ms, for charts
  listened_s: p.w,
  towards: dir(p.in),
  away: dir(p.out),
  rejected: p.q,
  // individual vehicles, when the event has them
  vehicles: (p.veh || []).map(([dt, mph]) => ({ ts: startMs + dt * 1000, mph: Math.abs(mph), dir: mph < 0 ? "away" : "towards" }))
};
msg.meta = {
  mode: p.m ? "low" : "normal",
  battery: p.b >= 0 ? p.b : null,         // -1 = unknown
  packV: p.mv >= 0 ? p.mv / 1000 : null,  // -1 = unknown
  lipoV: p.lv > 0 ? p.lv / 1000 : null    // -1 or absent = no LiPo / older firmware
};
return msg;
```

The [OPS Speed API](api.md) stores every event and serves the same data with per-vehicle and
summary queries.

## `ops_status` event

Firmware version 3 and later publish `ops_status` once after every restart, as soon as the
cloud is connected. It says which firmware is running and why the Boron restarted, so an
update or a crash shows up even if no survey follows. See [ota.md](ota.md) for how it's
used during updates.

```json
{"fw":3,"os":"6.4.1","rr":70,"rd":0,"cc":0,"rm":0,"b":80,"m":0}
```

| Key | Type | Meaning |
|---|---|---|
| `fw` | int | Firmware version (`FIRMWARE_VERSION`, also the Particle product version) |
| `os` | string | Device OS version |
| `rr` | int | Why the Boron restarted (Device OS reset reason): `40` power down, `50` brownout, `20` reset button, `60` hardware watchdog, `70` firmware update, `110` safe mode requested, `130` panic (crash), `140` restarted by the firmware. `0` or `10` = not known |
| `rd` | int | Extra reset-reason data. For a panic, the panic code; `1380270934` after recovery mode ended without an update |
| `cc` | int | Crashes in a row (panics and watchdog restarts) since the last healthy run, counting this one. `0` normally |
| `rm` | int | `1` = recovery mode: radar off, waiting for a firmware update after 3 crashes in a row. No surveys until it restarts |
| `b` | int | Battery state of charge, %, when the event was sent. `-1` = not read yet or gauge not answering (always `-1` in recovery mode) |
| `m` | int | Power mode, as in `speed_survey`. Not meaningful in recovery mode |

- It's under 100 bytes: one data operation per restart, so a few a month. During a crash loop
  it's sent on every restart that reaches the cloud, up to about 8 an hour, until the loop is
  fixed (recovery mode lasts 30 minutes, then the firmware gets 3 more tries).
- If the publish fails it's retried, at most once a minute, until it goes through; it isn't
  sent again until the next restart.
- In low mode it goes out in the first listening window after the restart, just before the
  radar starts.

## Version 1

Version 1 (`speed_v1`) sent one entry per vehicle (start offset, speed in tenths of a mph,
reading count). On a busy road it needed several events per window. It was replaced by this
summary because the design goal is a speed survey, not a per-vehicle log.
