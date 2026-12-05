# OPS Speed API

The OPS Speed API serves the speed-survey data collected by the radar: raw five-minute reports,
individual vehicles (when traffic is light enough for the device to send them), and summaries
rolled up into any time interval. Responses are JSON, with CSV exports for spreadsheets.

Interactive documentation, where you can try every call, is served by the API itself at
`http://<server>:8000/docs`. This page explains what the data means and how to use it.

- [Quick start](#quick-start)
- [Concepts](#concepts): reports, vehicles, directions, percentiles
- [Authentication](#authentication)
- [Time parameters](#time-parameters)
- [Endpoints](#endpoints)
- [Errors](#errors)
- [Examples](#examples): Python, Excel, curl
- [Limits and accuracy](#limits-and-accuracy)

## Quick start

```sh
KEY=...            # your API key
API=http://<server>:8000/api/v1

# Is it running, and when did the last report arrive?
curl $API/health

# Hourly counts and speeds for the last 24 hours
curl -H "X-API-Key: $KEY" "$API/summary?interval=1h"

# Every vehicle seen today, as a spreadsheet
curl -H "X-API-Key: $KEY" -o today.csv "$API/vehicles.csv?from=$(date +%F)"
```

## Concepts

### Reports

The device listens for a fixed **window**, then publishes one **report**:

| Power mode | Window | Reports per hour |
|---|---|---|
| Normal (battery ≥ 50 %) | 5 minutes, radar always on | 12 |
| Low (battery < 50 %) | 1 minute listening, then 5 minutes asleep | about 10 |

Each report holds, for each direction: the vehicle count, the median (p50) and 85th-percentile
(p85) speed, the top speed, and a histogram of speeds in 5-mph bands. It also carries the
battery level, the power mode and how many detections were too weak to count.

If a report can't be sent (no signal), the device keeps the counts and adds them to the next
report. That report then covers a longer window: `listen_s` shows how long. Sometimes the first
report did arrive after all, and the device just didn't hear back. The API then keeps only the
longer report, so nothing is counted twice. This works only when the device clock was set
(`clock_set: true`).

### Vehicles

When traffic is light, the report also lists **every vehicle**: when it was first seen (to the
second) and its peak speed. The device decides this automatically: the list is included
whenever it fits in the event (up to about 58 vehicles in a 5-minute window), and left out on
busy roads. Either way, every report is the same single cellular message.

So individual-vehicle data is complete for quiet periods and missing for busy ones. The
`coverage` object in `/vehicles` responses tells you which: `complete: true` means every report
whose window overlaps the range listed its vehicles, so the list holds every vehicle counted.

### Directions

| Name | Meaning |
|---|---|
| `in` | Coming **towards** the sensor |
| `out` | Going **away** from the sensor |
| `all` | Both together (summaries only) |

Which road direction this is depends on how the sensor is mounted. Record it when you install
the unit (for example "in = northbound").

### Speeds and percentiles

All speeds are whole mph: the vehicle's peak radar reading, rounded.

- **p50** (median): half the vehicles were at or below this speed.
- **p85**: 85 % were at or below this speed. This is the figure traffic engineers usually use
  to judge whether a speed limit fits a road.
- Percentiles use the "nearest rank" rule: p85 of 20 vehicles is the 17th slowest.

Summaries report how each percentile was worked out, in `percentiles`:

| Value | How | Accuracy |
|---|---|---|
| `exact` | From every vehicle's speed (all reports in the bucket listed their vehicles), or one report's own figures | Exact |
| `estimated` | From the merged 5-mph histograms | About ±2 mph |
| `null` | No vehicles | |

### Histograms

`hist` is always 17 counts: vehicles at 0–4 mph, 5–9, 10–14, … 75–79, and 80 mph or more.
Index *i* covers `5i` to `5i + 4` mph. Vehicles slower than 5 mph aren't counted at all (they're
treated as pedestrians or noise), so `hist[0]` is always 0.

### Flow rate

`per_hour` = vehicles × 3600 ÷ seconds the radar was listening. In low power mode the radar
listens for only 1 minute in 6, so raw counts are about one-sixth of the true traffic; `per_hour`
corrects for that and is the figure to compare across periods.

## Authentication

Send the API key in the `X-API-Key` header:

```sh
curl -H "X-API-Key: $KEY" http://<server>:8000/api/v1/devices
```

Where a header isn't possible (a browser address bar, Excel's "From Web"), add `?api_key=...`
to the URL instead. Treat a URL with a key in it like a password.

`/health` and the API description (`/docs`, `/redoc`, `/openapi.json`) need no key; they hold
no survey data. Every other endpoint does. The key is set on the server in `api/api.env`
(`API_KEY=`). If it's left empty, reading needs no key and `POST /ingest` is refused (403).

## Time parameters

`from` and `to` accept:

| Form | Example | Meaning |
|---|---|---|
| ISO 8601 date or time | `2026-12-04`, `2026-12-04T07:30` | In the server's time zone (America/New_York) unless an offset is given |
| ISO 8601 with offset | `2026-12-04T12:30:00Z`, `…-05:00` | That exact instant |
| ISO 8601 basic date | `20261204` | Any 8-digit number is read as a date, not as Unix seconds |
| Unix seconds | `1796400000` | Seconds, not milliseconds |
| Relative | `-90m`, `-24h`, `-7d`, `-4w` | Before now. At most 12 digits |
| `now` | | |

`from` is inclusive and `to` is exclusive. If you leave them out, `to` is now and `from` is
24 hours before `to`. Reports are selected by the start of their window; vehicles by the time
they were seen. Times must fall between 1970 and 2099.

`/summary`, `/reports.csv` and `/vehicles.csv` accept a range of at most 366 days. The paged
endpoints (`/reports`, `/vehicles`) have no range limit.

Times in responses are ISO 8601 in the server's time zone, with the offset, for example
`2026-12-04T10:05:00-05:00`.

## Endpoints

All paths start with `/api/v1`.

### `GET /health`

Service status. No API key needed.

```json
{
  "status": "ok", "version": "1.0.0", "reports": 2841,
  "last_report_at": "2026-12-04T14:10:05-05:00", "auth_required": true,
  "stream": {"enabled": true, "connected": true, "events_received": 112,
             "last_event_at": "2026-12-04T14:10:05-05:00", "last_error": null}
}
```

`stream.connected: false` means the API has lost its connection to the Particle Cloud; it
retries on its own. If `last_report_at` is more than 15 minutes old, the device is probably
offline.

### `GET /devices`

Each device that has sent reports, with its last battery level and power mode.

```json
[{"device_id": "e00f0000000000000000abcd", "name": "OPS_Dev", "reports": 2841,
  "first_report": "2026-12-04T13:50:00-05:00", "last_report": "2026-12-04T14:10:05-05:00",
  "last_battery_pct": 87, "last_pack_v": 7.92, "last_lipo_v": 4.01, "last_mode": "normal"}]
```

### `GET /summary`

Reports rolled up into time buckets. This is the endpoint for charts and speed studies.

| Parameter | Default | |
|---|---|---|
| `from`, `to` | last 24 h | See [Time parameters](#time-parameters) |
| `interval` | `1h` | `5m`, `15m`, `1h`, `1d`, `1w` (weeks start Monday), or `total` for one bucket covering the whole range. Buckets follow the server's local clock, so `1d` runs midnight to midnight. At most 10,000 buckets, so a range of up to about 34 days at `5m` and 104 days at `15m` |
| `device_id` | all | Only this device |
| `fill` | `false` | `true` also returns empty buckets (`reports: 0`), which is handy for charts |

```json
{
  "from": "2026-12-04T00:00:00-05:00", "to": "2026-12-05T00:00:00-05:00",
  "interval": "1h", "timezone": "America/New_York", "device_id": null,
  "buckets": [{
    "start": "2026-12-04T07:00:00-05:00", "end": "2026-12-04T08:00:00-05:00",
    "reports": 12, "listen_s": 3600, "rejected": 4, "battery_min_pct": 86,
    "in":  {"n": 212, "per_hour": 212.0, "p50": 27, "p85": 33, "max": 51,
            "hist": [0,0,1,3,18,61,82,35,9,2,1,0,0,0,0,0,0], "percentiles": "estimated"},
    "out": {"n": 198, "per_hour": 198.0, "p50": 26, "p85": 31, "max": 44, "hist": [...], "percentiles": "estimated"},
    "all": {"n": 410, "per_hour": 410.0, "p50": 27, "p85": 32, "max": 51, "hist": [...], "percentiles": "estimated"}
  }]
}
```

| Field | Meaning |
|---|---|
| `reports` | Reports in the bucket. 12 per hour in normal mode |
| `listen_s` | Seconds the radar was listening |
| `rejected` | Detections too weak to count (fewer than 2 radar readings, or under 5 mph) |
| `battery_min_pct` | Lowest battery level reported in the bucket |
| `n`, `per_hour`, `p50`, `p85`, `max`, `hist`, `percentiles` | See [Concepts](#concepts) |

A report belongs to the bucket in which its window **started**. On the night the clocks go
back, the repeated hour has its own buckets, for example `01:00-04:00` then `01:00-05:00`.

### `GET /vehicles`

Individual vehicles, newest first.

| Parameter | Default | |
|---|---|---|
| `from`, `to` | last 24 h | |
| `device_id` | all | |
| `direction` | `both` | `in`, `out` or `both` |
| `min_mph`, `max_mph` | none | Inclusive speed range, for example `min_mph=36` for "more than 10 over a 25 limit" |
| `limit` | 1000 | Up to 10,000 per page |
| `offset` | 0 | For paging: the next page starts at `offset + limit` |
| `order` | `newest` | or `oldest` |

```json
{
  "total": 3, "limit": 1000, "offset": 0,
  "coverage": {"reports": 2, "reports_with_vehicles": 1, "complete": false},
  "items": [
    {"id": 3, "time": "2026-12-04T10:03:20-05:00", "device_id": "e00f…", "direction": "in", "mph": 33, "report_id": 1},
    {"id": 2, "time": "2026-12-04T10:01:10-05:00", "device_id": "e00f…", "direction": "out", "mph": 41, "report_id": 1}
  ]
}
```

`total` counts vehicles that match the filters. If `coverage.complete` is `false`, some reports
in the range were summaries only, so there were more vehicles than are listed here. Use
`/summary` for counts.

### `GET /vehicles.csv`

The same filters as `/vehicles`, oldest first, all rows (no paging), for a range of at most
366 days. Columns: `id, time, device_id, direction, mph, report_id`.

### `GET /reports`

Raw reports, one per listening window, newest first.

| Parameter | Default | |
|---|---|---|
| `from`, `to` | last 24 h | |
| `device_id` | all | |
| `limit` | 100 | Up to 1000 |
| `offset` | 0 | |
| `order` | `newest` | or `oldest` |

```json
{
  "total": 288, "limit": 100, "offset": 0,
  "items": [{
    "id": 2841, "device_id": "e00f…", "device_name": "OPS_Dev",
    "start": "2026-12-04T14:05:00-05:00", "end": "2026-12-04T14:10:00-05:00",
    "published_at": "2026-12-04T14:10:05-05:00", "received_at": "2026-12-04T14:10:06-05:00",
    "listen_s": 300, "clock_set": true, "mode": "normal",
    "battery_pct": 87, "pack_v": 7.92, "lipo_v": 4.01, "rejected": 1,
    "in":  {"n": 14, "p50": 27, "p85": 31, "max": 36, "hist": [0,0,0,0,2,6,4,2,0,0,0,0,0,0,0,0,0]},
    "out": {"n": 0, "p50": null, "p85": null, "max": null, "hist": null},
    "has_vehicles": true, "vehicles": null
  }]
}
```

| Field | Meaning |
|---|---|
| `start`, `end` | The listening window. Longer than 5 minutes if a failed send was merged in |
| `clock_set` | `false` if the device's clock wasn't set; `start` is then worked out from the publish time |
| `mode` | `normal` or `low` |
| `pack_v` | Battery pack voltage (Solar 2S). About 6.0–8.4 V; the system shuts down near 6.0 V |
| `lipo_v` | Voltage of the LiPo on the Boron's own battery connector, about 3.0–4.2 V. `null` if there's no LiPo or the device runs firmware older than version 3 |
| `in`, `out` | The device's own figures for this window, all exact. `hist` is `null` if the device left it out to save space (rare) |
| `has_vehicles` | `true` if the report listed every vehicle. Fetch `/reports/{id}` or `/vehicles` to get them |

### `GET /reports/{id}`

One report, with its `vehicles` list filled in when `has_vehicles` is true.

### `GET /reports.csv`

The same filters as `/reports`, oldest first, all rows, for a range of at most 366 days. One
row per report, with each histogram band in its own column (`in_0_4`, `in_5_9`, … `in_80_up`,
then the same for `out_`).

### `POST /ingest`

Stores a report sent by hand or by a Particle webhook, as an alternative to the API's own
connection to the Particle Cloud. Needs the API key, and is disabled when no key is configured.

The body is JSON: either the Particle event (`{"event", "data", "coreid", "published_at"}`,
with `data` being the string the device published), or just the payload object itself. A
Particle webhook must have its **Request Format** set to **JSON**; the default, Web Form, is
rejected with a 422.

```json
{"id": 2842, "stored": true}
```

`stored: false` means the report was already stored, and `id` is the stored one. A report counts
as already stored if:

- it has the same device and `published_at` as a stored report, or
- the device clock was set and a stored report from the same device starts within 2 seconds of
  it and listened at least as long. If the new report listened longer (the device merged a
  publish it thought had failed), it replaces the stored one instead.

So sending a report twice is harmless, with one exception. A bare payload has no
`published_at`; the API uses the end of its window (`t` + `w`) instead. If the device clock
wasn't set (`"t": 0`), there is nothing fixed to match on, so each send is stored again. A
bare payload without `device_id` (or `coreid`) is filed under the device `"unknown"`.

`w` counts listening time only. For a bare payload that merges windows across low-mode sleeps,
`t` + `w` ends before the last window did, so `/vehicles` coverage can miss that report at the
start of a range and say `complete: true` when it isn't. Events with `published_at` aren't
affected.

Times in the event must fall between 2020-01-01 and one day after the API receives it. `t` may
also be 0 (clock not set). `w` and each vehicle offset in `veh` may be at most 366 days
(31,622,400 seconds). Anything else is rejected with a 422.

## Errors

Errors return a JSON body and an HTTP status:

| Status | Body | Cause |
|---|---|---|
| 401 | `{"error": "Missing or wrong API key"}` | |
| 403 | `{"error": "Ingest is disabled until API_KEY is set"}` | |
| 404 | `{"error": "No such report"}` | |
| 422 | `{"error": "from: expected ISO 8601 time, …"}` | A bad or out-of-range time, `from` not before `to`, a range over 366 days, or too many buckets |
| 422 | `{"detail": [{"loc": ["query", "limit"], "msg": "…"}]}` | A parameter out of range (FastAPI's standard validation format) |

## Examples

### Python: hourly 85th percentile for a week

```python
import requests

API = "http://<server>:8000/api/v1"
HEADERS = {"X-API-Key": "..."}

s = requests.get(f"{API}/summary", headers=HEADERS,
                 params={"from": "-7d", "interval": "1h", "fill": "true"}).json()
for b in s["buckets"]:
    a = b["all"]
    print(b["start"][:16], a["n"], a["per_hour"], a["p85"], a["percentiles"])
```

### Python: share of vehicles at 35 mph or more

```python
s = requests.get(f"{API}/summary", headers=HEADERS,
                 params={"from": "2026-12-01", "to": "2026-12-08", "interval": "total"}).json()
h = s["buckets"][0]["all"]["hist"]
over = sum(h[7:])          # bands 35-39 and up = 35 mph or more
print(f"{over / sum(h):.1%} at 35 mph or more")
```

Histogram bands are 5 mph wide, so thresholds must fall on a multiple of 5. For another
threshold, such as more than 10 mph over a 25 mph limit, use `/vehicles?min_mph=36` on periods
where `coverage.complete` is true.

### Excel or Google Sheets

- **Excel:** Data → From Web → paste
  `http://<server>:8000/api/v1/reports.csv?from=-7d&api_key=...`. Refresh to update.
- **Google Sheets** can't reach a server on a home network, so download the CSV first:
  open the same URL in a browser and import the file.

### curl: a traffic study for one day, by hour, as JSON

```sh
curl -s -H "X-API-Key: $KEY" \
  "$API/summary?from=2026-12-04&to=2026-12-05&interval=1h&fill=true" | jq '.buckets[] | {start, n: .all.n, p85: .all.p85}'
```

## Limits and accuracy

- **Granularity.** Reports are per window (5 minutes in normal mode). Individual vehicles exist
  only for windows with light traffic. Nothing is stored below that.
- **Speeds** are the radar's peak reading per vehicle, rounded to whole mph. The radar measures
  the speed component along its beam, so mounting it at an angle to the road reads low by the
  cosine of the angle (about 3 % at 15°).
- **Two vehicles close together** in the same direction, less than 1 second apart, count as
  one.
- **Runners and cyclists** faster than 5 mph count as vehicles if they're in the beam.
- **History** starts when the API was first deployed; earlier reports weren't stored.
- **Time** is set from the cellular network. If `clock_set` is `false`, `start` is estimated
  from the publish time, to within a few seconds.
