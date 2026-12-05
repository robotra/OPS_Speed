# OPS Speed API: server

A small web service that stores every `speed_survey` report the Boron publishes and serves
the data over HTTP. How to use the API is in [`../docs/api.md`](../docs/api.md); this page is
about running it.

```
Boron --publish--> Particle Cloud --event stream--> ops-speed-api --> SQLite (data/ops_speed.db)
                                                          |
                                     clients <-- JSON / CSV on port 8000
```

- **FastAPI** (Python 3.13), served by uvicorn, in Docker.
- **SQLite** database in `data/`: one table of reports, one of individual vehicles.
- **Receives events itself.** It keeps a connection open to the Particle Cloud's event stream,
  so it needs no public URL and works on a home network. It runs separately from Node-RED;
  both receive every event.

## Files

| Path | What it is |
|---|---|
| `app/main.py` | Endpoints, response models, time handling |
| `app/store.py` | Database schema, event parsing and validation |
| `app/stats.py` | Percentiles and histogram merging |
| `app/stream.py` | Particle event-stream client (reconnects with backoff) |
| `tests/test_api.py` | Tests, including a fake Particle stream |
| `Dockerfile`, `docker-compose.yml` | Container build and service definition |
| `api.env.example` | Settings template. Copy to `api.env` (git-ignored) |

## Deploy (Docker Compose)

On the server, with Docker installed:

```sh
mkdir -p ~/ops-speed-api && cd ~/ops-speed-api
# copy this folder here (git clone, scp or rsync), then:
cp api.env.example api.env
chmod 600 api.env
nano api.env              # set PARTICLE_TOKEN and API_KEY (see below)
mkdir -p data && sudo chown -R 1000:1000 data
docker compose up -d --build
curl http://localhost:8000/api/v1/health
```

The container runs as uid 1000, so `data/` must belong to that uid. If it's missing, Docker
creates it owned by root and the service can't open its database (it restarts over and over). `-R` also
fixes the database files left by an install that ran as root; without it the API starts but can't
store anything.

The compose file caps the container at 512 MB of memory. `/summary` and the CSV exports read
reports one at a time and keep running totals per bucket, so a year of data uses well under that.

The interactive docs are at `http://<server>:8000/docs`.

### Settings (`api.env` and `docker-compose.yml`)

| Variable | Default | Meaning |
|---|---|---|
| `PARTICLE_TOKEN` | none | Particle access token that can read the account's events. Without it the event stream is off and only `POST /ingest` adds data |
| `PARTICLE_EVENT` | `speed_survey` | Event name prefix to subscribe to |
| `API_KEY` | none | Clients send it as `X-API-Key`. If empty, reading needs no key and `POST /ingest` is disabled |
| `TZ` | `UTC` (`America/New_York` in the compose file) | Time zone for times in responses and for `1h`/`1d`/`1w` buckets |
| `DB_PATH` | `/data/ops_speed.db` | Database file inside the container |
| `STREAM` | `1` | `0` turns the event stream off, for example on a test copy |

To make an API key:

```sh
python3 -c "import secrets; print(secrets.token_urlsafe(24))"
```

To make a Particle token that doesn't expire, use either the Particle CLI
(`particle token create --never-expires`) or an OAuth client from the Particle Console:

```sh
curl -u "CLIENT_ID:CLIENT_SECRET" -d grant_type=client_credentials -d expires_in=0 \
     https://api.particle.io/oauth/token
```

The same token can be shared with Node-RED (`~/node-red/particle.env`).

## Operating it

| Task | Command (in `~/ops-speed-api`) |
|---|---|
| Status | `curl -s localhost:8000/api/v1/health` |
| Logs | `docker logs -f ops-speed-api` |
| Restart | `docker compose restart` |
| Update after changing code | `docker compose up -d --build` |
| Stop | `docker compose down` (data in `data/` is kept) |

The log shows a line for each stored report (`stored report 2841 from e00f…: 14 in, 0 out`), and
for each reconnect of the event stream.

### Backups

All data is in `data/ops_speed.db`. To take a consistent copy while it's running (inside the
container, so it needs no `sqlite3` on the server and runs as the database's owner):

```sh
docker exec ops-speed-api python -c "import sqlite3, sys; d = sqlite3.connect(sys.argv[1]); sqlite3.connect('/data/ops_speed.db').backup(d); d.close()" /data/backup-$(date +%F).db
```

The copy is written to `data/backup-YYYY-MM-DD.db`. Copy it somewhere off the server.

Each device adds about 9,000 reports a month: a few MB a month, including vehicles.

### If reports stop arriving

1. `curl localhost:8000/api/v1/health`. If `stream.connected` is `false`, `stream.last_error`
   says why: `HTTP 401 (bad token)` means the token was revoked or expired.
2. If the stream is connected, check the device in the Particle Console (Events tab). If nothing
   is published there, the problem is on the device: power, signal or radar.
3. While the API was down, events weren't stored: the Particle Cloud doesn't keep them for
   later. Node-RED's dashboard, if it was running, still has its 15-minute summaries.

### Access from outside the home network

The service is meant for a local network. Before exposing port 8000 to the internet, set an
`API_KEY` and put it behind HTTPS, for example with a Cloudflare Tunnel or a reverse proxy such
as Caddy. Otherwise the key travels in clear text.

## Development

Run the tests in a throwaway container (from this folder):

```sh
docker run --rm -v "$PWD:/src:ro" python:3.13-slim sh -c \
  'cp -r /src /w && cd /w && pip install -q -r requirements-dev.txt && python -m pytest -q'
```

Or locally with Python 3.11+: `pip install -r requirements-dev.txt && python -m pytest`. Use
`python -m pytest`, not plain `pytest`: it puts this folder on the import path so the tests can
import `app`.

To run it locally without the device, set `STREAM=0` and an `API_KEY`, then post events to
`/api/v1/ingest`. The tests' `event()` helper shows the format.

Package versions are pinned in `requirements.txt` to the ones the tests passed with. FastAPI's
built-in OpenTelemetry hooks are turned off in `create_app()` because some `opentelemetry-api`
releases break them, and the service doesn't use them.

### Database schema

`reports`: one row per event. Each direction's figures are in `in_*` / `out_*` columns, with
the histogram as a JSON array. The event as received is in `raw`, so nothing is lost if the
parsing changes later. `(device_id, published_ms)` is unique, which makes re-sent events
harmless. A bare payload posted to `/ingest` has no `published_at`; its `published_ms` is the
window end, `(t + w) * 1000`, or the time received if the device clock wasn't set (`t` = 0).

A report with the clock set that starts within 2 s of an earlier report from the same device
is the same batch sent again (the device merges a publish it thought had failed into the next
one). The longer one is kept: a longer new report deletes the earlier one and its vehicles; a
shorter or equal one is ignored.

`vehicles`: one row per vehicle, from events that listed them (`reports.has_vehicles = 1`). The
speed `mph` is signed: positive towards the sensor, negative away.
