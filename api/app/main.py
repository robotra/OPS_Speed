"""OPS Speed API: stores every speed_survey report from the Boron and serves it.

Run with:  uvicorn --factory app.main:create_app_from_env
"""
import asyncio
import csv
import io
import logging
import os
import re
import secrets
import time
from collections import Counter
from contextlib import asynccontextmanager, closing, suppress
from dataclasses import dataclass
from datetime import datetime, timedelta
from typing import Literal, Optional
from zoneinfo import ZoneInfo

from fastapi import Depends, FastAPI, Header, HTTPException, Path, Query, Request
from fastapi.responses import JSONResponse, StreamingResponse
from pydantic import BaseModel, ConfigDict, Field
from starlette.exceptions import HTTPException as StarletteHTTPException

from .stats import HIST_LABELS, combine, fold
from .store import DIRS, EventError, Store, direction_of, parse_event
from .stream import ParticleStream

VERSION = "1.0.0"
log = logging.getLogger("ops_speed_api")


@dataclass
class Settings:
    db_path: str = "/data/ops_speed.db"
    tz: str = "UTC"
    api_key: str = ""
    particle_token: str = ""
    particle_event: str = "speed_survey"
    stream: bool = True

    @classmethod
    def from_env(cls):
        return cls(
            db_path=os.environ.get("DB_PATH", cls.db_path),
            tz=os.environ.get("TZ", cls.tz),
            # Trimmed: servers strip spaces around header values, so a padded key could never match
            # X-API-Key, and a key of only spaces would count as set.
            api_key=os.environ.get("API_KEY", "").strip(),
            particle_token=os.environ.get("PARTICLE_TOKEN", ""),
            particle_event=os.environ.get("PARTICLE_EVENT", cls.particle_event),
            stream=os.environ.get("STREAM", "1") not in ("0", "false", "no"),
        )


# ---------------------------------------------------------------------------
# Response models (these also drive the OpenAPI docs at /docs)
# ---------------------------------------------------------------------------
class DirectionReport(BaseModel):
    n: int = Field(description="Vehicles counted")
    p50: Optional[int] = Field(None, description="Median speed, mph (exact, from the device)")
    p85: Optional[int] = Field(None, description="85th-percentile speed, mph (exact, from the device)")
    max: Optional[int] = Field(None, description="Fastest vehicle, mph")
    hist: Optional[list[int]] = Field(
        None, description="17 counts in 5-mph bands: 0-4, 5-9, ... 75-79, 80+. Null if the device left it out")


class Vehicle(BaseModel):
    id: int
    time: datetime = Field(description="When the vehicle was first seen (to the second)")
    device_id: str
    direction: Literal["in", "out"] = Field(description="in: towards the sensor. out: away")
    mph: int = Field(description="Peak speed, whole mph")
    report_id: int


class Report(BaseModel):
    model_config = ConfigDict(populate_by_name=True)
    id: int
    device_id: str
    device_name: Optional[str] = None
    start: datetime = Field(description="Start of the listening window")
    end: datetime = Field(description="start + listen_s")
    published_at: datetime
    received_at: datetime
    listen_s: int = Field(description="Seconds the radar listened. 300 normal, 60 low mode; more after a failed publish")
    clock_set: bool = Field(description="False if the device clock wasn't set; start is then estimated")
    mode: Literal["normal", "low"]
    battery_pct: Optional[int] = None
    pack_v: Optional[float] = Field(None, description="Solar 2S pack voltage")
    lipo_v: Optional[float] = Field(None, description="The Boron's own LiPo voltage (firmware 3 and later)")
    rejected: int = Field(description="Detections too weak to count as vehicles")
    in_: DirectionReport = Field(alias="in", description="Towards the sensor")
    out: DirectionReport = Field(description="Away from the sensor")
    has_vehicles: bool = Field(description="True if the event listed every vehicle (light traffic)")
    vehicles: Optional[list[Vehicle]] = Field(
        None, description="Only in GET /reports/{id}, when has_vehicles is true")


class ReportPage(BaseModel):
    total: int = Field(description="Reports matching the filters")
    limit: int
    offset: int
    items: list[Report]


class Coverage(BaseModel):
    reports: int = Field(description="Reports whose listening window overlaps the range")
    reports_with_vehicles: int = Field(description="Reports whose event listed every vehicle")
    complete: bool = Field(description="True if every report whose window overlaps the range listed its vehicles, "
                                       "so `total` is every vehicle counted. False: busy periods were sent as "
                                       "summaries only")


class VehiclePage(BaseModel):
    total: int
    limit: int
    offset: int
    coverage: Coverage
    items: list[Vehicle]


class DirectionStats(BaseModel):
    n: int
    per_hour: Optional[float] = Field(None, description="n x 3600 / listen_s: flow rate while the radar was listening")
    p50: Optional[int] = None
    p85: Optional[int] = None
    max: Optional[int] = None
    hist: list[int] = Field(description="17 counts in 5-mph bands: 0-4, 5-9, ... 75-79, 80+")
    percentiles: Optional[Literal["exact", "estimated"]] = Field(
        None, description="exact: from individual vehicle speeds, or a single report's own figures. "
                          "estimated: from merged 5-mph bands, about +/-2 mph")


class SummaryBucket(BaseModel):
    model_config = ConfigDict(populate_by_name=True)
    start: datetime
    end: datetime
    reports: int
    listen_s: int
    rejected: int
    battery_min_pct: Optional[int] = None
    in_: DirectionStats = Field(alias="in")
    out: DirectionStats
    all: DirectionStats


class Summary(BaseModel):
    model_config = ConfigDict(populate_by_name=True)
    from_: datetime = Field(alias="from")
    to: datetime
    interval: str
    timezone: str
    device_id: Optional[str] = None
    buckets: list[SummaryBucket]


class Device(BaseModel):
    device_id: str
    name: Optional[str] = None
    reports: int
    first_report: datetime
    last_report: datetime
    last_battery_pct: Optional[int] = None
    last_pack_v: Optional[float] = None
    last_lipo_v: Optional[float] = None
    last_mode: Literal["normal", "low"]


class StreamStatus(BaseModel):
    enabled: bool
    connected: bool = False
    events_received: int = 0
    last_event_at: Optional[datetime] = None
    last_error: Optional[str] = None


class Health(BaseModel):
    status: Literal["ok"]
    version: str
    reports: int
    last_report_at: Optional[datetime] = None
    auth_required: bool
    stream: StreamStatus


class IngestResult(BaseModel):
    id: int
    stored: bool = Field(description="False if this event was already stored")


# ---------------------------------------------------------------------------
# Time handling
# ---------------------------------------------------------------------------
INTERVALS = {"5m": 300, "15m": 900, "1h": 3600, "1d": 86400, "1w": 604800}
RELATIVE = re.compile(r"^-(\d{1,12})([mhdw])$")   # longer: not relative, rejected as a bad time
UNIT_S = {"m": 60, "h": 3600, "d": 86400, "w": 604800}
MAX_FILL_BUCKETS = 10000         # /summary: most buckets in one response (any interval but total)
MAX_RANGE_DAYS = 366             # /summary, /reports.csv, /vehicles.csv: longest from-to range
MAX_TIME_MS = 4102444800000      # 2100-01-01T00:00:00Z; times run from 1970-01-01 up to this


def parse_time(value, default_ms, tz, name):
    """ISO 8601 (no offset = server time zone), Unix seconds, 'now', or relative like -24h / -7d."""
    if value is None or value == "":
        return default_ms
    s = value.strip()
    now_ms = int(time.time() * 1000)
    m = RELATIVE.match(s)
    if s == "now":
        ms = now_ms
    elif m:
        ms = now_ms - int(m.group(1)) * UNIT_S[m.group(2)] * 1000
    elif re.fullmatch(r"\d+(\.\d+)?", s) and not re.fullmatch(r"\d{8}", s):   # 8 digits: basic ISO date
        secs = float(s)
        if not 0 <= secs <= MAX_TIME_MS / 1000:          # also rejects inf from a huge number
            raise HTTPException(422, f"{name}: Unix seconds out of range (1970 to 2099); got {value!r}")
        ms = int(secs * 1000)
    else:
        try:
            dt = datetime.fromisoformat(s.replace("Z", "+00:00"))
            if dt.tzinfo is None:
                dt = dt.replace(tzinfo=tz)
            ms = int(dt.timestamp() * 1000)
        except ValueError:
            raise HTTPException(422, f"{name}: expected ISO 8601 time, Unix seconds, 'now' or e.g. -24h; "
                                     f"got {value!r}")
        except (OverflowError, OSError):
            ms = -1                                       # reported as out of range below
    if not 0 <= ms <= MAX_TIME_MS:
        raise HTTPException(422, f"{name}: time out of range (1970 to 2099); got {value!r}")
    return ms


def bucket_start(ms, interval, tz):
    dt = datetime.fromtimestamp(ms / 1000, tz)
    if interval in ("1d", "1w"):
        # fold=0: where the clocks go back over midnight, the first 00:00 starts the day
        midnight = dt.replace(hour=0, minute=0, second=0, microsecond=0, fold=0)
        if interval == "1d":
            return midnight
        return midnight - timedelta(days=dt.weekday())          # weeks start Monday
    # Step back from the instant itself, not forward from midnight, so the second 01:xx hour on the
    # night the clocks go back keeps its own buckets (fold=1). Every DST shift is a multiple of 15 min.
    step = INTERVALS[interval]
    secs = dt.hour * 3600 + dt.minute * 60 + dt.second
    return datetime.fromtimestamp(ms // 1000 - secs % step, tz)


def bucket_next(b, interval, tz):
    if interval in ("1d", "1w"):
        return b + timedelta(days=1 if interval == "1d" else 7)  # wall-clock: stays on local midnight
    return datetime.fromtimestamp(b.timestamp() + INTERVALS[interval], tz)


# ---------------------------------------------------------------------------
# App
# ---------------------------------------------------------------------------
DESCRIPTION = """
Speed-survey data from the OPS243 radar and Particle Boron.

The Boron publishes one **report** per listening window (5 minutes in normal mode,
1 minute in low-battery mode). Each report has, for each direction, the vehicle count,
median and 85th-percentile speed, top speed and a histogram in 5-mph bands. This API
stores every report and serves them raw (`/reports`) or rolled up into time buckets
(`/summary`).

Full documentation: `docs/api.md` in the OPS_Speed repository.
"""


def create_app(settings: Settings, stream_api="https://api.particle.io"):
    tz = ZoneInfo(settings.tz)
    store = Store(settings.db_path)

    def store_event(body, source):
        row = parse_event(body, source, log_warn=log.warning)
        rid, inserted = store.insert(row)
        if inserted:
            log.info("stored report %d from %s: %d in, %d out", rid, row["device_id"], row["in_n"], row["out_n"])
        return rid, inserted

    def on_stream_event(body):
        try:
            store_event(body, "stream")
        except EventError as e:
            log.info("ignored event: %s", e)
        except Exception:
            log.exception("failed to store event")

    stream = None
    if settings.stream and settings.particle_token:
        stream = ParticleStream(settings.particle_token, settings.particle_event, on_stream_event, api=stream_api)

    @asynccontextmanager
    async def lifespan(app):
        task = asyncio.create_task(stream.run()) if stream else None
        if not stream:
            log.warning("Particle event stream disabled (no PARTICLE_TOKEN or STREAM=0); use POST /api/v1/ingest")
        yield
        if task:
            task.cancel()
            with suppress(asyncio.CancelledError):
                await task

    # Built-in OpenTelemetry hooks off: not used here, and they break with some opentelemetry-api versions.
    app = FastAPI(title="OPS Speed API", version=VERSION, description=DESCRIPTION, lifespan=lifespan,
                  telemetry={"tracing": False, "metrics": False, "logs": False, "operation_spans": False})
    app.state.store = store
    app.state.stream = stream

    def iso(ms):
        return datetime.fromtimestamp(ms / 1000, tz) if ms is not None else None

    def name_of(device_id):
        return stream.device_names.get(device_id) if stream else None

    def require_key(x_api_key: Optional[str] = Header(None, description="API key (or ?api_key=)"),
                    api_key: Optional[str] = Query(None, include_in_schema=False)):
        if not settings.api_key:
            return
        given = x_api_key or api_key or ""
        if not secrets.compare_digest(given.encode(), settings.api_key.encode()):
            raise HTTPException(401, "Missing or wrong API key", headers={"WWW-Authenticate": "ApiKey"})

    def vehicle_model(v):
        return Vehicle(id=v["id"], time=iso(v["time_ms"]), device_id=v["device_id"],
                       direction="out" if v["mph"] < 0 else "in", mph=abs(v["mph"]), report_id=v["report_id"])

    def report_model(r, with_vehicles=False):
        return Report(
            id=r["id"], device_id=r["device_id"], device_name=name_of(r["device_id"]),
            start=iso(r["start_ms"]), end=iso(r["start_ms"] + r["listen_s"] * 1000),
            published_at=iso(r["published_ms"]), received_at=iso(r["received_ms"]),
            listen_s=r["listen_s"], clock_set=bool(r["clock_set"]), mode=r["mode"],
            battery_pct=r["battery_pct"], pack_v=r["pack_mv"] / 1000 if r["pack_mv"] else None,
            lipo_v=r["lipo_mv"] / 1000 if r["lipo_mv"] else None,
            rejected=r["rejected"],
            in_=DirectionReport(**direction_of(r, "in")), out=DirectionReport(**direction_of(r, "out")),
            has_vehicles=bool(r["has_vehicles"]),
            vehicles=[vehicle_model(v) for v in store.report_vehicles(r["id"])]
            if with_vehicles and r["has_vehicles"] else None,
        )

    def time_range(from_, to, default_span_s, max_days=None):
        now_ms = int(time.time() * 1000)
        to_ms = parse_time(to, now_ms, tz, "to")
        from_ms = parse_time(from_, max(to_ms - default_span_s * 1000, 0), tz, "from")
        if from_ms >= to_ms:
            raise HTTPException(422, "from must be before to")
        if max_days is not None and to_ms - from_ms > max_days * 86400 * 1000:
            raise HTTPException(422, f"Range too long: at most {max_days} days for this endpoint")
        return from_ms, to_ms

    FROM_DOC = "Start (inclusive). ISO 8601, Unix seconds, 'now' or relative (-24h, -7d). Default: 24 h before `to`"
    TO_DOC = "End (exclusive). Same forms as `from`. Default: now"

    @app.get("/api/v1/health", response_model=Health, tags=["status"],
             summary="Service status (no API key needed)")
    def health():
        n, last_ms = store.stats()
        s = StreamStatus(enabled=stream is not None)
        if stream:
            s = StreamStatus(enabled=True, connected=stream.connected, events_received=stream.events,
                             last_event_at=iso(stream.last_event_ms), last_error=stream.last_error)
        return Health(status="ok", version=VERSION, reports=n, last_report_at=iso(last_ms),
                      auth_required=bool(settings.api_key), stream=s)

    @app.get("/api/v1/devices", response_model=list[Device], tags=["data"], dependencies=[Depends(require_key)],
             summary="Devices that have sent reports")
    def devices():
        return [Device(device_id=d["device_id"], name=name_of(d["device_id"]), reports=d["reports"],
                       first_report=iso(d["first_ms"]), last_report=iso(d["last_ms"]),
                       last_battery_pct=d["last_battery_pct"],
                       last_pack_v=d["last_pack_mv"] / 1000 if d["last_pack_mv"] else None,
                       last_lipo_v=d["last_lipo_mv"] / 1000 if d["last_lipo_mv"] else None,
                       last_mode=d["last_mode"]) for d in store.devices()]

    @app.get("/api/v1/reports", response_model=ReportPage, response_model_by_alias=True, tags=["data"],
             dependencies=[Depends(require_key)], summary="Raw reports, one per listening window")
    def reports(
        from_: Optional[str] = Query(None, alias="from", description=FROM_DOC),
        to: Optional[str] = Query(None, description=TO_DOC),
        device_id: Optional[str] = Query(None, description="Only this device"),
        limit: int = Query(100, ge=1, le=1000),
        offset: int = Query(0, ge=0),
        order: Literal["newest", "oldest"] = "newest",
    ):
        from_ms, to_ms = time_range(from_, to, 86400)
        rows = store.reports(device_id, from_ms, to_ms, limit, offset, newest_first=order == "newest")
        return ReportPage(total=store.count(device_id, from_ms, to_ms), limit=limit, offset=offset,
                          items=[report_model(r) for r in rows])

    @app.get("/api/v1/reports.csv", tags=["data"], dependencies=[Depends(require_key)],
             summary="Raw reports as CSV, oldest first",
             response_class=StreamingResponse, responses={200: {"content": {"text/csv": {}}}})
    def reports_csv(
        from_: Optional[str] = Query(None, alias="from", description=FROM_DOC),
        to: Optional[str] = Query(None, description=TO_DOC),
        device_id: Optional[str] = Query(None, description="Only this device"),
    ):
        from_ms, to_ms = time_range(from_, to, 86400, MAX_RANGE_DAYS)
        head = ["id", "device_id", "device_name", "start", "end", "published_at", "listen_s", "clock_set", "mode",
                "battery_pct", "pack_v", "lipo_v", "rejected", "has_vehicles"]
        for d in DIRS:
            head += [f"{d}_n", f"{d}_p50", f"{d}_p85", f"{d}_max"] + [f"{d}_{lbl}" for lbl in HIST_LABELS]

        def gen():
            buf = io.StringIO()
            w = csv.writer(buf)

            def flush():
                out = buf.getvalue()
                buf.seek(0)
                buf.truncate()
                return out

            w.writerow(head)
            yield flush()
            # Read the rows as they're sent, not all at once; closing() releases the connection.
            with closing(store.iter_reports(device_id, from_ms, to_ms)) as rows:
                for r in rows:
                    m = report_model(r)
                    line = [m.id, m.device_id, m.device_name or "", m.start.isoformat(), m.end.isoformat(),
                            m.published_at.isoformat(), m.listen_s, int(m.clock_set), m.mode,
                            m.battery_pct if m.battery_pct is not None else "", m.pack_v or "", m.lipo_v or "", m.rejected,
                            int(m.has_vehicles)]
                    for s in (m.in_, m.out):
                        line += [s.n, s.p50 if s.p50 is not None else "", s.p85 if s.p85 is not None else "",
                                 s.max if s.max is not None else ""]
                        line += s.hist if s.hist else [""] * len(HIST_LABELS)
                    w.writerow(line)
                    yield flush()

        fname = f"ops_speed_{datetime.fromtimestamp(from_ms / 1000, tz):%Y%m%d}.csv"
        return StreamingResponse(gen(), media_type="text/csv",
                                 headers={"Content-Disposition": f'attachment; filename="{fname}"'})

    @app.get("/api/v1/reports/{report_id}", response_model=Report, response_model_by_alias=True, tags=["data"],
             dependencies=[Depends(require_key)], summary="One report")
    def report(report_id: int = Path(ge=1)):
        r = store.get(report_id)
        if not r:
            raise HTTPException(404, "No such report")
        return report_model(r, with_vehicles=True)

    def vehicle_filters(from_, to, device_id, direction, min_mph, max_mph, max_days=None):
        from_ms, to_ms = time_range(from_, to, 86400, max_days)
        return dict(device=device_id, from_ms=from_ms, to_ms=to_ms,
                    direction=None if direction == "both" else direction, min_mph=min_mph, max_mph=max_mph)

    def coverage(f):
        with_v, total = store.coverage(f["device"], f["from_ms"], f["to_ms"])
        return Coverage(reports=total, reports_with_vehicles=with_v, complete=with_v == total)

    @app.get("/api/v1/vehicles", response_model=VehiclePage, tags=["data"], dependencies=[Depends(require_key)],
             summary="Individual vehicles, where the device sent them")
    def vehicles(
        from_: Optional[str] = Query(None, alias="from", description=FROM_DOC),
        to: Optional[str] = Query(None, description=TO_DOC),
        device_id: Optional[str] = Query(None, description="Only this device"),
        direction: Literal["in", "out", "both"] = "both",
        min_mph: Optional[int] = Query(None, ge=0, description="Only vehicles at or above this speed"),
        max_mph: Optional[int] = Query(None, ge=0, description="Only vehicles at or below this speed"),
        limit: int = Query(1000, ge=1, le=10000),
        offset: int = Query(0, ge=0),
        order: Literal["newest", "oldest"] = "newest",
    ):
        f = vehicle_filters(from_, to, device_id, direction, min_mph, max_mph)
        rows = store.vehicles(**f, limit=limit, offset=offset, newest_first=order == "newest")
        return VehiclePage(total=store.vehicle_count(**f), limit=limit, offset=offset, coverage=coverage(f),
                           items=[vehicle_model(v) for v in rows])

    @app.get("/api/v1/vehicles.csv", tags=["data"], dependencies=[Depends(require_key)],
             summary="Individual vehicles as CSV, oldest first",
             response_class=StreamingResponse, responses={200: {"content": {"text/csv": {}}}})
    def vehicles_csv(
        from_: Optional[str] = Query(None, alias="from", description=FROM_DOC),
        to: Optional[str] = Query(None, description=TO_DOC),
        device_id: Optional[str] = Query(None, description="Only this device"),
        direction: Literal["in", "out", "both"] = "both",
        min_mph: Optional[int] = Query(None, ge=0),
        max_mph: Optional[int] = Query(None, ge=0),
    ):
        f = vehicle_filters(from_, to, device_id, direction, min_mph, max_mph, MAX_RANGE_DAYS)

        def gen():
            buf = io.StringIO()
            w = csv.writer(buf)

            def flush():
                out = buf.getvalue()
                buf.seek(0)
                buf.truncate()
                return out

            w.writerow(["id", "time", "device_id", "direction", "mph", "report_id"])
            yield flush()
            with closing(store.iter_vehicles(**f)) as rows:
                for v in rows:
                    m = vehicle_model(v)
                    w.writerow([m.id, m.time.isoformat(), m.device_id, m.direction, m.mph, m.report_id])
                    yield flush()

        fname = f"ops_vehicles_{datetime.fromtimestamp(f['from_ms'] / 1000, tz):%Y%m%d}.csv"
        return StreamingResponse(gen(), media_type="text/csv",
                                 headers={"Content-Disposition": f'attachment; filename="{fname}"'})

    @app.get("/api/v1/summary", response_model=Summary, response_model_by_alias=True, tags=["data"],
             dependencies=[Depends(require_key)], summary="Reports rolled up into time buckets")
    def summary(
        from_: Optional[str] = Query(None, alias="from", description=FROM_DOC),
        to: Optional[str] = Query(None, description=TO_DOC),
        interval: Literal["5m", "15m", "1h", "1d", "1w", "total"] = Query(
            "1h", description="Bucket size, aligned to the server's local clock. `total`: one bucket for the range"),
        device_id: Optional[str] = Query(None, description="Only this device"),
        fill: bool = Query(False, description="Include empty buckets (reports = 0), for charting"),
    ):
        from_ms, to_ms = time_range(from_, to, 86400, MAX_RANGE_DAYS)
        if interval != "total" and (to_ms - from_ms) / 1000 / INTERVALS[interval] > MAX_FILL_BUCKETS:
            raise HTTPException(422, f"Too many buckets: at most {MAX_FILL_BUCKETS}. Use a larger interval "
                                     f"or a shorter range")

        # Buckets are keyed on their start as a timestamp. Aware datetimes compare equal across the
        # repeated hour when the clocks go back (01:00 EDT == 01:00 EST), timestamps don't.
        if interval == "total":
            bounds = {from_ms / 1000: (iso(from_ms), iso(to_ms))}
            key_of = lambda ms: from_ms / 1000
        else:
            bounds = {}

            def key_of(ms):
                b = bucket_start(ms, interval, tz)
                k = b.timestamp()
                if k not in bounds:
                    bounds[k] = (b, bucket_next(b, interval, tz))
                return k

            if fill:
                b = bucket_start(from_ms, interval, tz)
                while b.timestamp() * 1000 < to_ms:
                    nb = bucket_next(b, interval, tz)
                    bounds[b.timestamp()] = (b, nb)
                    b = nb

        # Each bucket keeps running totals (fold, speed counts), not every report, so memory doesn't
        # grow with the number of reports or devices.
        def new_acc():
            return {"reports": 0, "listen_s": 0, "rejected": 0, "battery": None, "in": None, "out": None,
                    "all": None, "in_speeds": Counter(), "out_speeds": Counter(),
                    "in_complete": True, "out_complete": True}

        acc = {k: new_acc() for k in bounds}
        # Read the reports one at a time rather than all at once.
        with closing(store.iter_reports(device_id, from_ms, to_ms, speeds=True)) as rows:
            for r in rows:
                k = key_of(r["start_ms"])
                a = acc.get(k)
                if a is None:
                    a = acc[k] = new_acc()
                a["reports"] += 1
                a["listen_s"] += r["listen_s"]
                a["rejected"] += r["rejected"]
                if r["battery_pct"] is not None:
                    a["battery"] = r["battery_pct"] if a["battery"] is None else min(a["battery"], r["battery_pct"])
                listed = None
                if r["has_vehicles"]:
                    listed = [int(m) for m in r["speeds"].split(",")] if r["speeds"] else []
                for d in DIRS:
                    part = direction_of(r, d)
                    a[d] = fold(a[d], part)
                    a["all"] = fold(a["all"], part)
                    if r[f"{d}_n"]:
                        if listed is None:
                            a[f"{d}_complete"] = False
                        else:
                            a[f"{d}_speeds"].update(abs(m) for m in listed if (m < 0) == (d == "out"))

        buckets = []
        for k, a in sorted(acc.items()):
            start, end = bounds[k]
            ls = a["listen_s"]
            buckets.append(SummaryBucket(
                start=start, end=end, reports=a["reports"], listen_s=ls, rejected=a["rejected"],
                battery_min_pct=a["battery"],
                in_=DirectionStats(**combine([a["in"]], ls, a["in_speeds"] if a["in_complete"] else None)),
                out=DirectionStats(**combine([a["out"]], ls, a["out_speeds"] if a["out_complete"] else None)),
                all=DirectionStats(**combine([a["all"]], ls,
                                             a["in_speeds"] + a["out_speeds"]
                                             if a["in_complete"] and a["out_complete"] else None)),
            ))
        return Summary(from_=iso(from_ms), to=iso(to_ms), interval=interval, timezone=settings.tz,
                       device_id=device_id, buckets=buckets)

    @app.post("/api/v1/ingest", response_model=IngestResult, tags=["ingest"],
              summary="Store a report sent by a Particle webhook or by hand",
              responses={401: {"description": "Missing or wrong API key"},
                         403: {"description": "Ingest disabled because no API_KEY is configured"},
                         422: {"description": "Not a speed_survey v2 event"}})
    async def ingest(request: Request, x_api_key: Optional[str] = Header(None),
                     api_key: Optional[str] = Query(None, include_in_schema=False)):
        if not settings.api_key:
            raise HTTPException(403, "Ingest is disabled until API_KEY is set")
        require_key(x_api_key, api_key)
        try:
            body = await request.json()
        except ValueError:
            raise HTTPException(422, "Body is not JSON")
        try:
            rid, inserted = await asyncio.to_thread(store_event, body, "ingest")
        except EventError as e:
            raise HTTPException(422, str(e))
        return IngestResult(id=rid, stored=inserted)

    @app.exception_handler(StarletteHTTPException)
    async def http_error(request, exc):
        return JSONResponse({"error": exc.detail}, status_code=exc.status_code, headers=exc.headers)

    return app


def create_app_from_env():
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(name)s: %(message)s")
    return create_app(Settings.from_env())
