"""SQLite storage for speed_survey reports, and parsing of Particle events."""
import json
import sqlite3
import time
from contextlib import closing
from datetime import datetime
from pathlib import Path

from .stats import HIST_BINS, pad_hist

SCHEMA = """
CREATE TABLE IF NOT EXISTS reports (
    id            INTEGER PRIMARY KEY,
    device_id     TEXT    NOT NULL,
    published_ms  INTEGER NOT NULL,   -- Particle published_at
    received_ms   INTEGER NOT NULL,   -- when this service stored it
    start_ms      INTEGER NOT NULL,   -- start of the listening window
    listen_s      INTEGER NOT NULL,   -- seconds the radar listened
    clock_set     INTEGER NOT NULL,   -- 0: device clock wasn't set; start estimated from published_ms
    mode          TEXT    NOT NULL,   -- normal | low
    battery_pct   INTEGER,
    pack_mv       INTEGER,            -- Solar 2S pack
    lipo_mv       INTEGER,            -- the Boron's own LiPo ("lv", firmware 3 and later)
    rejected      INTEGER NOT NULL,
    in_n  INTEGER NOT NULL, in_p50  INTEGER, in_p85  INTEGER, in_max  INTEGER, in_hist  TEXT,
    out_n INTEGER NOT NULL, out_p50 INTEGER, out_p85 INTEGER, out_max INTEGER, out_hist TEXT,
    has_vehicles  INTEGER NOT NULL,   -- 1: the event listed every vehicle (see the vehicles table)
    source        TEXT    NOT NULL,   -- stream | ingest
    raw           TEXT    NOT NULL,   -- the event exactly as received
    UNIQUE (device_id, published_ms)
);
CREATE INDEX IF NOT EXISTS reports_start ON reports (start_ms);
CREATE INDEX IF NOT EXISTS reports_device_start ON reports (device_id, start_ms);

-- Individual vehicles, from reports whose event included "veh" (light traffic).
CREATE TABLE IF NOT EXISTS vehicles (
    id         INTEGER PRIMARY KEY,
    report_id  INTEGER NOT NULL REFERENCES reports (id) ON DELETE CASCADE,
    device_id  TEXT    NOT NULL,
    time_ms    INTEGER NOT NULL,      -- when first seen (report start + offset)
    mph        INTEGER NOT NULL       -- peak speed, signed: + towards the sensor, - away
);
CREATE INDEX IF NOT EXISTS vehicles_time ON vehicles (time_ms);
CREATE INDEX IF NOT EXISTS vehicles_report ON vehicles (report_id);
"""

# (name, type) of report columns added after the first release, oldest first.
ADDED_REPORT_COLUMNS = (("lipo_mv", "INTEGER"),)

DIRS = ("in", "out")

# Report columns the endpoints read. `raw` is left out: it is large and only kept for re-parsing.
REPORT_COLS = ("id, device_id, published_ms, received_ms, start_ms, listen_s, clock_set, mode, battery_pct, pack_mv, lipo_mv, "
               "rejected, in_n, in_p50, in_p85, in_max, in_hist, out_n, out_p50, out_p85, out_max, out_hist, "
               "has_vehicles, source")
VEHICLE_COLS = "id, report_id, device_id, time_ms, mph"

# Event times must fall between this and a day after the event is received.
MIN_EVENT_MS = 1577836800000          # 2020-01-01T00:00:00Z
MAX_AHEAD_MS = 86400 * 1000
# Longest listening time (w) and vehicle offset in one report. Even a batch merged over a
# months-long outage stays under this; larger values are rejected so a stored time can't overflow.
MAX_SPAN_S = 366 * 86400

# A report whose clock was set, from the same device, starting within this of an earlier one, is the same
# batch republished after a publish the device thought had failed. The longer one is kept.
SAME_BATCH_MS = 2000


class EventError(ValueError):
    """The event isn't a usable speed_survey v2 report."""


def parse_iso_ms(s):
    try:
        return int(datetime.fromisoformat(str(s).replace("Z", "+00:00")).timestamp() * 1000)
    except (ValueError, OverflowError, OSError):
        raise EventError(f"published_at is not an ISO 8601 time: {s!r}")


def _check_time(ms, name, now_ms):
    if not MIN_EVENT_MS <= ms <= now_ms + MAX_AHEAD_MS:
        raise EventError(f"{name} is outside 2020-01-01 to one day from now")


# Any integer in an event must be at most this in size, so it fits SQLite's 64-bit INTEGER even
# when summed over millions of rows.
MAX_INT = 10 ** 12


def _int(v, name, lo=None, optional=False):
    if v is None and optional:
        return None
    if isinstance(v, bool) or not isinstance(v, (int, float)) or (isinstance(v, float) and not v.is_integer()):
        raise EventError(f"{name} must be an integer")
    v = int(v)
    if abs(v) > MAX_INT:
        raise EventError(f"{name} is out of range")
    if lo is not None and v < lo:
        raise EventError(f"{name} must be >= {lo}")
    return v


def _direction(d, name):
    empty = {"n": 0, "p50": None, "p85": None, "max": None, "hist": None}
    if d is None:
        return empty
    if not isinstance(d, dict):
        raise EventError(f"{name} must be an object")
    n = _int(d.get("n", 0), f"{name}.n", 0)
    if n == 0:
        return empty
    hist = d.get("h")
    if hist is not None:
        if not isinstance(hist, list) or len(hist) > HIST_BINS:
            raise EventError(f"{name}.h must be a list of at most {HIST_BINS} counts")
        hist = pad_hist([_int(c, f"{name}.h", 0) for c in hist])
    return {
        "n": n,
        "p50": _int(d.get("p50"), f"{name}.p50", 0, optional=True),
        "p85": _int(d.get("p85"), f"{name}.p85", 0, optional=True),
        "max": _int(d.get("max"), f"{name}.max", 0, optional=True),
        "hist": hist,
    }


def _vehicles(v, expected, log_warn):
    """The optional "veh" list: [[offset_s, signed_mph], ...]. None if absent or unusable."""
    if v is None:
        return None
    if not isinstance(v, list):
        raise EventError("veh must be a list")
    out = []
    for item in v:
        if not isinstance(item, list) or len(item) != 2:
            raise EventError("veh entries must be [offset_s, signed_mph]")
        off = _int(item[0], "veh offset", 0)
        if off > MAX_SPAN_S:
            raise EventError(f"veh offset must be at most {MAX_SPAN_S} s (366 days)")
        out.append((off, _int(item[1], "veh speed")))
    if len(out) != expected:
        log_warn(f"veh has {len(out)} vehicles but in.n + out.n = {expected}; vehicle list not stored")
        return None
    return out


def parse_event(body, source, now_ms=None, log_warn=lambda msg: None):
    """Turn a Particle event ({data, coreid, published_at, ...}) into a row dict.

    `data` may be the payload string as published, or already-parsed JSON. A bare
    payload (no envelope) is also accepted, with `device_id` optional.
    """
    if not isinstance(body, dict):
        raise EventError("body must be a JSON object")
    data = body.get("data", body)
    if isinstance(data, str):
        try:
            data = json.loads(data)
        except ValueError:
            raise EventError("data is not JSON")
    if not isinstance(data, dict) or data.get("v") != 2 or not ("in" in data or "out" in data):
        raise EventError("not a speed_survey v2 payload")
    if data.get("test"):
        raise EventError("test event (\"test\":1), not stored")

    now_ms = now_ms if now_ms is not None else int(time.time() * 1000)
    t = _int(data.get("t", 0), "t", 0)
    w = _int(data.get("w", 0), "w", 0)
    if w > MAX_SPAN_S:
        raise EventError(f"w must be at most {MAX_SPAN_S} s (366 days)")
    if t > 0:
        _check_time(t * 1000, "t", now_ms)
    if body.get("published_at"):
        published_ms = parse_iso_ms(body["published_at"])
        _check_time(published_ms, "published_at", now_ms)
    elif t > 0:
        # Bare payload: no publish time, so use the window end. It is fixed, so a resend is a duplicate.
        # w counts listening time only, so for a batch merged over sleeps this ends early.
        published_ms = (t + w) * 1000
        _check_time(published_ms, "t + w", now_ms)
    else:
        published_ms = now_ms   # clock not set and no publish time: nothing fixed to deduplicate on
    if t == 0 and published_ms - w * 1000 < MIN_EVENT_MS:
        raise EventError("w is longer than the time since 2020-01-01")
    b = data.get("b")
    mv = data.get("mv")
    lv = data.get("lv")
    row = {
        "device_id": str(body.get("coreid") or body.get("device_id") or "unknown"),
        "published_ms": published_ms,
        "received_ms": now_ms,
        "start_ms": t * 1000 if t > 0 else published_ms - w * 1000,
        "listen_s": w,
        "clock_set": 1 if t > 0 else 0,
        "mode": "low" if data.get("m") else "normal",
        "battery_pct": _int(b, "b", optional=True) if b is not None and b != -1 else None,
        "pack_mv": _int(mv, "mv", optional=True) if mv is not None and mv != -1 else None,
        "lipo_mv": _int(lv, "lv", optional=True) if lv is not None and lv != -1 else None,
        "rejected": _int(data.get("q", 0), "q", 0),
        "source": source,
        "raw": json.dumps(body, separators=(",", ":")),
    }
    for d in DIRS:
        s = _direction(data.get(d), d)
        row[f"{d}_n"] = s["n"]
        row[f"{d}_p50"] = s["p50"]
        row[f"{d}_p85"] = s["p85"]
        row[f"{d}_max"] = s["max"]
        row[f"{d}_hist"] = json.dumps(s["hist"]) if s["hist"] is not None else None
    vehicles = _vehicles(data.get("veh"), row["in_n"] + row["out_n"], log_warn)
    row["has_vehicles"] = 1 if vehicles is not None else 0
    row["vehicles"] = vehicles
    return row


def direction_of(row, d):
    """{n, p50, p85, max, hist} for one direction of a stored row."""
    h = row[f"{d}_hist"]
    return {
        "n": row[f"{d}_n"],
        "p50": row[f"{d}_p50"],
        "p85": row[f"{d}_p85"],
        "max": row[f"{d}_max"],
        "hist": json.loads(h) if h else None,
    }


class Store:
    def __init__(self, path):
        self.path = str(path)
        if self.path != ":memory:":
            Path(self.path).parent.mkdir(parents=True, exist_ok=True)
        with closing(self._connect()) as c:
            c.execute("PRAGMA journal_mode=WAL")
            c.executescript(SCHEMA)
            # Columns added after the first release. CREATE TABLE IF NOT EXISTS leaves an
            # existing table as it is, so add them to databases made by older versions.
            have = {r["name"] for r in c.execute("PRAGMA table_info(reports)")}
            for col, decl in ADDED_REPORT_COLUMNS:
                if col not in have:
                    c.execute(f"ALTER TABLE reports ADD COLUMN {col} {decl}")

    def _connect(self, check_same_thread=True):
        c = sqlite3.connect(self.path, timeout=10, check_same_thread=check_same_thread)
        c.row_factory = sqlite3.Row
        return c

    def insert(self, row):
        """Store a parsed report and its vehicles. Returns (id, inserted); inserted is False for a duplicate.

        Duplicates: the same (device_id, published_ms), or, for a report whose clock was set, an earlier
        report from the same device that started within SAME_BATCH_MS and listened at least as long.
        If the earlier one listened for less, it is the first send of a batch that the device republished
        with more windows merged in: it is deleted, with its vehicles, and this report replaces it.
        """
        cols = [k for k in row if k != "vehicles"]
        dev = row["device_id"]
        with closing(self._connect()) as c, c:
            c.execute("BEGIN IMMEDIATE")       # the checks below and the insert must not interleave
            dup = c.execute("SELECT id FROM reports WHERE device_id=? AND published_ms=?",
                            (dev, row["published_ms"])).fetchone()
            if dup:
                return dup["id"], False
            if row["clock_set"]:
                same = c.execute(
                    "SELECT id, listen_s FROM reports WHERE device_id=? AND clock_set=1 AND start_ms BETWEEN ? AND ? "
                    "ORDER BY listen_s DESC, id",
                    (dev, row["start_ms"] - SAME_BATCH_MS, row["start_ms"] + SAME_BATCH_MS),
                ).fetchall()
                if same:
                    if row["listen_s"] <= same[0]["listen_s"]:
                        return same[0]["id"], False
                    ids = [r["id"] for r in same]
                    marks = ",".join("?" * len(ids))
                    # Foreign keys aren't enforced, so delete the vehicles explicitly.
                    c.execute(f"DELETE FROM vehicles WHERE report_id IN ({marks})", ids)
                    c.execute(f"DELETE FROM reports WHERE id IN ({marks})", ids)
            cur = c.execute(
                f"INSERT INTO reports ({','.join(cols)}) VALUES ({','.join('?' * len(cols))})",
                [row[k] for k in cols],
            )
            rid = cur.lastrowid
            if row.get("vehicles"):
                c.executemany(
                    "INSERT INTO vehicles (report_id, device_id, time_ms, mph) VALUES (?, ?, ?, ?)",
                    [(rid, dev, row["start_ms"] + off * 1000, mph) for off, mph in row["vehicles"]],
                )
            return rid, True

    @staticmethod
    def _where(device, from_ms, to_ms):
        sql, args = ["start_ms >= ?", "start_ms < ?"], [from_ms, to_ms]
        if device:
            sql.append("device_id = ?")
            args.append(device)
        return " AND ".join(sql), args

    def _reports_sql(self, device, from_ms, to_ms, newest_first, speeds=False):
        where, args = self._where(device, from_ms, to_ms)
        # speeds: the listed vehicles' signed mph as "27,-31,...", or NULL if the report has no list.
        cols = REPORT_COLS + (", CASE WHEN has_vehicles THEN (SELECT group_concat(mph) FROM vehicles v "
                              "WHERE v.report_id = reports.id) END AS speeds" if speeds else "")
        return (f"SELECT {cols} FROM reports WHERE {where} "
                f"ORDER BY start_ms {'DESC' if newest_first else 'ASC'}, id"), args

    def reports(self, device, from_ms, to_ms, limit, offset=0, newest_first=True):
        """One page of reports starting in the range."""
        sql, args = self._reports_sql(device, from_ms, to_ms, newest_first)
        with closing(self._connect()) as c:
            return c.execute(sql + " LIMIT ? OFFSET ?", args + [limit, offset]).fetchall()

    def iter_reports(self, device, from_ms, to_ms, newest_first=False, speeds=False):
        """Every report starting in the range, read one at a time. Close the generator when done.

        speeds=True adds a `speeds` column; see _reports_sql.
        """
        sql, args = self._reports_sql(device, from_ms, to_ms, newest_first, speeds)
        # A streaming response may resume the generator on another thread.
        with closing(self._connect(check_same_thread=False)) as c:
            cur = c.execute(sql, args)
            try:
                yield from cur
            finally:
                cur.close()

    @staticmethod
    def _vehicle_where(device, from_ms, to_ms, direction, min_mph, max_mph):
        sql, args = ["time_ms >= ?", "time_ms < ?"], [from_ms, to_ms]
        if device:
            sql.append("device_id = ?")
            args.append(device)
        if direction == "in":
            sql.append("mph > 0")
        elif direction == "out":
            sql.append("mph < 0")
        if min_mph is not None:
            sql.append("ABS(mph) >= ?")
            args.append(min_mph)
        if max_mph is not None:
            sql.append("ABS(mph) <= ?")
            args.append(max_mph)
        return " AND ".join(sql), args

    def _vehicles_sql(self, device, from_ms, to_ms, direction, min_mph, max_mph, newest_first):
        where, args = self._vehicle_where(device, from_ms, to_ms, direction, min_mph, max_mph)
        return (f"SELECT {VEHICLE_COLS} FROM vehicles WHERE {where} "
                f"ORDER BY time_ms {'DESC' if newest_first else 'ASC'}, id"), args

    def vehicles(self, device, from_ms, to_ms, direction=None, min_mph=None, max_mph=None,
                 limit=1000, offset=0, newest_first=True):
        """One page of vehicles seen in the range."""
        sql, args = self._vehicles_sql(device, from_ms, to_ms, direction, min_mph, max_mph, newest_first)
        with closing(self._connect()) as c:
            return c.execute(sql + " LIMIT ? OFFSET ?", args + [limit, offset]).fetchall()

    def iter_vehicles(self, device, from_ms, to_ms, direction=None, min_mph=None, max_mph=None,
                      newest_first=False):
        """Every vehicle seen in the range, read one at a time. Close the generator when done."""
        sql, args = self._vehicles_sql(device, from_ms, to_ms, direction, min_mph, max_mph, newest_first)
        with closing(self._connect(check_same_thread=False)) as c:
            cur = c.execute(sql, args)
            try:
                yield from cur
            finally:
                cur.close()

    def vehicle_count(self, device, from_ms, to_ms, direction=None, min_mph=None, max_mph=None):
        where, args = self._vehicle_where(device, from_ms, to_ms, direction, min_mph, max_mph)
        with closing(self._connect()) as c:
            return c.execute(f"SELECT COUNT(*) FROM vehicles WHERE {where}", args).fetchone()[0]

    def report_vehicles(self, report_id):
        with closing(self._connect()) as c:
            return c.execute(f"SELECT {VEHICLE_COLS} FROM vehicles WHERE report_id = ? ORDER BY time_ms, id",
                             (report_id,)).fetchall()

    def coverage(self, device, from_ms, to_ms):
        """(reports with vehicles, reports) for reports whose window overlaps the range.

        Unlike the other queries this is by overlap, not by start, because vehicles are selected by the
        time they were seen. published_ms is taken as the window's end. For a Particle event it is the
        publish time, at or after the last vehicle even when failed sends were merged in. For a bare
        /ingest payload it is t + w, and w counts listening time only, so a batch merged over low-mode
        sleeps ends early there and may be missed at the start of a range.
        """
        sql, args = ["start_ms < ?", "published_ms > ?"], [to_ms, from_ms]
        if device:
            sql.append("device_id = ?")
            args.append(device)
        with closing(self._connect()) as c:
            r = c.execute(f"SELECT COALESCE(SUM(has_vehicles), 0), COUNT(*) FROM reports WHERE {' AND '.join(sql)}",
                          args).fetchone()
            return r[0], r[1]

    def count(self, device, from_ms, to_ms):
        where, args = self._where(device, from_ms, to_ms)
        with closing(self._connect()) as c:
            return c.execute(f"SELECT COUNT(*) FROM reports WHERE {where}", args).fetchone()[0]

    def get(self, report_id):
        with closing(self._connect()) as c:
            return c.execute(f"SELECT {REPORT_COLS} FROM reports WHERE id = ?", (report_id,)).fetchone()

    def devices(self):
        with closing(self._connect()) as c:
            return c.execute(
                """
                SELECT r.device_id, agg.reports, agg.first_ms, agg.last_ms,
                       r.battery_pct AS last_battery_pct, r.pack_mv AS last_pack_mv, r.lipo_mv AS last_lipo_mv, r.mode AS last_mode
                FROM (SELECT device_id, COUNT(*) AS reports, MIN(start_ms) AS first_ms,
                             MAX(published_ms) AS last_ms
                      FROM reports GROUP BY device_id) agg
                JOIN reports r ON r.device_id = agg.device_id AND r.published_ms = agg.last_ms
                ORDER BY agg.last_ms DESC
                """
            ).fetchall()

    def stats(self):
        with closing(self._connect()) as c:
            r = c.execute("SELECT COUNT(*) AS n, MAX(published_ms) AS last_ms FROM reports").fetchone()
            return r["n"], r["last_ms"]
