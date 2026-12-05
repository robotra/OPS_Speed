import asyncio
import json
import time
from datetime import datetime
from zoneinfo import ZoneInfo

import pytest
from fastapi.testclient import TestClient

from app.main import Settings, bucket_start, create_app
from app.stats import combine, estimate_percentile, fold, pad_hist
from app.store import EventError, Store, parse_event
from app.stream import ParticleStream, SSEParser

NY = ZoneInfo("America/New_York")
KEY = "test-key"


def ts(s):
    """Unix seconds for a New York local time string."""
    return int(datetime.fromisoformat(s).replace(tzinfo=NY).timestamp())


def event(t, *, device="dev1", inn=None, out=None, w=300, b=80, mv=7900, q=0, m=0, pub_delay=305, **extra):
    data = {"v": 2, "t": t, "w": w, "m": m, "b": b, "mv": mv, "q": q,
            "in": inn or {"n": 0}, "out": out or {"n": 0}, **extra}
    pub = datetime.fromtimestamp((t or 1796400000) + pub_delay).astimezone().isoformat()
    return {"event": "speed_survey", "data": json.dumps(data), "coreid": device, "ttl": 60, "published_at": pub}


@pytest.fixture
def client(tmp_path):
    app = create_app(Settings(db_path=str(tmp_path / "t.db"), tz="America/New_York", api_key=KEY, stream=False))
    with TestClient(app) as c:
        c.headers["X-API-Key"] = KEY
        yield c


def post(c, body):
    return c.post("/api/v1/ingest", json=body)


# ---- stats -----------------------------------------------------------------
def test_pad_and_percentiles():
    assert pad_hist([1, 2]) == [1, 2] + [0] * 15
    h = pad_hist([0, 0, 0, 0, 0, 0, 1])           # one car in 30-34
    assert estimate_percentile(h, 50) == 32
    assert estimate_percentile(h, 50, vmax=31) == 31     # capped at true max
    h = pad_hist([0, 0, 0, 0, 0, 10, 10])         # 10 in 25-29, 10 in 30-34
    assert 27 <= estimate_percentile(h, 50) <= 29
    assert 30 <= estimate_percentile(h, 85) <= 34
    top = [0] * 16 + [2]
    assert estimate_percentile(top, 50, vmax=95) >= 80
    assert estimate_percentile([0] * 17, 50) is None


def test_combine_exact_vs_estimated():
    one = {"n": 3, "p50": 27, "p85": 31, "max": 33, "hist": pad_hist([0, 0, 0, 0, 0, 2, 1])}
    r = combine([one], 300)
    assert (r["p50"], r["p85"], r["percentiles"], r["per_hour"]) == (27, 31, "exact", 36.0)
    r = combine([one, one], 600)
    assert r["n"] == 6 and r["percentiles"] == "estimated" and r["max"] == 33
    # histogram missing (device dropped it): counted at the median
    r = combine([one, {"n": 4, "p50": 41, "p85": 44, "max": 45, "hist": None}], 600)
    assert sum(r["hist"]) == 7 and r["hist"][8] == 4
    assert combine([], 300)["n"] == 0


def test_fold_matches_combine():
    """Folding summaries one at a time gives the same result as combining the full list."""
    one = {"n": 3, "p50": 27, "p85": 31, "max": 33, "hist": pad_hist([0, 0, 0, 0, 0, 2, 1])}
    no_hist = {"n": 4, "p50": 41, "p85": 44, "max": 45, "hist": None}
    no_p50 = {"n": 2, "p50": None, "p85": None, "max": 52, "hist": None}
    empty = {"n": 0, "p50": None, "p85": None, "max": None, "hist": None}
    for parts in ([], [empty], [one], [no_hist], [empty, one, empty], [one, one], [one, no_hist],
                  [no_hist, one, no_p50, empty]):
        acc = None
        for p in parts:
            acc = fold(acc, p)
        assert combine([acc], 600) == combine(parts, 600), parts
    # speeds as {mph: count} give the same exact percentiles as the list
    speeds = [21, 22, 23, 31, 32, 38, 38]
    counted = {}
    for v in speeds:
        counted[v] = counted.get(v, 0) + 1
    parts = [{"n": 7, "p50": None, "p85": None, "max": 38, "hist": None}]
    assert combine(parts, 600, counted) == combine(parts, 600, speeds)
    assert combine(parts, 600, counted)["percentiles"] == "exact"


# ---- parsing ---------------------------------------------------------------
def test_parse_event_fields():
    t = ts("2026-12-04T10:00:00")
    row = parse_event(event(t, inn={"n": 2, "p50": 30, "p85": 31, "max": 31, "h": [0, 0, 0, 0, 0, 0, 2]}, b=-1, mv=-1),
                      "stream")
    assert row["start_ms"] == t * 1000 and row["clock_set"] == 1
    assert row["battery_pct"] is None and row["pack_mv"] is None
    assert json.loads(row["in_hist"]) == [0] * 6 + [2] + [0] * 10
    assert row["out_n"] == 0 and row["out_hist"] is None


def test_parse_event_clock_not_set_and_errors():
    body = event(0)
    row = parse_event(body, "stream")
    assert row["clock_set"] == 0 and row["start_ms"] == row["published_ms"] - 300000
    with pytest.raises(EventError):
        parse_event({"data": '{"v":1,"n":0}'}, "x")
    with pytest.raises(EventError):
        parse_event({"data": "not json"}, "x")
    with pytest.raises(EventError, match="test event"):
        parse_event(event(0, test=1), "x")
    t = ts("2026-12-04T10:00:00")
    with pytest.raises(EventError, match="in.n"):
        parse_event(event(t, inn={"n": -1}), "x")
    with pytest.raises(EventError, match="in.h"):
        parse_event(event(t, inn={"n": 1, "h": [0] * 18}), "x")
    # bare payload without the Particle envelope: the window end stands in for the publish time
    row = parse_event({"v": 2, "t": t, "w": 60, "in": {"n": 0}, "out": {"n": 0}, "device_id": "d"}, "ingest")
    assert row["device_id"] == "d" and row["listen_s"] == 60 and row["published_ms"] == (t + 60) * 1000
    row = parse_event({"v": 2, "t": 0, "w": 60, "in": {"n": 0}}, "ingest", now_ms=t * 1000)
    assert row["device_id"] == "unknown" and row["published_ms"] == t * 1000     # clock not set: time received


def test_parse_event_time_bounds():
    now = ts("2026-12-04T10:00:00")
    ok = parse_event(event(now), "x", now_ms=now * 1000)
    assert ok["start_ms"] == now * 1000
    for bad_t in (1, 1577836799, now + 2 * 86400, 10 ** 13, 10 ** 17):           # before 2020, or > now + 1 day
        body = event(now)
        body["data"] = json.dumps({**json.loads(body["data"]), "t": bad_t})
        with pytest.raises(EventError, match="t is out(side| of range)"):
            parse_event(body, "x", now_ms=now * 1000)
    for bad_pub in ("2019-12-31T23:59:59Z", "2026-12-06T00:00:00Z", "9999-12-31T23:59:59+00:00"):
        body = event(now)
        body["published_at"] = bad_pub
        with pytest.raises(EventError, match="published_at is outside"):
            parse_event(body, "x", now_ms=now * 1000)
    body = event(now)
    body["published_at"] = "not a time"
    with pytest.raises(EventError, match="not an ISO 8601"):
        parse_event(body, "x", now_ms=now * 1000)
    with pytest.raises(EventError, match="t \\+ w"):                                # bare: window end too late
        parse_event({"v": 2, "t": now, "w": 2 * 86400, "in": {"n": 0}}, "x", now_ms=now * 1000)
    early = event(0, w=86400)
    early["published_at"] = "2020-01-01T12:00:00Z"
    with pytest.raises(EventError, match="w is longer"):
        parse_event(early, "x", now_ms=now * 1000)
    # w and vehicle offsets are capped at 366 days, so stored times can't overflow
    for big_w in (366 * 86400 + 1, 10 ** 15, 10 ** 19):
        with pytest.raises(EventError, match="w (must be at most|is out of range)"):
            parse_event(event(now, w=big_w), "x", now_ms=now * 1000)
        with pytest.raises(EventError, match="w (must be at most|is out of range)"):
            parse_event(event(0, w=big_w), "x", now_ms=now * 1000)
    assert parse_event(event(now - 366 * 86400, w=366 * 86400), "x", now_ms=now * 1000)["listen_s"] == 366 * 86400
    with pytest.raises(EventError, match="veh offset must be at most"):
        parse_event(event(now, inn={"n": 1}, veh=[[366 * 86400 + 1, 30]]), "x", now_ms=now * 1000)
    assert parse_event(event(now, inn={"n": 1}, veh=[[366 * 86400, 30]]), "x", now_ms=now * 1000)["vehicles"]


def test_parse_event_integers_bounded():
    # integers too big for SQLite are a 422 at ingest, not a 500 at insert
    now = int(time.time())
    for bad in ({"q": 10 ** 20}, {"b": 10 ** 20}, {"mv": 10 ** 20}, {"inn": {"n": 10 ** 20}},
                {"inn": {"n": 1, "max": 10 ** 20}}, {"inn": {"n": 1, "h": [10 ** 20]}}):
        with pytest.raises(EventError, match="out of range"):
            parse_event(event(now, **bad), "x", now_ms=now * 1000)
    with pytest.raises(EventError, match="out of range"):
        parse_event(event(now, inn={"n": 1}, veh=[[10 ** 16, 30]]), "x", now_ms=now * 1000)
    with pytest.raises(EventError, match="out of range"):
        parse_event(event(now, inn={"n": 1}, veh=[[10, -10 ** 20]]), "x", now_ms=now * 1000)


def test_ingest_out_of_range_is_422(client):
    for bad_t in (10 ** 13, 10 ** 17):
        r = post(client, {"v": 2, "t": bad_t, "w": 300, "in": {"n": 0}})
        assert r.status_code == 422 and r.json()["error"].startswith("t is out")
    assert client.get("/api/v1/devices").status_code == 200
    # a huge w with a valid published_at is rejected too, so it can't break later reads
    t = int(time.time()) - 3600
    for big_w in (10 ** 15, 10 ** 19):
        r = post(client, event(t, w=big_w))
        assert r.status_code == 422 and r.json()["error"].startswith("w ")
    r = post(client, event(t, inn={"n": 1}, veh=[[10 ** 16, 30]]))
    assert r.status_code == 422 and "veh offset" in r.json()["error"]
    assert client.get("/api/v1/reports", params={"from": "-1d"}).json()["total"] == 0


# ---- auth ------------------------------------------------------------------
def test_auth(client, tmp_path):
    assert client.get("/api/v1/health").status_code == 200
    r = client.get("/api/v1/reports", headers={"X-API-Key": "wrong"})
    assert r.status_code == 401 and r.json() == {"error": "Missing or wrong API key"}
    assert client.get("/api/v1/reports", headers={"X-API-Key": ""}).status_code == 401
    assert client.get(f"/api/v1/reports?api_key={KEY}", headers={"X-API-Key": ""}).status_code == 200
    # no key configured: reads open, ingest disabled
    app = create_app(Settings(db_path=str(tmp_path / "open.db"), stream=False))
    with TestClient(app) as open_client:
        assert open_client.get("/api/v1/reports").status_code == 200
        assert open_client.post("/api/v1/ingest", json=event(1)).status_code == 403


# ---- ingest + reports ------------------------------------------------------
def test_ingest_and_reports(client):
    t = ts("2026-12-04T10:00:00")
    e1 = event(t, inn={"n": 3, "p50": 27, "p85": 31, "max": 33, "h": [0, 0, 0, 0, 0, 2, 1]})
    r = post(client, e1)
    assert r.status_code == 200 and r.json()["stored"] is True
    assert post(client, e1).json() == {"id": r.json()["id"], "stored": False}       # duplicate
    assert post(client, {"data": "{}"}).status_code == 422
    post(client, event(t + 300, out={"n": 1, "p50": 22, "p85": 22, "max": 22, "h": [0, 0, 0, 0, 1]}, b=79))
    post(client, event(t + 300, device="dev2"))

    page = client.get("/api/v1/reports", params={"from": "2026-12-04T09:00", "to": "2026-12-04T11:00"}).json()
    assert page["total"] == 3 and len(page["items"]) == 3
    newest = page["items"][0]
    assert newest["start"] == "2026-12-04T10:05:00-05:00" and newest["end"] == "2026-12-04T10:10:00-05:00"
    oldest = client.get("/api/v1/reports", params={"from": "2026-12-04T09:00", "to": "2026-12-04T11:00",
                                                   "order": "oldest", "device_id": "dev1"}).json()
    assert oldest["total"] == 2
    first = oldest["items"][0]
    assert first["in"]["hist"][5:7] == [2, 1] and len(first["in"]["hist"]) == 17
    assert first["pack_v"] == 7.9 and first["mode"] == "normal"
    assert client.get(f"/api/v1/reports/{first['id']}").json()["in"]["p85"] == 31
    assert client.get("/api/v1/reports/9999").status_code == 404

    paged = client.get("/api/v1/reports", params={"from": "2026-12-04T09:00", "to": "2026-12-04T11:00",
                                                  "limit": 1, "offset": 1}).json()
    assert paged["total"] == 3 and len(paged["items"]) == 1

    devs = client.get("/api/v1/devices").json()
    assert {d["device_id"] for d in devs} == {"dev1", "dev2"}
    d1 = next(d for d in devs if d["device_id"] == "dev1")
    assert d1["reports"] == 2 and d1["last_battery_pct"] == 79

    csv_text = client.get("/api/v1/reports.csv", params={"from": "2026-12-04", "to": "2026-12-05"}).text
    lines = csv_text.strip().splitlines()
    assert len(lines) == 4
    head = lines[0].split(",")
    assert head[:3] == ["id", "device_id", "device_name"] and "in_80_up" in head and "out_25_29" in head
    row = dict(zip(head, lines[1].split(",")))
    assert row["in_n"] == "3" and row["in_25_29"] == "2" and row["in_30_34"] == "1"

    h = client.get("/api/v1/health").json()
    assert h["reports"] == 3 and h["auth_required"] is True and h["stream"]["enabled"] is False


def test_time_params(client):
    assert client.get("/api/v1/reports", params={"from": "-7d"}).status_code == 200
    assert client.get("/api/v1/reports", params={"from": "1796400000", "to": "now"}).status_code == 200
    r = client.get("/api/v1/reports", params={"from": "yesterday"})
    assert r.status_code == 422 and "from" in r.json()["error"]
    assert client.get("/api/v1/reports", params={"from": "now", "to": "-1h"}).status_code == 422


def test_time_params_out_of_range(client):
    """Out-of-range times are a 422, never a 500."""
    bad = [
        {"from": "1796400000000"},                         # milliseconds, not seconds
        {"from": "9" * 400},                               # overflows float
        {"to": "99999999999999"},
        {"from": "-9999999999w"},
        {"from": "-123456789012w"},                        # 12 digits: the longest relative time
        {"from": "9999-12-31"},
        {"from": "0001-01-01"},
    ]
    for path in ("/api/v1/reports", "/api/v1/summary", "/api/v1/reports.csv", "/api/v1/vehicles.csv"):
        for params in bad:
            r = client.get(path, params=params)
            assert r.status_code == 422, (path, params, r.status_code)
            assert "out of range" in r.json()["error"]
        # more digits than int() will convert (4300): rejected as a bad time, not a 500
        r = client.get(path, params={"from": "-" + "9" * 5000 + "h"})
        assert r.status_code == 422 and "expected ISO 8601" in r.json()["error"], (path, r.status_code)


def test_time_params_basic_iso_date(client):
    # 8 digits is a basic-format ISO date (YYYYMMDD), not Unix seconds
    s = client.get("/api/v1/summary", params={"from": "20261204", "to": "20261205", "interval": "total"}).json()
    assert s["from"] == "2026-12-04T00:00:00-05:00" and s["to"] == "2026-12-05T00:00:00-05:00"


# ---- summary ---------------------------------------------------------------
def test_summary(client):
    t = ts("2026-12-04T10:00:00")
    for k in range(12):                                   # 10:00-10:55, one car in each window
        post(client, event(t + k * 300, inn={"n": 1, "p50": 25 + k, "p85": 25 + k, "max": 25 + k,
                                              "h": pad_hist([0] * 17)[:((25 + k) // 5)] + [1]}))
    post(client, event(t + 3600, out={"n": 2, "p50": 40, "p85": 44, "max": 44, "h": [0] * 8 + [1, 1]}, w=60, m=1))

    s = client.get("/api/v1/summary", params={"from": "2026-12-04T10:00", "to": "2026-12-04T12:00"}).json()
    assert s["interval"] == "1h" and s["timezone"] == "America/New_York" and s["from"] == "2026-12-04T10:00:00-05:00"
    assert len(s["buckets"]) == 2
    b10, b11 = s["buckets"]
    assert b10["start"] == "2026-12-04T10:00:00-05:00" and b10["reports"] == 12 and b10["listen_s"] == 3600
    assert b10["in"]["n"] == 12 and b10["in"]["per_hour"] == 12.0 and b10["in"]["max"] == 36
    assert b10["in"]["percentiles"] == "estimated" and 28 <= b10["in"]["p50"] <= 32
    assert b10["out"]["n"] == 0 and b10["all"]["n"] == 12
    assert b11["reports"] == 1 and b11["listen_s"] == 60
    assert b11["out"]["percentiles"] == "exact" and b11["out"]["p85"] == 44 and b11["out"]["per_hour"] == 120.0

    filled = client.get("/api/v1/summary", params={"from": "2026-12-04T08:00", "to": "2026-12-04T12:00",
                                                   "fill": "true"}).json()
    assert [b["reports"] for b in filled["buckets"]] == [0, 0, 12, 1]

    total = client.get("/api/v1/summary", params={"from": "2026-12-04", "to": "2026-12-05",
                                                  "interval": "total"}).json()
    assert len(total["buckets"]) == 1 and total["buckets"][0]["all"]["n"] == 14
    assert total["buckets"][0]["end"] == "2026-12-05T00:00:00-05:00"

    days = client.get("/api/v1/summary", params={"from": "2026-12-01", "to": "2026-12-08", "interval": "1d",
                                                 "fill": "true"}).json()
    assert len(days["buckets"]) == 7 and days["buckets"][3]["all"]["n"] == 14

    fifteen = client.get("/api/v1/summary", params={"from": "2026-12-04T10:00", "to": "2026-12-04T11:00",
                                                     "interval": "15m"}).json()
    assert [b["in"]["n"] for b in fifteen["buckets"]] == [3, 3, 3, 3]

    too_many = client.get("/api/v1/summary", params={"from": "-365d", "interval": "5m", "fill": "true"})
    assert too_many.status_code == 422


def test_bucket_start_dst():
    # 2026-11-01 is the US fall-back day: 25 hours long. Day buckets stay on local midnight.
    ms = ts("2026-11-01T23:30:00") * 1000
    assert bucket_start(ms, "1d", NY).isoformat() == "2026-11-01T00:00:00-04:00"
    assert bucket_start(ms, "1h", NY).isoformat() == "2026-11-01T23:00:00-05:00"
    assert bucket_start(ms, "1w", NY).isoformat() == "2026-10-26T00:00:00-04:00"   # Monday
    # 01:00-02:00 happens twice: 05:00-06:00Z (EDT) then 06:00-07:00Z (EST). Each keeps its own buckets.
    utc = lambda s: int(datetime.fromisoformat(s + "+00:00").timestamp() * 1000)
    assert bucket_start(utc("2026-11-01T05:40:00"), "1h", NY).isoformat() == "2026-11-01T01:00:00-04:00"
    assert bucket_start(utc("2026-11-01T06:40:00"), "1h", NY).isoformat() == "2026-11-01T01:00:00-05:00"
    assert bucket_start(utc("2026-11-01T06:40:00"), "15m", NY).isoformat() == "2026-11-01T01:30:00-05:00"
    assert bucket_start(utc("2026-11-01T06:44:59"), "5m", NY).isoformat() == "2026-11-01T01:40:00-05:00"
    # spring forward, 2026-03-08: 02:00 EST becomes 03:00 EDT
    assert bucket_start(utc("2026-03-08T07:20:00"), "1h", NY).isoformat() == "2026-03-08T03:00:00-04:00"
    # Azores, 2026-10-25: clocks go back from 01:00 to 00:00, so 00:00-01:00 happens twice.
    # Both hours belong to the one day that starts at the first midnight.
    az = ZoneInfo("Atlantic/Azores")
    days = {bucket_start(utc(s), "1d", az) for s in ("2026-10-25T00:30:00", "2026-10-25T01:30:00", "2026-10-25T12:00:00")}
    assert [d.isoformat() for d in days] == ["2026-10-25T00:00:00+00:00"]


def test_summary_fall_back_hour(client):
    """2026-11-01, America/New_York: the repeated 01:00 hour gets two buckets, with fill on or off."""
    utc_s = lambda s: int(datetime.fromisoformat(s + "+00:00").timestamp())
    one = {"n": 1, "p50": 30, "p85": 30, "max": 30, "h": [0] * 6 + [1]}
    for hhmm in ("04:30", "05:30", "06:30", "07:30"):    # 00:30 EDT, 01:30 EDT, 01:30 EST, 02:30 EST
        assert post(client, event(utc_s(f"2026-11-01T{hhmm}:00"), inn=one)).json()["stored"] is True
    q = {"from": "2026-11-01T00:00:00-04:00", "to": "2026-11-01T03:00:00-05:00"}

    hourly = [("2026-11-01T00:00:00-04:00", "2026-11-01T01:00:00-04:00"),
              ("2026-11-01T01:00:00-04:00", "2026-11-01T01:00:00-05:00"),
              ("2026-11-01T01:00:00-05:00", "2026-11-01T02:00:00-05:00"),
              ("2026-11-01T02:00:00-05:00", "2026-11-01T03:00:00-05:00")]
    for fill in ("false", "true"):
        b = client.get("/api/v1/summary", params={**q, "interval": "1h", "fill": fill}).json()["buckets"]
        assert [(x["start"], x["end"]) for x in b] == hourly
        assert [x["reports"] for x in b] == [1, 1, 1, 1]

    b = client.get("/api/v1/summary", params={**q, "interval": "15m"}).json()["buckets"]
    assert [x["start"] for x in b] == ["2026-11-01T00:30:00-04:00", "2026-11-01T01:30:00-04:00",
                                       "2026-11-01T01:30:00-05:00", "2026-11-01T02:30:00-05:00"]
    b = client.get("/api/v1/summary", params={**q, "interval": "15m", "fill": "true"}).json()["buckets"]
    assert len(b) == 16                                  # four hours of real time
    starts = [x["start"] for x in b]
    assert len(set(starts)) == 16 and "2026-11-01T01:15:00-05:00" in starts
    assert sum(x["reports"] for x in b) == 4
    assert {x["start"] for x in b if x["reports"]} == {"2026-11-01T00:30:00-04:00", "2026-11-01T01:30:00-04:00",
                                                       "2026-11-01T01:30:00-05:00", "2026-11-01T02:30:00-05:00"}


def test_summary_and_csv_limits(client):
    # bucket limit applies with or without fill
    for fill in ("false", "true"):
        r = client.get("/api/v1/summary", params={"from": "-40d", "interval": "5m", "fill": fill})
        assert r.status_code == 422 and "Too many buckets" in r.json()["error"]
    assert client.get("/api/v1/summary", params={"from": "-30d", "interval": "5m"}).status_code == 200
    # range limit: 366 days
    assert client.get("/api/v1/summary", params={"from": "-366d", "interval": "1h"}).status_code == 200
    for path in ("/api/v1/summary", "/api/v1/reports.csv", "/api/v1/vehicles.csv"):
        r = client.get(path, params={"from": "-367d", "interval": "total"})
        assert r.status_code == 422 and "Range too long" in r.json()["error"]
    # /reports and /vehicles are paged, so they have no range limit
    assert client.get("/api/v1/reports", params={"from": "-1000d"}).status_code == 200
    # empty CSVs still have their header row
    assert client.get("/api/v1/reports.csv", params={"from": "-1d"}).text.startswith("id,device_id,")
    assert client.get("/api/v1/vehicles.csv", params={"from": "-1d"}).text == \
        "id,time,device_id,direction,mph,report_id\r\n"


# ---- event stream ----------------------------------------------------------
def test_sse_parser():
    p = SSEParser()
    lines = [":ok", "", "event: speed_survey", 'data: {"a":', "data: 1}\r", ""]
    out = [x for x in (p.feed(l) for l in lines) if x]
    assert out == [("speed_survey", '{"a":1}')]


def test_stream_stores_events(tmp_path):
    """Full path: fake Particle SSE server -> ParticleStream -> store."""
    import httpx

    t = ts("2026-12-04T10:00:00")
    body = event(t, inn={"n": 1, "p50": 30, "p85": 30, "max": 30, "h": [0] * 6 + [1]})
    sse = (":ok\n\nevent: speed_survey\ndata: " + json.dumps(body) + "\n\n").encode()

    def handler(request):
        assert request.headers["Authorization"] == "Bearer tok"
        if request.url.path == "/v1/devices":
            return httpx.Response(200, json=[{"id": "dev1", "name": "OPS_Dev"}])
        return httpx.Response(200, content=sse, headers={"Content-Type": "text/event-stream"})

    app = create_app(Settings(db_path=str(tmp_path / "s.db"), particle_token="tok", stream=False))
    store = app.state.store
    got = []

    def on_event(b):
        from app.store import parse_event as pe
        got.append(store.insert(pe(b, "stream")))

    stream = ParticleStream("tok", "speed_survey", on_event, api="http://particle.test")
    transport = httpx.MockTransport(handler)
    orig = httpx.AsyncClient.__init__

    def patched(self, *a, **kw):
        kw["transport"] = transport
        orig(self, *a, **kw)

    async def go():
        httpx.AsyncClient.__init__ = patched
        try:
            task = asyncio.create_task(stream.run())
            for _ in range(100):
                await asyncio.sleep(0.02)
                if got and stream.device_names:
                    break
            task.cancel()
        finally:
            httpx.AsyncClient.__init__ = orig

    asyncio.run(go())
    assert got and got[0][1] is True
    assert stream.events >= 1 and stream.device_names == {"dev1": "OPS_Dev"}
    assert store.stats()[0] == 1


# ---- individual vehicles ("veh") -------------------------------------------
def test_parse_vehicles():
    t = ts("2026-12-04T10:00:00")
    body = event(t, inn={"n": 1, "p50": 30, "p85": 30, "max": 30, "h": [0] * 6 + [1]},
                 out={"n": 1, "p50": 22, "p85": 22, "max": 22, "h": [0] * 4 + [1]}, veh=[[12, 30], [40, -22]])
    row = parse_event(body, "x")
    assert row["has_vehicles"] == 1 and row["vehicles"] == [(12, 30), (40, -22)]
    warnings = []
    row = parse_event(event(t, inn={"n": 2}, veh=[[1, 30]]), "x", log_warn=warnings.append)
    assert row["has_vehicles"] == 0 and row["vehicles"] is None and "not stored" in warnings[0]
    with pytest.raises(EventError, match="veh"):
        parse_event(event(t, inn={"n": 1}, veh=[[1, 2, 3]]), "x")
    assert parse_event(event(t, veh=[]), "x")["has_vehicles"] == 1          # empty window, complete
    assert parse_event(event(t, inn={"n": 1}), "x")["has_vehicles"] == 0     # summary only


def test_vehicles_endpoints(client):
    t = ts("2026-12-04T10:00:00")
    # light window: list included
    r1 = post(client, event(t, inn={"n": 2, "p50": 25, "p85": 33, "max": 33, "h": [0] * 5 + [1, 1]},
                            out={"n": 1, "p50": 41, "p85": 41, "max": 41, "h": [0] * 8 + [1]},
                            veh=[[10, 25], [70, -41], [200, 33]])).json()
    # busy window: summary only
    post(client, event(t + 300, inn={"n": 80, "p50": 28, "p85": 34, "max": 45, "h": [0] * 4 + [20, 30, 25, 4, 0, 1]}))

    page = client.get("/api/v1/vehicles", params={"from": "2026-12-04T09:00", "to": "2026-12-04T11:00",
                                                  "order": "oldest"}).json()
    assert page["total"] == 3
    assert [(v["direction"], v["mph"]) for v in page["items"]] == [("in", 25), ("out", 41), ("in", 33)]
    assert page["items"][1]["time"] == "2026-12-04T10:01:10-05:00"
    assert page["coverage"] == {"reports": 2, "reports_with_vehicles": 1, "complete": False}

    q = {"from": "2026-12-04T09:00", "to": "2026-12-04T11:00"}
    assert client.get("/api/v1/vehicles", params={**q, "direction": "out"}).json()["total"] == 1
    assert client.get("/api/v1/vehicles", params={**q, "min_mph": 30}).json()["total"] == 2
    assert client.get("/api/v1/vehicles", params={**q, "min_mph": 26, "max_mph": 40}).json()["total"] == 1
    light_only = client.get("/api/v1/vehicles", params={"from": "2026-12-04T10:00", "to": "2026-12-04T10:04"}).json()
    assert light_only["coverage"]["complete"] is True
    # the busy window started at 10:05; a range starting partway through it still counts it
    late = client.get("/api/v1/vehicles", params={"from": "2026-12-04T10:07", "to": "2026-12-04T11:00"}).json()
    assert late["coverage"] == {"reports": 1, "reports_with_vehicles": 0, "complete": False}

    one = client.get(f"/api/v1/reports/{r1['id']}").json()
    assert one["has_vehicles"] is True and len(one["vehicles"]) == 3
    listed = client.get("/api/v1/reports", params=q).json()["items"]
    assert all(r["vehicles"] is None for r in listed) and {r["has_vehicles"] for r in listed} == {True, False}

    csv_lines = client.get("/api/v1/vehicles.csv", params=q).text.strip().splitlines()
    assert csv_lines[0] == "id,time,device_id,direction,mph,report_id" and len(csv_lines) == 4
    assert csv_lines[2].split(",")[3:5] == ["out", "41"]


def test_summary_exact_from_vehicles(client):
    t = ts("2026-12-04T10:00:00")
    speeds = [[21, 22, 23], [31, 32, 38]]                 # two light windows, inbound only
    for k, sp in enumerate(speeds):
        h = [0] * 17
        for v in sp:
            h[v // 5] += 1
        post(client, event(t + k * 300, inn={"n": 3, "p50": sorted(sp)[1], "p85": max(sp), "max": max(sp), "h": h},
                           veh=[[i * 10, v] for i, v in enumerate(sp)]))
    b = client.get("/api/v1/summary", params={"from": "2026-12-04T10:00", "to": "2026-12-04T11:00"}).json()["buckets"][0]
    # all six speeds known: 21 22 23 31 32 38 -> p50 = 3rd = 23, p85 = ceil(5.1) = 6th = 38
    assert b["in"]["percentiles"] == "exact" and (b["in"]["p50"], b["in"]["p85"]) == (23, 38)
    assert b["all"]["percentiles"] == "exact" and b["out"]["percentiles"] is None

    # add a summary-only window: no longer exact
    post(client, event(t + 600, inn={"n": 2, "p50": 30, "p85": 30, "max": 30, "h": [0] * 6 + [2]}))
    b = client.get("/api/v1/summary", params={"from": "2026-12-04T10:00", "to": "2026-12-04T11:00"}).json()["buckets"][0]
    assert b["in"]["n"] == 8 and b["in"]["percentiles"] == "estimated"


def test_coverage_counts_overlapping_window(client):
    """A summary-only window that started before `from` but ran into the range makes coverage incomplete."""
    t = ts("2026-12-04T10:00:00")
    post(client, event(t, inn={"n": 3, "p50": 30, "p85": 30, "max": 30, "h": [0] * 6 + [3]}))     # A: no list
    post(client, event(t + 300, inn={"n": 1, "p50": 30, "p85": 30, "max": 30, "h": [0] * 6 + [1]},
                       veh=[[10, 30]]))                                                         # B: listed
    page = client.get("/api/v1/vehicles", params={"from": "2026-12-04T10:02", "to": "2026-12-04T10:10"}).json()
    assert page["total"] == 1
    assert page["coverage"] == {"reports": 2, "reports_with_vehicles": 1, "complete": False}
    # a range after A's window ended only sees B
    page = client.get("/api/v1/vehicles", params={"from": "2026-12-04T10:06", "to": "2026-12-04T10:10"}).json()
    assert page["coverage"] == {"reports": 1, "reports_with_vehicles": 1, "complete": True}
    # /reports still selects by start
    assert client.get("/api/v1/reports", params={"from": "2026-12-04T10:02",
                                                 "to": "2026-12-04T10:10"}).json()["total"] == 1


# ---- duplicates and republished batches ------------------------------------
def test_republished_batch_supersedes(client):
    """A failed-looking publish that did arrive, then the merged republish: only the longer one is kept."""
    t = ts("2026-12-04T10:00:00")
    first = event(t, w=300, inn={"n": 2, "p50": 25, "p85": 30, "max": 30, "h": [0] * 5 + [1, 1]},
                  veh=[[10, 25], [50, 30]])
    merged = event(t, w=600, pub_delay=605, inn={"n": 3, "p50": 27, "p85": 30, "max": 30, "h": [0] * 5 + [2, 1]},
                   veh=[[10, 25], [50, 30], [400, 27]])
    r1 = post(client, first).json()
    assert r1["stored"] is True
    r2 = post(client, merged).json()
    assert r2["stored"] is True                          # SQLite may reuse the deleted report's id

    q = {"from": "2026-12-04T09:00", "to": "2026-12-04T11:00"}
    page = client.get("/api/v1/reports", params=q).json()
    assert page["total"] == 1 and page["items"][0]["id"] == r2["id"] and page["items"][0]["listen_s"] == 600
    assert len(client.get(f"/api/v1/reports/{r2['id']}").json()["vehicles"]) == 3
    v = client.get("/api/v1/vehicles", params=q).json()
    assert v["total"] == 3 and {x["report_id"] for x in v["items"]} == {r2["id"]}
    s = client.get("/api/v1/summary", params={**q, "interval": "total"}).json()["buckets"][0]
    assert s["reports"] == 1 and s["in"]["n"] == 3 and s["listen_s"] == 600

    # the shorter one arriving late (or again) is ignored, and so is one of equal length
    assert post(client, first).json() == {"id": r2["id"], "stored": False}
    same_len = event(t + 1, w=600, pub_delay=700, inn={"n": 1})
    assert post(client, same_len).json() == {"id": r2["id"], "stored": False}
    assert client.get("/api/v1/reports", params=q).json()["total"] == 1

    # more than 2 s apart: a different batch
    assert post(client, event(t + 3, w=300, pub_delay=900)).json()["stored"] is True
    # another device with the same start: unaffected
    assert post(client, event(t, w=300, device="dev2")).json()["stored"] is True
    # clock not set: never matched by start
    assert post(client, event(0, w=300, pub_delay=1000)).json()["stored"] is True
    assert post(client, event(0, w=600, pub_delay=1005)).json()["stored"] is True


def test_bare_payload_resend_is_duplicate(client):
    t = ts("2026-12-04T10:00:00")
    bare = {"v": 2, "t": t, "w": 300, "device_id": "dev1", "in": {"n": 1, "p50": 30, "p85": 30, "max": 30}}
    r1 = post(client, bare).json()
    assert r1["stored"] is True
    assert post(client, bare).json() == {"id": r1["id"], "stored": False}
    # merged republish of the same batch replaces it
    r3 = post(client, {**bare, "w": 600, "in": {"n": 2, "p50": 30, "p85": 30, "max": 30}}).json()
    assert r3["stored"] is True
    s = client.get("/api/v1/summary", params={"from": "2026-12-04", "to": "2026-12-05", "interval": "total"}).json()
    assert s["buckets"][0]["reports"] == 1 and s["buckets"][0]["in"]["n"] == 2
    # clock not set and no published_at: nothing fixed to match on, so each send is stored
    unset = {"v": 2, "t": 0, "w": 300, "in": {"n": 1}}
    assert post(client, unset).json()["stored"] is True
    assert post(client, unset).json()["stored"] is True
    assert "unknown" in {d["device_id"] for d in client.get("/api/v1/devices").json()}


def test_store_reads_skip_raw(tmp_path):
    store = Store(tmp_path / "r.db")
    t = ts("2026-12-04T10:00:00")
    store.insert(parse_event(event(t, inn={"n": 1}, veh=None), "x"))
    rows = store.reports(None, 0, 2 ** 62, limit=10)
    assert len(rows) == 1 and "raw" not in rows[0].keys()
    gen = store.iter_reports(None, 0, 2 ** 62)
    assert "raw" not in next(gen).keys()
    gen.close()
    assert "raw" not in store.get(rows[0]["id"]).keys()


def test_summary_running_totals_match_combine(client):
    """/summary folds reports as it reads them; the result matches combining every report at once."""
    t = ts("2026-12-04T10:00:00")
    reports = [
        dict(inn={"n": 3, "p50": 27, "p85": 31, "max": 33, "h": [0, 0, 0, 0, 0, 2, 1]},
             out={"n": 1, "p50": 41, "p85": 41, "max": 41, "h": [0] * 8 + [1]}, veh=[[5, 25], [9, -41], [20, 27], [40, 33]]),
        dict(inn={"n": 4, "p50": 41, "p85": 44, "max": 45}, b=70),                   # no histogram, no list
        dict(inn={"n": 2, "p50": 30, "p85": 30, "max": 30, "h": [0] * 6 + [2]}, device="dev2", b=60),
        dict(out={"n": 2, "p50": 22, "p85": 24, "max": 24, "h": [0, 0, 0, 0, 2]}, veh=[[3, -20], [7, -24]]),
        dict(veh=[]),                                                                  # empty window, listed
    ]
    for k, kw in enumerate(reports):
        assert post(client, event(t + k * 300, **kw)).json()["stored"] is True
    q = {"from": "2026-12-04T10:00", "to": "2026-12-04T11:00", "interval": "total"}
    b = client.get("/api/v1/summary", params=q).json()["buckets"][0]
    assert b["reports"] == 5 and b["listen_s"] == 1500 and b["battery_min_pct"] == 60

    parts = {"in": [], "out": []}
    for kw in reports:
        for d, key in (("in", "inn"), ("out", "out")):
            x = kw.get(key) or {"n": 0}
            parts[d].append({"n": x["n"], "p50": x.get("p50"), "p85": x.get("p85"), "max": x.get("max"),
                             "hist": pad_hist(x["h"]) if x.get("h") else None})
    assert b["in"] == combine(parts["in"], 1500)
    assert b["in"]["percentiles"] == "estimated"                   # report 2 has no vehicle list
    # every report with outbound traffic listed it: exact, from the signed speeds
    assert b["out"] == combine(parts["out"], 1500, [41, 20, 24]) and b["out"]["percentiles"] == "exact"
    assert b["all"] == combine(parts["in"] + parts["out"], 1500) and b["all"]["percentiles"] == "estimated"

    # only the two listed reports with out traffic: out percentiles are exact, from the signed speeds
    q = {"from": "2026-12-04T10:00", "to": "2026-12-04T10:05", "interval": "total"}
    b = client.get("/api/v1/summary", params=q).json()["buckets"][0]
    assert b["in"]["percentiles"] == "exact" and (b["in"]["p50"], b["in"]["p85"]) == (27, 33)
    assert b["out"]["percentiles"] == "exact" and b["out"]["p50"] == 41
    q = {"from": "2026-12-04T10:15", "to": "2026-12-04T10:25", "interval": "total"}
    b = client.get("/api/v1/summary", params=q).json()["buckets"][0]
    assert b["out"]["percentiles"] == "exact" and (b["out"]["p50"], b["out"]["p85"]) == (20, 24)
    assert b["reports"] == 2 and b["in"]["n"] == 0

def test_lipo_voltage(client):
    t = int(time.time()) - 3600
    assert post(client, event(t, lv=3912)).json()["stored"]
    assert post(client, event(t - 600, lv=-1)).json()["stored"]      # no LiPo
    assert post(client, event(t - 1200)).json()["stored"]            # older firmware: no "lv"
    reps = {r["start"]: r for r in client.get("/api/v1/reports", params={"from": "-1d"}).json()["items"]}
    by_t = sorted(reps.values(), key=lambda r: r["start"])
    assert [r["lipo_v"] for r in by_t] == [None, None, 3.912]
    assert by_t[-1]["pack_v"] == 7.9
    dev = client.get("/api/v1/devices").json()[0]
    assert dev["last_lipo_v"] == 3.912
    csv_text = client.get("/api/v1/reports.csv", params={"from": "-1d"}).text
    head, *rows = csv_text.strip().splitlines()
    assert "lipo_v" in head.split(",") and any(",3.912," in r for r in rows)


def test_store_adds_new_columns_to_old_database(tmp_path):
    # A database made by the first release has no lipo_mv column.
    import sqlite3
    from app import store as store_mod
    path = tmp_path / "old.db"
    old_schema = "\n".join(line for line in store_mod.SCHEMA.splitlines() if "lipo_mv" not in line)
    with sqlite3.connect(path) as c:
        c.executescript(old_schema)
        cols = [r[1] for r in c.execute("PRAGMA table_info(reports)")]
        assert "lipo_mv" not in cols
        c.execute("INSERT INTO reports (device_id, published_ms, received_ms, start_ms, listen_s, clock_set, mode, "
                  "battery_pct, pack_mv, rejected, in_n, out_n, has_vehicles, source, raw) "
                  "VALUES ('dev1', 1, 1, 1796400000000, 300, 1, 'normal', 80, 7900, 0, 2, 0, 0, 'stream', '{}')")
    st = Store(path)
    with sqlite3.connect(path) as c:
        assert "lipo_mv" in [r[1] for r in c.execute("PRAGMA table_info(reports)")]
    assert st.count(None, 0, 2 ** 62) == 1
    now = int(time.time())
    rid, stored = st.insert(parse_event(event(now - 3600, lv=4012), "x", now_ms=now * 1000))
    assert stored and st.get(rid)["lipo_mv"] == 4012
    Store(path)                                          # opening again changes nothing

