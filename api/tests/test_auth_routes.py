"""Every route on the app must be either public on purpose or behind the API key.

The route tables below list every path and method the app serves. A route that isn't listed fails
test_every_route_is_classified, so a new endpoint can't ship without someone deciding whether it
needs the key. Every route in PROTECTED is then checked with no key, wrong keys and the right key.

Public on purpose:
- /api/v1/health: monitoring has to work without the key. It returns counts and stream status only.
- /openapi.json, /docs, /docs/oauth2-redirect, /redoc: the API description. The browser loads
  /openapi.json for /docs and /redoc without sending a key, so locking it would break the docs page.
  It holds no survey data, only what docs/api.md in the repository already says.
"""
import json
import re
from datetime import datetime

import pytest
from fastapi.routing import APIRoute
from fastapi.testclient import TestClient
from starlette.routing import Route

from app.main import Settings, create_app

# Mixed case and punctuation, so the case and whitespace variants below really differ from it.
KEY = "Kq3-test_Key9"

PUBLIC = {
    "/api/v1/health": {"GET"},
    "/openapi.json": {"GET", "HEAD"},
    "/docs": {"GET", "HEAD"},
    "/docs/oauth2-redirect": {"GET", "HEAD"},
    "/redoc": {"GET", "HEAD"},
}
PROTECTED = {
    "/api/v1/devices": {"GET"},
    "/api/v1/reports": {"GET"},
    "/api/v1/reports.csv": {"GET"},
    "/api/v1/reports/{report_id}": {"GET"},
    "/api/v1/vehicles": {"GET"},
    "/api/v1/vehicles.csv": {"GET"},
    "/api/v1/summary": {"GET"},
    "/api/v1/ingest": {"POST"},
}
ALL_METHODS = ["GET", "HEAD", "POST", "PUT", "PATCH", "DELETE", "OPTIONS"]

# Keys that must all be refused. The ones with spaces matter for ?api_key=, which nothing strips.
# A real HTTP server strips spaces around a header value before the app sees it, so the app must
# not do any trimming or case folding of its own.
BAD_KEYS = ["", "wrong", KEY.upper(), KEY.lower(), KEY.swapcase(), " " + KEY, KEY + " ", " " + KEY + " ",
            KEY + "\t", KEY[:-1], KEY + "9", KEY[1:]]
BAD_QUERY_KEYS = BAD_KEYS + [KEY + "\n", KEY + "\x00", KEY.replace("-", " ")]


def event_body():
    t = int(datetime(2026, 12, 4, 15, 0).timestamp())
    data = {"v": 2, "t": t, "w": 300, "m": 0, "b": 80, "mv": 7900, "q": 0,
            "in": {"n": 1, "p50": 30, "p85": 30, "max": 30, "h": [0] * 6 + [1]}, "out": {"n": 0}}
    pub = datetime.fromtimestamp(t + 305).astimezone().isoformat()
    return {"event": "speed_survey", "data": json.dumps(data), "coreid": "e00f0000000000000000abcd",
            "ttl": 60, "published_at": pub}


def app_routes(app):
    """{path: methods} for everything the app serves. Fails on any kind of route it can't check."""
    found = {}
    for r in app.routes:
        assert isinstance(r, (APIRoute, Route)), f"unexpected route type {type(r).__name__} at {r.path}"
        found.setdefault(r.path, set()).update(r.methods or ())
    return found


def url_for(path):
    return re.sub(r"\{[^}]+\}", "1", path)     # report 1 is stored by the fixture


def call(c, method, path, headers=None, params=None):
    kw = {"json": event_body()} if method == "POST" else {}
    return c.request(method, url_for(path), headers=headers or {}, params=params, **kw)


def protected_calls():
    return [(m, p) for p, methods in PROTECTED.items() for m in sorted(methods)]


@pytest.fixture
def keyed(tmp_path):
    app = create_app(Settings(db_path=str(tmp_path / "auth.db"), tz="America/New_York", api_key=KEY,
                              stream=False))
    with TestClient(app) as c:
        r = c.post("/api/v1/ingest", headers={"X-API-Key": KEY}, json=event_body())
        assert r.status_code == 200 and r.json()["id"] == 1
        yield c


@pytest.fixture
def open_app(tmp_path):
    app = create_app(Settings(db_path=str(tmp_path / "open.db"), tz="America/New_York", api_key="",
                              stream=False))
    with TestClient(app) as c:
        yield c


def test_every_route_is_classified(keyed):
    """A new route, or a new method on an old one, fails here until it's added to PUBLIC or PROTECTED."""
    assert not set(PUBLIC) & set(PROTECTED)
    expected = {**PUBLIC, **PROTECTED}
    found = app_routes(keyed.app)
    assert found == expected, (
        "Routes changed. Put each new route in PROTECTED (needs the API key) or, only if it holds no "
        f"data, PUBLIC. Unlisted: {sorted(set(found) - set(expected))}; gone: {sorted(set(expected) - set(found))}")


@pytest.mark.parametrize("method,path", protected_calls())
def test_protected_route_refuses_missing_and_wrong_keys(keyed, method, path):
    def refused(r, how):
        assert r.status_code == 401, f"{method} {path} {how}: {r.status_code} {r.text[:200]}"
        assert r.json() == {"error": "Missing or wrong API key"}
        assert r.headers.get("WWW-Authenticate") == "ApiKey"

    refused(call(keyed, method, path), "with no X-API-Key header and no ?api_key=")
    refused(call(keyed, method, path, headers={"X-API-Key": ""}), "with an empty X-API-Key header")
    for bad in BAD_KEYS:
        refused(call(keyed, method, path, headers={"X-API-Key": bad}), f"with header {bad!r}")
    for bad in BAD_QUERY_KEYS:
        refused(call(keyed, method, path, headers={"X-API-Key": ""}, params={"api_key": bad}),
                f"with ?api_key={bad!r}")
    # Only X-API-Key and ?api_key= count; the key in any other header is ignored.
    refused(call(keyed, method, path, headers={"X-API-Key": "", "Authorization": f"Bearer {KEY}"}),
            "with the key as a bearer token")
    refused(call(keyed, method, path, headers={"X-API-Key": "", "API-Key": KEY}), "with the key in API-Key")


@pytest.mark.parametrize("method,path", protected_calls())
def test_protected_route_accepts_right_key(keyed, method, path):
    for how, kw in (("header", {"headers": {"X-API-Key": KEY}}),
                    ("query", {"headers": {"X-API-Key": ""}, "params": {"api_key": KEY}})):
        r = call(keyed, method, path, **kw)
        assert r.status_code == 200, f"{method} {path} with the key in the {how}: {r.status_code} {r.text[:200]}"


@pytest.mark.parametrize("path", sorted(PROTECTED))
def test_other_methods_on_protected_paths_give_nothing(keyed, path):
    """Methods a route doesn't serve are refused, with or without a key, and never return data."""
    for method in ALL_METHODS:
        if method in PROTECTED[path]:
            continue
        for headers in (None, {"X-API-Key": ""}, {"X-API-Key": KEY}):
            r = call(keyed, method, path, headers=headers)
            assert r.status_code in (401, 405), f"{method} {path}: {r.status_code}"


@pytest.mark.parametrize("method,path", [(m, p) for p, ms in PUBLIC.items() for m in sorted(ms)])
def test_public_routes_need_no_key_and_hold_no_secrets(keyed, method, path):
    r = call(keyed, method, path, headers={"X-API-Key": ""})
    assert r.status_code == 200, f"{method} {path}: {r.status_code}"
    assert KEY not in r.text
    if path == "/api/v1/health":
        assert r.json()["auth_required"] is True
        assert "e00f0000000000000000abcd" not in r.text     # no device IDs without the key


def test_openapi_lists_every_protected_route(keyed):
    """Each protected API route shows the X-API-Key header in /docs, so users can see it needs a key."""
    spec = keyed.get("/openapi.json").json()
    for path, methods in PROTECTED.items():
        for m in methods:
            params = spec["paths"][path][m.lower()].get("parameters", [])
            assert any(p["in"] == "header" and p["name"].lower() == "x-api-key" for p in params), (m, path)


# ---- no API_KEY configured ---------------------------------------------------
def test_no_key_configured_reads_open_ingest_refused(open_app):
    """With API_KEY empty: every read works without a key, and POST /ingest is refused (403) whatever is sent."""
    assert open_app.get("/api/v1/health").json()["auth_required"] is False
    for method, path in protected_calls():
        if method == "POST":
            continue
        r = call(open_app, method, path)
        # reports/1 doesn't exist here (nothing can be ingested), so 404; everything else 200
        assert r.status_code == (404 if "{" in path else 200), f"{method} {path}: {r.status_code}"
    for headers, params in (({}, None), ({"X-API-Key": ""}, None), ({"X-API-Key": "anything"}, None),
                            ({}, {"api_key": ""}), ({}, {"api_key": "anything"})):
        r = call(open_app, "POST", "/api/v1/ingest", headers=headers, params=params)
        assert r.status_code == 403, (headers, params, r.status_code)
        assert r.json() == {"error": "Ingest is disabled until API_KEY is set"}
    assert open_app.get("/api/v1/reports").json()["total"] == 0


@pytest.mark.parametrize("raw", ["", " ", "\t", "  \n"])
def test_blank_api_key_env_means_no_key(monkeypatch, tmp_path, raw):
    """API_KEY that is only spaces counts as unset. Otherwise ' ' would be a key anyone could guess."""
    monkeypatch.setenv("API_KEY", raw)
    monkeypatch.setenv("DB_PATH", str(tmp_path / "env.db"))
    monkeypatch.setenv("STREAM", "0")
    s = Settings.from_env()
    assert s.api_key == ""
    with TestClient(create_app(s)) as c:
        assert c.get("/api/v1/health").json()["auth_required"] is False
        assert c.post("/api/v1/ingest", params={"api_key": raw}, json=event_body()).status_code == 403


def test_api_key_env_is_trimmed(monkeypatch, tmp_path):
    """A stray space after the key in api.env would make the header unusable: HTTP servers strip
    spaces around header values, so 'key ' could only ever be sent as ?api_key=."""
    monkeypatch.setenv("API_KEY", f" {KEY} \n")
    monkeypatch.setenv("DB_PATH", str(tmp_path / "env.db"))
    monkeypatch.setenv("STREAM", "0")
    s = Settings.from_env()
    assert s.api_key == KEY
    with TestClient(create_app(s)) as c:
        assert c.get("/api/v1/devices", headers={"X-API-Key": KEY}).status_code == 200
        assert c.get("/api/v1/devices", headers={"X-API-Key": f"{KEY} "}).status_code == 401
