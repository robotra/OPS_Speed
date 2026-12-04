"""Particle Cloud server-sent-events client: receives speed_survey events as they're published."""
import asyncio
import json
import logging
import time

import httpx

log = logging.getLogger("ops_speed_api.stream")


class SSEParser:
    """Feed lines of a text/event-stream; returns (event, data) when one completes."""

    def __init__(self):
        self.event, self.data = None, []

    def feed(self, line):
        line = line.rstrip("\r")
        if line == "":
            done = (self.event, "".join(self.data)) if self.data else None
            self.event, self.data = None, []
            return done
        if line.startswith(":"):                 # comment / keep-alive
            return None
        if line.startswith("event:"):
            self.event = line[6:].strip()
        elif line.startswith("data:"):
            self.data.append(line[5:].strip())
        return None


class ParticleStream:
    def __init__(self, token, event_name, on_event, api="https://api.particle.io"):
        self.token = token
        self.event_name = event_name
        self.on_event = on_event          # called (in a thread) with the event body dict
        self.api = api.rstrip("/")
        self.connected = False
        self.events = 0
        self.last_event_ms = None
        self.last_error = None
        self.device_names = {}

    def _headers(self):
        return {"Authorization": f"Bearer {self.token}"}

    async def refresh_names(self, client):
        try:
            r = await client.get(f"{self.api}/v1/devices", headers=self._headers(), timeout=20)
            if r.status_code == 200:
                self.device_names = {d["id"]: d.get("name") for d in r.json()}
        except (httpx.HTTPError, ValueError, KeyError, TypeError) as e:
            log.info("couldn't fetch device names: %s", e)

    async def _names_loop(self, client):
        while True:
            await self.refresh_names(client)
            await asyncio.sleep(3600)

    async def run(self):
        delay = 5
        url = f"{self.api}/v1/devices/events/{self.event_name}"
        async with httpx.AsyncClient(timeout=httpx.Timeout(20, read=600)) as client:
            names = asyncio.create_task(self._names_loop(client))
            try:
                while True:
                    try:
                        async with client.stream("GET", url, headers={**self._headers(), "Accept": "text/event-stream"}) as r:
                            if r.status_code != 200:
                                raise RuntimeError(f"HTTP {r.status_code}" + (" (bad token)" if r.status_code == 401 else ""))
                            self.connected, self.last_error, delay = True, None, 5
                            log.info("listening for %s events", self.event_name)
                            parser = SSEParser()
                            async for line in r.aiter_lines():
                                done = parser.feed(line)
                                if done:
                                    await self._handle(*done)
                            raise RuntimeError("stream ended")
                    except asyncio.CancelledError:
                        raise
                    except Exception as e:   # network errors, timeouts, HTTP errors: reconnect
                        self.last_error = str(e) or type(e).__name__
                        log.warning("event stream: %s; reconnecting in %d s", self.last_error, delay)
                    self.connected = False
                    await asyncio.sleep(delay)
                    delay = min(delay * 2, 300)
            finally:
                names.cancel()

    async def _handle(self, event, data):
        try:
            body = json.loads(data)
        except ValueError:
            log.warning("stream data is not JSON: %.200s", data)
            return
        if not isinstance(body, dict):
            return
        body.setdefault("event", event)
        self.events += 1
        self.last_event_ms = int(time.time() * 1000)
        await asyncio.to_thread(self.on_event, body)
