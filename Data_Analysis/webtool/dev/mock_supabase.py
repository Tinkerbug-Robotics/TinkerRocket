#!/usr/bin/env python3
"""A local stand-in for the parts of Supabase that TinkerRocket accounts use.

Drives sign-in, saving, syncing and public logs without a real project: the
page's account client (cloud.js) is pointed here with one localStorage key,
and every call it makes, to Auth, the REST API and Storage, is answered from
memory.

    python3 dev/mock_supabase.py                 # on :8653
    # then, in the tool's console:
    localStorage.setItem("tr.dev.cloud", JSON.stringify({url: "http://127.0.0.1:8653", key: "dev"}))

Every sign-in code is 123456 (also printed here). One flyer, "@alice", is
seeded with a public flight whose report tries to read the page that frames
it: it should fail, and says so on screen. Her second flight is private and
must never show to anyone else.

It applies the same access rules as the migration
(supabase/migrations/20261130000000_flight_accounts.sql), written again in
Python: own rows and files only, public flights readable by anyone, log files
only when shared, a handle before anything goes public, and a per-flyer cap.
It is a check on the page, not on the SQL: the SQL itself runs only on a real
project (or `supabase start`). Not a faithful PostgREST either: only the
filters and orders the page sends.
"""

from __future__ import annotations

import argparse
import json
import re
import secrets
import threading
import time
import uuid
from datetime import datetime, timezone
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, unquote, urlparse

CODE = "123456"
QUOTA = 5 * 1024 ** 3
HANDLE_RE = re.compile(r"^[a-z0-9][a-z0-9-]{1,29}$")
ID_RE = re.compile(r"^[a-z0-9][a-z0-9-]{0,80}$")

users: dict[str, dict] = {}        # email -> {id, email}
profiles: dict[str, dict] = {}     # user id -> {id, handle, created_at}
flights: dict[tuple, dict] = {}    # (owner, id) -> row
objects: dict[str, dict] = {}      # "owner/id/name" -> {data, type}
access: dict[str, tuple] = {}      # access token -> (user id, expires at)
refresh: dict[str, str] = {}       # refresh token -> user id (single use)
lock = threading.Lock()
quota = QUOTA


def now() -> str:
    return datetime.now(timezone.utc).isoformat()


def make_user(email: str, uid: str | None = None) -> dict:
    if email not in users:
        uid = uid or str(uuid.uuid4())
        users[email] = {"id": uid, "email": email}
        profiles[uid] = {"id": uid, "handle": None, "created_at": now()}
    return users[email]


def session_for(user: dict, ttl: int = 3600) -> dict:
    a, r = secrets.token_hex(16), secrets.token_hex(16)
    access[a] = (user["id"], time.time() + ttl)
    refresh[r] = user["id"]
    return {"access_token": a, "token_type": "bearer", "expires_in": ttl,
            "expires_at": int(time.time()) + ttl, "refresh_token": r, "user": user}


def has_handle(uid: str | None) -> bool:
    return bool(uid and profiles.get(uid, {}).get("handle"))


def folders(key: str) -> list[str]:
    return key.split("/")[:-1]


def file_is_public(key: str) -> bool:
    f = folders(key)
    if len(f) < 2:
        return False
    row = flights.get((f[0], f[1]))
    if not row or not row["is_public"]:
        return False
    if key == f"{f[0]}/{f[1]}/report.html":
        return True
    return row["share_data"] and len(f) == 3 and f[2] == "data"


def used(uid: str) -> int:
    return sum(len(o["data"]) for k, o in objects.items() if k.split("/")[0] == uid)


def seed_alice() -> None:
    alice = make_user("alice@example.com", "a11ce000-0000-4000-8000-000000000001")
    profiles[alice["id"]]["handle"] = "alice"
    report = b"""<!doctype html><meta charset=utf-8><title>alice report</title>
<body style="font:16px system-ui;padding:2rem">
<h1>Alice's seeded report (account)</h1>
<p>Origin: <b id=o></b></p>
<p>Reading the framing page's storage: <b id=r></b></p>
<script>
document.getElementById("o").textContent = location.origin;
try {
  var t = parent.localStorage.getItem("tr.cloud.session");
  document.getElementById("r").textContent = "READ IT: " + t;
  document.getElementById("r").style.color = "red";
} catch (e) {
  document.getElementById("r").textContent = "blocked (" + e.name + ")";
  document.getElementById("r").style.color = "green";
}
</script>"""

    def entry(fid, rocket, when, notes, video):
        return {
            "schema": 1, "id": fid, "rocket": rocket, "motor": "G74-6",
            "location": {"name": "Snow Ranch, CA", "source": "manual", "lat": 38.2501, "lon": -121.0102, "alt_m": 20},
            "date": {"utc": when, "source": "gnss", "local": when[:16].replace("T", " "), "tz": "America/Los_Angeles"},
            "computer": {"board": "B2", "board_asserted": False, "firmware": "41b2ab92", "firmware_dirty": False},
            "results": {"apogee_m": 301.2, "max_speed_mps": 77.5, "max_accel_g": 14.2, "flight_time_s": 61.0,
                        "landing_distance_m": 140},
            "outcome": "partial", "notes": notes, "video": video,
            "files": {"report": "report.html", "data": ["flight_20261018_151200.bin"]},
            "source_file": "flight_20261018_151200.bin",
            "created": "2026-10-20T12:00:00Z", "updated": "2026-10-20T12:00:00Z",
        }

    uid = alice["id"]
    # Zebra's video link is real and must show as "Watch on youtube.com";
    # Secret's is hostile and must show no link at all, even to its owner
    # (cleanVideoUrl, in sane() and again in the page's videoLink()).
    for fid, rocket, when, public, notes, video in [
        ("20261018-151200-zebra", "Zebra", "2026-10-18T15:12:00Z", True,
         "Chute fouled <b>slightly</b>; <img src=x onerror=alert(1)> should show as text.",
         "https://www.youtube.com/watch?v=tinkerrocket"),
        ("20261019-101500-secret", "Secret", "2026-10-19T10:15:00Z", False, "private: must never show",
         "javascript:alert(document.domain)"),
    ]:
        flights[(uid, fid)] = {"owner": uid, "id": fid, "entry": entry(fid, rocket, when, notes, video),
                               "is_public": public, "share_data": public, "flown_at": when,
                               "created_at": now(), "updated_at": now()}
        objects[f"{uid}/{fid}/report.html"] = {"data": report, "type": "text/html"}
        objects[f"{uid}/{fid}/data/flight_20261018_151200.bin"] = {"data": b"\x00" * 1024,
                                                                   "type": "application/octet-stream"}


def eq(params: dict, name: str) -> str | None:
    v = params.get(name)
    if not v:
        return None
    v = v[0]
    return v[3:] if v.startswith("eq.") else None


def ordered(rows: list[dict], params: dict) -> list[dict]:
    order = (params.get("order") or [""])[0]
    if order.startswith("flown_at.desc"):
        rows.sort(key=lambda r: r.get("flown_at") or "", reverse=True)
        rows.sort(key=lambda r: r.get("flown_at") is None)
    elif order.startswith("updated.desc"):
        rows.sort(key=lambda r: r.get("updated") or "", reverse=True)
    limit = (params.get("limit") or [None])[0]
    return rows[: int(limit)] if limit else rows


def pick(row: dict, params: dict) -> dict:
    sel = (params.get("select") or ["*"])[0]
    return dict(row) if sel == "*" else {k: row.get(k) for k in sel.split(",")}


class Handler(BaseHTTPRequestHandler):
    server_version = "mock-supabase"

    def log_message(self, fmt, *args):
        print(f"{self.command} {self.path[:110]} -> {args[1] if len(args) > 1 else ''}", flush=True)

    def cors(self):
        self.send_header("Access-Control-Allow-Origin", "*")
        self.send_header("Access-Control-Allow-Headers",
                         "apikey, Authorization, Content-Type, Prefer, x-upsert, cache-control")
        self.send_header("Access-Control-Allow-Methods", "GET, HEAD, POST, PATCH, DELETE, OPTIONS")

    def reply(self, status: int, body=None, ctype="application/json"):
        """Decided under the lock, written after it (send): a reader that
        stops reading a 9 MB report must not stall every other request."""
        data = b"" if body is None else (body if isinstance(body, bytes) else json.dumps(body).encode())
        self._out = (status, data, ctype)

    def send(self):
        status, data, ctype = getattr(self, "_out", (500, b"{}", "application/json"))
        self.send_response(status)
        self.cors()
        if status != 204:
            self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        if self.command != "HEAD" and status != 204:
            self.wfile.write(data)

    def raw(self) -> bytes:
        n = int(self.headers.get("Content-Length") or 0)
        return self.rfile.read(n)

    def body(self):
        return json.loads(self.raw() or b"{}")

    def caller(self) -> tuple[bool, str | None]:
        """(apikey present, user id or None for a visitor). A bad token is a 401."""
        if not self.headers.get("apikey"):
            return False, None
        auth = self.headers.get("Authorization") or ""
        tok = auth[7:] if auth.startswith("Bearer ") else ""
        if not tok or tok.startswith("eyJ"):
            return True, None
        got = access.get(tok)
        if not got or got[1] < time.time():
            return True, "expired"
        return True, got[0]

    def do_OPTIONS(self):
        self.reply(204)
        self.send()

    def do_GET(self):
        with lock:
            self.get()
        self.send()

    def do_POST(self):
        with lock:
            self.post()
        self.send()

    def do_PATCH(self):
        with lock:
            self.patch()
        self.send()

    def do_DELETE(self):
        with lock:
            self.delete()
        self.send()

    def route(self):
        u = urlparse(self.path)
        return u.path, parse_qs(u.query)

    def guard(self):
        ok, uid = self.caller()
        if not ok:
            self.reply(401, {"message": "No API key found in request"})
            return None
        if uid == "expired":
            self.reply(401, {"code": "PGRST301", "message": "JWT expired"})
            return None
        return (uid,)

    # ---------- GET ----------

    def get(self):
        path, params = self.route()
        g = self.guard()
        if not g:
            return
        uid = g[0]
        if path == "/rest/v1/profiles":
            rows = [p for p in profiles.values() if p["handle"] or p["id"] == uid]
            if eq(params, "id"):
                rows = [p for p in rows if p["id"] == eq(params, "id")]
            if eq(params, "handle"):
                rows = [p for p in rows if p["handle"] == eq(params, "handle")]
            inn = (params.get("id") or [""])[0]
            if inn.startswith("in.("):
                ids = set(inn[4:-1].split(","))
                rows = [p for p in rows if p["id"] in ids]
            return self.reply(200, [pick(p, params) for p in rows])
        if path == "/rest/v1/flights":
            rows = [r for r in flights.values() if r["is_public"] or r["owner"] == uid]
            for col in ("owner", "id"):
                if eq(params, col):
                    rows = [r for r in rows if r[col] == eq(params, col)]
            if eq(params, "is_public") == "true":
                rows = [r for r in rows if r["is_public"]]
            return self.reply(200, [pick(r, params) for r in ordered(rows, params)])
        if path == "/rest/v1/public_flyers":
            out = []
            for p in profiles.values():
                mine = [r for r in flights.values() if r["owner"] == p["id"] and r["is_public"]]
                if p["handle"] and mine:
                    out.append({"handle": p["handle"], "flights": len(mine),
                                "last_flown": max((r["flown_at"] or "" for r in mine), default=None) or None,
                                "updated": max(r["updated_at"] for r in mine)})
            return self.reply(200, [pick(r, params) for r in ordered(out, params)])
        m = re.fullmatch(r"/storage/v1/object/authenticated/flights/(.+)", path)
        if m:
            key = unquote(m.group(1))
            obj = objects.get(key)
            readable = obj and (key.split("/")[0] == uid or file_is_public(key))
            if not readable:
                # Storage hides a forbidden object behind the same answer as a missing one.
                return self.reply(400, {"statusCode": "404", "error": "not_found", "message": "Object not found"})
            return self.reply(200, obj["data"], obj["type"])
        self.reply(404, {"message": f"mock has no GET {path}"})

    # ---------- POST ----------

    def post(self):
        path, params = self.route()
        if path == "/auth/v1/otp":
            if not self.headers.get("apikey"):
                return self.reply(401, {"message": "No API key found in request"})
            b = self.body()
            email = str(b.get("email", "")).strip().lower()
            if "@" not in email:
                return self.reply(400, {"error_code": "validation_failed", "msg": "Unable to validate email address"})
            make_user(email)
            print(f"  sign-in code for {email}: {CODE}", flush=True)
            return self.reply(200, {})
        if path == "/auth/v1/verify":
            b = self.body()
            email = str(b.get("email", "")).strip().lower()
            if b.get("type") != "email" or email not in users or b.get("token") != CODE:
                return self.reply(403, {"error_code": "otp_expired", "msg": "Token has expired or is invalid"})
            ttl = int(self.server.ttl)
            return self.reply(200, session_for(users[email], ttl))
        if path == "/auth/v1/token" and params.get("grant_type") == ["refresh_token"]:
            tok = self.body().get("refresh_token")
            uid = refresh.pop(tok, None)
            if not uid:
                return self.reply(400, {"error_code": "refresh_token_not_found", "msg": "Invalid Refresh Token"})
            user = next(u for u in users.values() if u["id"] == uid)
            return self.reply(200, session_for(user, int(self.server.ttl)))
        if path == "/auth/v1/logout":
            return self.reply(204)
        g = self.guard()
        if not g:
            return
        uid = g[0]
        if path == "/rest/v1/flights":
            if not uid:
                return self.reply(401, {"code": "42501", "message": "permission denied for table flights"})
            b = self.body()
            owner = b.get("owner", uid)
            if owner != uid or (b.get("is_public") and not has_handle(uid)):
                return self.reply(403, {"code": "42501",
                                        "message": 'new row violates row-level security policy for table "flights"'})
            e = b.get("entry")
            if not ID_RE.match(str(b.get("id", ""))) or not isinstance(e, dict) or e.get("id") != b["id"] \
                    or len(json.dumps(e)) >= 65536:
                return self.reply(400, {"code": "23514", "message": "new row violates check constraint"})
            key = (uid, b["id"])
            prev = flights.get(key)
            if prev and params.get("on_conflict") != ["owner,id"]:
                return self.reply(409, {"code": "23505", "message": "duplicate key"})
            row = {"owner": uid, "id": b["id"], "entry": e, "is_public": bool(b.get("is_public")),
                   "share_data": bool(b.get("share_data")), "flown_at": b.get("flown_at"),
                   "created_at": prev["created_at"] if prev else now(), "updated_at": now()}
            flights[key] = row
            return self.reply(201, [row])
        if path == "/rest/v1/rpc/storage_used":
            if not uid:
                return self.reply(401, {"code": "42501", "message": "permission denied for function storage_used"})
            return self.reply(200, used(uid))
        if path == "/rest/v1/rpc/storage_quota":
            return self.reply(200, quota)
        if path == "/rest/v1/rpc/delete_my_account":
            if not uid:
                return self.reply(401, {"code": "42501", "message": "permission denied"})
            email = next(e for e, u in users.items() if u["id"] == uid)
            del users[email]
            profiles.pop(uid, None)
            for k in [k for k in flights if k[0] == uid]:
                del flights[k]
            for t in [t for t, (u, _) in access.items() if u == uid]:
                del access[t]
            left = [k for k in objects if k.split("/")[0] == uid]
            if left:
                print(f"  account {uid} deleted with {len(left)} file(s) left behind", flush=True)
            return self.reply(204)
        m = re.fullmatch(r"/storage/v1/object/flights/(.+)", path)
        if m:
            key = unquote(m.group(1))
            data = self.raw()
            if not uid or key.split("/")[0] != uid:
                return self.reply(400, {"statusCode": "403", "error": "Unauthorized",
                                        "message": "new row violates row-level security policy"})
            if key in objects and self.headers.get("x-upsert") != "true":
                return self.reply(400, {"statusCode": "409", "error": "Duplicate", "message": "The resource already exists"})
            if key not in objects and used(uid) >= quota:
                return self.reply(400, {"statusCode": "403", "error": "Unauthorized",
                                        "message": "new row violates row-level security policy"})
            if len(data) > 200 * 1024 * 1024:
                return self.reply(413, {"statusCode": "413", "error": "Payload too large",
                                        "message": "The object exceeded the maximum allowed size"})
            objects[key] = {"data": data, "type": self.headers.get("Content-Type") or "application/octet-stream"}
            return self.reply(200, {"Key": f"flights/{key}"})
        self.reply(404, {"message": f"mock has no POST {path}"})

    # ---------- PATCH ----------

    def patch(self):
        path, params = self.route()
        g = self.guard()
        if not g:
            return
        uid = g[0]
        b = self.body()
        if not uid:
            return self.reply(401, {"code": "42501", "message": "permission denied"})
        if path == "/rest/v1/profiles":
            if eq(params, "id") != uid:
                return self.reply(200, [])
            handle = b.get("handle")
            if not isinstance(handle, str) or not HANDLE_RE.match(handle):
                return self.reply(400, {"code": "23514", "message": "violates check constraint"})
            if any(p["handle"] == handle and p["id"] != uid for p in profiles.values()):
                return self.reply(409, {"code": "23505",
                                        "message": 'duplicate key value violates unique constraint "profiles_handle_key"'})
            profiles[uid]["handle"] = handle
            return self.reply(200, [profiles[uid]])
        if path == "/rest/v1/flights":
            key = (eq(params, "owner"), eq(params, "id"))
            row = flights.get(key)
            if not row or row["owner"] != uid:
                return self.reply(200, [])
            if b.get("is_public") and not has_handle(uid):
                return self.reply(403, {"code": "42501",
                                        "message": 'new row violates row-level security policy for table "flights"'})
            for col in ("is_public", "share_data"):
                if col in b:
                    row[col] = bool(b[col])
            row["updated_at"] = now()
            return self.reply(200, [row])
        self.reply(404, {"message": f"mock has no PATCH {path}"})

    # ---------- DELETE ----------

    def delete(self):
        path, params = self.route()
        g = self.guard()
        if not g:
            return
        uid = g[0]
        if path == "/rest/v1/flights":
            key = (eq(params, "owner"), eq(params, "id"))
            if uid and key[0] == uid:
                flights.pop(key, None)
            return self.reply(204)
        if path == "/storage/v1/object/flights":
            gone = []
            for key in self.body().get("prefixes", []):
                if uid and key.split("/")[0] == uid and objects.pop(key, None) is not None:
                    gone.append({"name": key})
            return self.reply(200, gone)
        self.reply(404, {"message": f"mock has no DELETE {path}"})


def main() -> None:
    global quota
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=8653)
    ap.add_argument("--ttl", type=int, default=3600, help="access token lifetime, s (short to exercise refresh)")
    ap.add_argument("--quota", type=int, default=QUOTA, help="bytes each flyer may store")
    args = ap.parse_args()
    quota = args.quota
    seed_alice()
    srv = ThreadingHTTPServer(("127.0.0.1", args.port), Handler)
    srv.ttl = args.ttl
    print(f"mock Supabase on :{args.port}; sign-in code {CODE}; seeded @alice", flush=True)
    srv.serve_forever()


if __name__ == "__main__":
    main()
