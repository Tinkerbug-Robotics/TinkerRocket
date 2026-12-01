/* TinkerRocket accounts: a flyer's flights kept on our own server.

   The server is a Supabase project: its sign-in (a code sent by email, no
   password), a Postgres table of flights, and a private file bucket. This
   module talks to it with plain fetch, no SDK, so the page keeps its "no
   build step" rule and a local stand-in (dev/mock_supabase.py) can answer
   every call.

   The page is never what keeps data safe. Who may read or write what is
   decided by the database's rules (supabase/migrations/): a flyer writes
   only their own flights and files, anyone reads a public flight and its
   report, and a public flight's log files only when its owner shared them.

   Where the project is comes from cloud-config.js (self.TR_CLOUD). With it
   empty, enabled() is false and the page has no accounts. For development:
     localStorage.setItem("tr.dev.cloud", JSON.stringify({url, key}))

   The session (access and refresh tokens) is kept in this browser's
   localStorage, as the GitHub token is: only this page's own scripts can
   read it, and other flyers' reports never run same-origin with it (see
   reports.js and sw.js). */

const SESSION_KEY = "tr.cloud.session";
export const BUCKET = "flights";

const UUID_RE = /^[0-9a-f]{8}-[0-9a-f]{4}-[0-9a-f]{4}-[0-9a-f]{4}-[0-9a-f]{12}$/;
const FILE_RE = /^(report\.html|data\/[\w.\- ]{1,120})$/;

export function config() {
  let dev = null;
  try { dev = JSON.parse(localStorage.getItem("tr.dev.cloud") || "null"); } catch (err) { /* none */ }
  const c = (dev && dev.url) ? dev : (globalThis.TR_CLOUD || {});
  return c.url && c.key ? { url: String(c.url).replace(/\/+$/, ""), key: String(c.key) } : null;
}

export function enabled() {
  return !!config();
}

function need() {
  const c = config();
  if (!c) throw new Error("Accounts are not set up on this page.");
  return c;
}

export function isUserId(text) {
  return UUID_RE.test(String(text || ""));
}

// ---------- errors ----------

export class CloudError extends Error {
  constructor(status, message, code) {
    super(message);
    this.status = status;
    this.code = code || null;
  }
}

export class NotFound extends Error {}

async function failure(resp) {
  let body = null;
  try { body = await resp.json(); } catch (err) { /* not JSON */ }
  const b = body || {};
  // Auth, PostgREST and Storage each word their errors differently.
  const message = b.msg || b.message || b.error_description || b.error || `HTTP ${resp.status}`;
  const code = b.error_code || b.code || null;
  // Storage answers most failures as HTTP 400 with the real status in the
  // body ({"statusCode": "403", "code": "AccessDenied"}, "404" NoSuchKey,
  // "413"); that one is the status the rest of this file reasons about.
  const inner = String(b.statusCode || "");
  const status = resp.status === 400 && /^[45]\d\d$/.test(inner) ? Number(inner) : resp.status;
  return new CloudError(status, String(message), code == null ? null : String(code));
}

// ---------- the session ----------

export function session() {
  try {
    const s = JSON.parse(localStorage.getItem(SESSION_KEY) || "null");
    return s && s.access_token && s.refresh_token && s.user && isUserId(s.user.id) ? s : null;
  } catch (err) {
    return null;
  }
}

function keep(s) {
  const expires_at = s.expires_at || Math.floor(Date.now() / 1000) + (s.expires_in || 3600);
  const kept = {
    access_token: s.access_token,
    refresh_token: s.refresh_token,
    expires_at,
    user: { id: s.user.id, email: s.user.email || "" },
  };
  localStorage.setItem(SESSION_KEY, JSON.stringify(kept));
  return kept;
}

export function signedIn() {
  return enabled() && !!session();
}

/* The signed-in flyer, or null: {id, email}. */
export function me() {
  const s = enabled() ? session() : null;
  return s ? s.user : null;
}

function expireNow() {
  const s = session();
  if (s) localStorage.setItem(SESSION_KEY, JSON.stringify({ ...s, expires_at: 0 }));
}

let refreshing = null;

/* A current access token, refreshed when it is within a minute of expiring.
   One refresh at a time: refresh tokens are single-use, so two tabs' worth of
   calls racing to refresh would sign the flyer out. */
async function accessToken() {
  const s = session();
  if (!s) return null;
  if (s.expires_at - 60 > Date.now() / 1000) return s.access_token;
  if (!refreshing) {
    refreshing = (async () => {
      const { url, key } = need();
      const resp = await fetch(`${url}/auth/v1/token?grant_type=refresh_token`, {
        method: "POST",
        headers: { apikey: key, "Content-Type": "application/json" },
        body: JSON.stringify({ refresh_token: s.refresh_token }),
      });
      if (!resp.ok) {
        const err = await failure(resp);
        if (resp.status === 400 || resp.status === 401) {
          localStorage.removeItem(SESSION_KEY);
          throw new CloudError(401, "Your sign-in has expired. Sign in again on My flights.");
        }
        throw err;
      }
      return keep(await resp.json()).access_token;
    })().finally(() => { refreshing = null; });
  }
  return refreshing;
}

/* Step one of signing in: the server emails a code to this address. A new
   address makes a new account. */
export async function sendCode(email) {
  const { url, key } = need();
  const resp = await fetch(`${url}/auth/v1/otp`, {
    method: "POST",
    headers: { apikey: key, "Content-Type": "application/json" },
    body: JSON.stringify({ email: String(email).trim(), create_user: true }),
  });
  if (resp.status === 429) throw new CloudError(429, "Too many codes asked for. Wait a minute and try again.");
  if (!resp.ok) throw await failure(resp);
}

/* Step two: the code from the email. */
export async function verifyCode(email, code) {
  const { url, key } = need();
  const resp = await fetch(`${url}/auth/v1/verify`, {
    method: "POST",
    headers: { apikey: key, "Content-Type": "application/json" },
    body: JSON.stringify({ type: "email", email: String(email).trim(), token: String(code).replace(/\s+/g, "") }),
  });
  if (!resp.ok) {
    const err = await failure(resp);
    if (resp.status === 400 || resp.status === 401 || resp.status === 403) {
      throw new CloudError(resp.status, "That code was not accepted. Codes expire after an hour, and each one works once.");
    }
    throw err;
  }
  return keep(await resp.json()).user;
}

export async function signOut() {
  const s = session();
  localStorage.removeItem(SESSION_KEY);
  if (!s || !enabled()) return;
  try {
    const { url, key } = need();
    await fetch(`${url}/auth/v1/logout`, {
      method: "POST",
      headers: { apikey: key, Authorization: `Bearer ${s.access_token}` },
    });
  } catch (err) { /* signed out here either way */ }
}

// ---------- requests ----------

/* One call to the project. `anonymous` sends the request as a visitor even
   when signed in, so a flyer looking at a public page sees what everyone
   sees. The publishable key goes in `apikey`; a legacy anon key is a JWT and
   goes in Authorization too, which the newer keys must not. */
async function call(method, path, { body, headers = {}, anonymous = false, blob = false } = {}, retried = false) {
  const { url, key } = need();
  const h = { apikey: key, ...headers };
  const token = anonymous ? null : await accessToken();
  if (token) h.Authorization = `Bearer ${token}`;
  else if (key.startsWith("eyJ")) h.Authorization = `Bearer ${key}`;
  let payload = body;
  if (body != null && !(body instanceof Blob) && typeof body !== "string") {
    payload = JSON.stringify(body);
    h["Content-Type"] = h["Content-Type"] || "application/json";
  }
  const resp = await fetch(url + path, { method, headers: h, body: payload, cache: "no-store" });
  if (!resp.ok) {
    const err = await failure(resp);
    // The server no longer takes this token (revoked, or the account was
    // signed out elsewhere) though its clock says it is current: refresh it
    // once. If that fails too, accessToken() signs this browser out. Storage
    // says so as a 403 about the token's "exp" claim or the JWT.
    const stale = err.status === 401 || (err.status === 403 && /\bexp\b|jwt/i.test(err.message));
    if (stale && token && !retried) {
      expireNow();
      return call(method, path, { body, headers, anonymous, blob }, true);
    }
    throw err;
  }
  if (blob) return resp.blob();
  if (resp.status === 204) return null;
  const text = await resp.text();
  return text ? JSON.parse(text) : null;
}

function uid() {
  const u = me();
  if (!u) throw new CloudError(401, "Sign in first, on My flights.");
  return u.id;
}

const q = (v) => encodeURIComponent(v);

// ---------- profile ----------

/* The signed-in flyer's profile: {id, handle}. The row is made with the
   account, so it is always there once signed in. */
export async function myProfile() {
  const rows = await call("GET", `/rest/v1/profiles?select=id,handle&id=eq.${q(uid())}`);
  return (rows && rows[0]) || { id: uid(), handle: null };
}

export async function setHandle(handle) {
  try {
    const rows = await call("PATCH", `/rest/v1/profiles?id=eq.${q(uid())}`, {
      body: { handle },
      headers: { Prefer: "return=representation" },
    });
    return rows && rows[0];
  } catch (err) {
    if (err instanceof CloudError && (err.status === 409 || err.code === "23505")) {
      throw new CloudError(409, `@${handle} is taken. Try another.`, "23505");
    }
    throw err;
  }
}

// ---------- the signed-in flyer's flights ----------

const ROW = "id,entry,is_public,share_data,updated_at";

/* Every flight in the account: [{id, entry, is_public, share_data, updated_at}]. */
export async function listMine() {
  return (await call("GET", `/rest/v1/flights?select=${ROW}&owner=eq.${q(uid())}&order=flown_at.desc.nullslast`)) || [];
}

export async function getMine(id) {
  const rows = await call("GET", `/rest/v1/flights?select=${ROW}&owner=eq.${q(uid())}&id=eq.${q(id)}`);
  return (rows && rows[0]) || null;
}

/* The row for one flight, made or replaced. Written after its files, so a
   row never names a report that is not there yet. */
export async function putFlight(row) {
  const rows = await call("POST", "/rest/v1/flights?on_conflict=owner,id", {
    body: { owner: uid(), ...row },
    headers: { Prefer: "resolution=merge-duplicates,return=representation" },
  });
  return rows && rows[0];
}

export async function setVisibility(id, { isPublic, shareData }) {
  const rows = await call("PATCH", `/rest/v1/flights?owner=eq.${q(uid())}&id=eq.${q(id)}`, {
    body: { is_public: !!isPublic, share_data: !!shareData },
    headers: { Prefer: "return=representation" },
  });
  if (!rows || !rows[0]) throw new NotFound("That flight is not in your account.");
  return rows[0];
}

export async function deleteRow(id) {
  await call("DELETE", `/rest/v1/flights?owner=eq.${q(uid())}&id=eq.${q(id)}`);
}

/* Bytes the account's files take, and the cap the server holds it to. */
export async function usage() {
  const [used, quota] = await Promise.all([
    call("POST", "/rest/v1/rpc/storage_used", { body: {} }),
    call("POST", "/rest/v1/rpc/storage_quota", { body: {} }),
  ]);
  return { used: Number(used) || 0, quota: Number(quota) || null };
}

// ---------- files ----------

/* The bucket key of one flight file, checked before it goes anywhere:
   "<user id>/<flight id>/report.html" or ".../data/<file>". */
function objectKey(owner, id, name) {
  if (!isUserId(owner) || !/^[a-z0-9][a-z0-9-]{0,80}$/.test(id) || !FILE_RE.test(name)) {
    throw new Error(`Not a flight file: ${name}`);
  }
  return `${owner}/${id}/${name}`;
}

const inUrl = (key) => key.split("/").map(encodeURIComponent).join("/");

function contentType(name) {
  if (/\.html?$/i.test(name)) return "text/html";
  if (/\.json$/i.test(name)) return "application/json";
  if (/\.csv$/i.test(name)) return "text/csv";
  // .bin and anything else. Set here rather than taken from the File: a .bin
  // reads as application/macbinary in some browsers, which the bucket refuses.
  return "application/octet-stream";
}

/* `name` is flight-relative: "report.html" or "data/<file>". Replaces a file
   already there, so a report made again simply overwrites the old one. */
export async function upload(id, name, blob) {
  try {
    await call("POST", `/storage/v1/object/${BUCKET}/${inUrl(objectKey(uid(), id, name))}`, {
      body: blob,
      headers: { "Content-Type": contentType(name), "x-upsert": "true", "cache-control": "no-cache" },
    });
  } catch (err) {
    if (err instanceof CloudError && err.status === 413) {
      throw new CloudError(413, `${name} is larger than the server takes in one file.`);
    }
    if (err instanceof CloudError && (err.status === 403 || /row-level security/i.test(err.message))) {
      throw new CloudError(403, "The server refused the upload. Your account may be full: delete flights you no longer need, or ask for more room.");
    }
    throw err;
  }
}

export async function download(owner, id, name, { anonymous = false } = {}) {
  try {
    return await call("GET", `/storage/v1/object/authenticated/${BUCKET}/${inUrl(objectKey(owner, id, name))}`,
      { blob: true, anonymous });
  } catch (err) {
    if (err instanceof CloudError && err.status === 404) {
      throw new NotFound(`${name} is not on the server.`);
    }
    throw err;
  }
}

/* Removes the named files of one of the signed-in flyer's flights. */
export async function remove(id, names) {
  if (!names.length) return;
  const owner = uid();
  const prefixes = names.map((n) => objectKey(owner, id, n));
  await call("DELETE", `/storage/v1/object/${BUCKET}`, { body: { prefixes } });
}

// ---------- public reads ----------

/* Every flyer with a public flight: [{handle, flights, last_flown, updated}]. */
export async function listFlyers() {
  return (await call("GET", "/rest/v1/public_flyers?select=handle,flights,last_flown,updated&order=updated.desc&limit=200",
    { anonymous: true })) || [];
}

/* A handle's account id. Throws NotFound for a handle nobody has. */
export async function flyer(handle) {
  const rows = await call("GET", `/rest/v1/profiles?select=id,handle&handle=eq.${q(handle)}`, { anonymous: true });
  if (!rows || !rows[0] || !isUserId(rows[0].id)) throw new NotFound(`Nobody has the name @${handle}.`);
  return rows[0];
}

/* One flyer's public flights, as anyone sees them. */
export async function publicFlights(owner) {
  return (await call("GET",
    `/rest/v1/flights?select=id,entry,share_data,updated_at&owner=eq.${q(owner)}&is_public=eq.true&order=flown_at.desc.nullslast`,
    { anonymous: true })) || [];
}

/* The latest public flights across every account, each with its flyer's handle. */
export async function recentPublic(limit = 25) {
  const rows = (await call("GET",
    `/rest/v1/flights?select=owner,id,entry,share_data&is_public=eq.true&order=flown_at.desc.nullslast&limit=${Number(limit) || 25}`,
    { anonymous: true })) || [];
  const owners = [...new Set(rows.map((r) => r.owner).filter(isUserId))];
  if (!owners.length) return [];
  const profiles = (await call("GET", `/rest/v1/profiles?select=id,handle&id=in.(${owners.join(",")})`, { anonymous: true })) || [];
  const handles = new Map(profiles.map((p) => [p.id, p.handle]));
  return rows.filter((r) => handles.get(r.owner)).map((r) => ({ ...r, handle: handles.get(r.owner) }));
}

// ---------- leaving ----------

/* Every file and flight, then the account itself. The files go first, through
   the Storage API, because deleting the account from SQL cannot remove them. */
export async function deleteAccount(say = () => {}) {
  const rows = await listMine();
  for (const [i, r] of rows.entries()) {
    say(`Deleting flight ${i + 1} of ${rows.length}…`);
    const e = r.entry || {};
    const names = [];
    if (e.files && e.files.report) names.push(e.files.report);
    for (const n of (e.files && e.files.data) || []) names.push(`data/${n}`);
    await remove(r.id, names.filter((n) => FILE_RE.test(n)));
    await deleteRow(r.id);
  }
  say("Deleting the account…");
  await call("POST", "/rest/v1/rpc/delete_my_account", { body: {} });
  localStorage.removeItem(SESSION_KEY);
}
