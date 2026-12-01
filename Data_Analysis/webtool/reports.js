/* Showing a report this browser generated.

   Moved out of app.js so a saved flight opens the same way a fresh report
   does. Only for reports made here, by our own template from the flyer's own
   files: the frame they render in is same-origin with this page (see the
   iframe's comment in index.html), which is acceptable for our own output and
   never for someone else's. A public log's reports are shown from the
   publishing flyer's own GitHub Pages origin instead — see logui.js. */

// Registered once, best-effort. Everything still works without it except the 3D
// globe — see sw.js for why a blob: URL cannot render one.
let swReady = null;
if ("serviceWorker" in navigator) {
  swReady = navigator.serviceWorker
    .register("sw.js")
    .then(() => navigator.serviceWorker.ready)
    .catch(() => null);
}

// Whether the worker is actually in front of our requests. Deliberately checked
// when a report is ready rather than at registration: on a first visit the
// worker installs, activates and calls clients.claim() over several ticks, and
// sampling `controller` before that lands reads false for a worker that is about
// to control the page — which then serves the report from a blob and loses the
// globe for no reason.
async function swControlling() {
  if (!swReady || !(await swReady)) return false;
  if (navigator.serviceWorker.controller) return true;
  await new Promise((resolve) => {
    const done = setTimeout(resolve, 3000);
    navigator.serviceWorker.addEventListener(
      "controllerchange",
      () => { clearTimeout(done); resolve(); },
      { once: true }
    );
  });
  return !!navigator.serviceWorker.controller;
}

// A real same-origin URL for a generated report, or null if the worker is not
// available (private windows and older browsers both land here). CesiumJS builds
// a viewer on a blob: document, fetches its imagery, and then renders a black
// canvas forever; served from a normal path the identical bytes render.
export async function reportUrl(body, stem) {
  try {
    if (!(await swControlling())) return null;
    const url = new URL(`report/${Date.now()}/${stem}.html`, location.href).toString();
    const cache = await caches.open("tinkerrocket-reports");
    await cache.put(
      url,
      new Response(body, { headers: { "Content-Type": "text/html; charset=utf-8" } })
    );
    return url;
  } catch (err) {
    return null;
  }
}

/* Point a frame, an "open" link and a download link at a report.

   The download always comes from a blob: the file is being handed to the
   user, not rendered, so its origin is irrelevant. Returns whether the frame
   got a served URL — without one the globe cannot draw, and the caller says
   so rather than letting the reader wonder why one section is black. */
export async function showLocalReport(body, stem, { frame, open, download }) {
  const blob = body instanceof Blob ? body : new Blob([body], { type: "text/html" });
  const blobUrl = URL.createObjectURL(blob);
  if (download) {
    download.href = blobUrl;
    download.download = `${stem}.html`;
  }
  const served = await reportUrl(blob, stem);
  frame.src = served || blobUrl;
  if (open) open.href = served || blobUrl;
  return !!served;
}

/* Where this tool's service worker serves another flyer's report, sandboxed
   to an opaque origin by its response header (see the end of sw.js), or null
   when no worker that knows the route is in front of the page: a private
   window, or the first moments after an update while the old worker still
   answers. The caller then falls back to a srcdoc frame, which has no globe
   and no tab of its own but is just as safe. `raw` points the worker at a
   local stand-in for raw.githubusercontent.com, and only works on localhost. */
export async function publicReportUrl(login, path, raw) {
  if (!(await publicRouteReady(1))) return null;
  const url = new URL(
    `public-report/${encodeURIComponent(login)}/${path.split("/").map(encodeURIComponent).join("/")}`,
    location.href);
  if (raw) url.searchParams.set("raw", raw);
  return url.toString();
}

/* The same for a report in a TinkerRocket account's public log, served by
   the worker from the account's file bucket under the same sandbox header.
   `cloud` points the worker at a local stand-in (dev/mock_supabase.py), and
   only works on localhost. */
export async function accountReportUrl(owner, id, cloud) {
  if (!(await publicRouteReady(2))) return null;
  const url = new URL(`account-report/${encodeURIComponent(owner)}/${encodeURIComponent(id)}/report.html`, location.href);
  if (cloud) url.searchParams.set("cloud", cloud);
  return url.toString();
}

/* The routes the worker in front of the page serves, as a number: 1 serves
   GitHub logs' reports, 2 accounts' too. 0 when there is none. */
async function pingPublicRoute() {
  try {
    const ping = await fetch("public-report/ping", { cache: "no-store" });
    if (ping.status !== 204) return 0;
    return Number(ping.headers.get("X-TinkerRocket-Public-Report")) || 0;
  } catch (err) {
    return 0;
  }
}

/* Whether the worker in front of the page serves public reports, at least
   `version` of them. The first visit after a deploy can still be answered by
   the previous worker, which may not, so that case asks for the new one and
   waits briefly for it. */
async function publicRouteReady(version) {
  if (!(await swControlling())) return false;
  if ((await pingPublicRoute()) >= version) return true;
  try {
    const reg = await navigator.serviceWorker.getRegistration();
    if (!reg) return false;
    const changed = new Promise((resolve) => {
      const done = setTimeout(resolve, 4000);
      navigator.serviceWorker.addEventListener("controllerchange",
        () => { clearTimeout(done); resolve(); }, { once: true });
    });
    await reg.update();
    await changed;
  } catch (err) {
    return false;
  }
  return (await pingPublicRoute()) >= version;
}
