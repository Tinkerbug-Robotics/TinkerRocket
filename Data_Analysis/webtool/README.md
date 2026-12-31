# Post-Flight Analysis Web Tool (proof of concept)

Runs TinkerRocket's `flight_report` Python package **unmodified, entirely in the
browser** via [Pyodide](https://pyodide.org) (CPython compiled to WebAssembly).
Users drag in a flight's files and get the full HTML report — nothing to install,
no server-side processing. Flight data leaves their machine only when they save
it to a TinkerRocket account (see [Accounts](#accounts)). Served at
https://flights.tinkerbugrobotics.com/ (GitHub Pages, custom domain).

## How it works

- `index.html` / `app.js` — drop zone, live per-module progress list, report
  viewer (iframe), download button, and the hash router for the views below.
- `flightlog.js`, `store.js`, `cloud.js`, `logui.js`, `reports.js` — the
  flight log (see [Flight log](#flight-log)). ES modules, no build step.
- `flightfile.js` — the page's own reader of a flight file (see
  [One flight file](#one-flight-file-trflight)).
- `worker.js` — a Web Worker that loads Pyodide v0.29.1 from the jsDelivr CDN,
  loads numpy/pandas/matplotlib/jinja2, unpacks `payload/flight_report_src.zip`
  into the virtual filesystem, and runs the same code path as
  `python -m flight_report run` (parse → analysis modules → `render_report()`).
  Running in a worker keeps the page responsive during the ~1 min of analysis.
- `build.py` — packages the Python source (the `flight_report/` package plus the
  four sibling top-level modules it imports) into `payload/flight_report_src.zip`
  and copies the sample flight from `examples/flights/` into `payload/sample/`.

`payload/` is generated — re-run `build.py` after changing anything under
`Data_Analysis/`.

## One flight file (`.trflight`)

The apps share a flight as one file: a zip with no compression holding
`manifest.json`, the rocket's `.bin`, its `.json` and the base station logs the
app put with the flight (#2210). `flight_report/flight_file.py` is the format's
reference and the reader the report uses. The page takes a flight file wherever
it takes a `.bin`:

- **Dropped**, it is listed as "flight file: the flight log, its details and 1
  base station log". `flightfile.js` reads the zip's list and the manifest and
  checks each file against its checksum, so a file cut short on the way is
  refused in the list, before the analysis. The rocket's name comes from the
  manifest unless the reader types one. A flight file that somebody zipped again
  with compression is listed as "flight file" and left to the report's reader.
- **Analyzed**, the worker hands the file to `Flight.from_path`, which unpacks
  it into a folder of its own. The base station logs it names are the flight's
  (`flight_report/radio_logs.py`). A `lora_*` log dropped with it is judged as
  one beside a `.bin` is: by the flight ID where both logs have one, else by the
  altitude it heard.
- **Saved**, the flight keeps the flight file as it was dropped, so **Download
  flight files** hands the same file back and **Regenerate report** runs from
  it.

`tests/js/flightfile.test.mjs` runs `flightfile.js` against the case table the
apps' writers are tested with (`tests_cpp/fixtures/app_behavior/flight_file.json`).

## Run locally

```
python3 build.py
python3 -m http.server 8642
```

Then open http://localhost:8642. (Any static file server works; `file://` does
not, because the page uses a Web Worker and `fetch`.)

## Deploy

Copy this directory (after `build.py`) to any static host — GitHub Pages works.
Only static files are served; the analysis runs client-side. First visit
downloads ~25 MB of Pyodide runtime + packages from the CDN (cached by the
browser afterwards).

## Measured on the sample flight (Rolly Polly 54mm — 5.2 MB / 154,188 frames)

| | |
|---|---|
| Engine start, cold cache | ~25 s (one time; ~25 MB from CDN) |
| Engine start, warm cache | ~12 s |
| Flight report, in browser | ~21 s |
| Flight report size | ~9.0 MB (5.7 MB of it CesiumJS, for the 3D globe) |
| Detailed report size | ~9.4 MB |
| Source payload zip | 2.5 MB (was 715 KB before Cesium was vendored) |

The first analysis on a machine pays a one-off WebAssembly/matplotlib warm-up
that the browser then caches, including across reloads. Module results match the
CLI exactly.

## The report

`flight_report` writes one file, `<stem>_report.html`. There used to be a second
"detailed" level and a selector to choose between them; the sections worth
keeping were folded into this one and the split was removed, because the two
drifted — the same word meant different instants in each.

It is the headline read. Summary card (apogee,
  max speed, max thrust acceleration, peak shock, time to apogee, flight time,
  landing distance and bearing), a 3D flight path on satellite imagery, then interactive
  charts running position -> velocity -> acceleration, roll control, apogee
  detection, stability, per-sensor sample rates and log health. A log with
  detailed GNSS data (the receiver's own measurement epochs: RTCM3 MSM,
  Septentrio SBF, SkyTraq 0xE5, or a u-blox satellite list) also gets GNSS
  Signal: every satellite's C/N0 as a waterfall, the whole log and the ascent. No static
  figures, no raw JSON dump, no parser stats.

### Flight log

A report needs nothing typed. Once it is ready the page offers **Add to your
flight log**, a short form under the progress list. It is optional, and the
report is already showing beneath it. The columns follow the hand-kept
spreadsheet it replaces: Date, Rocket, Motor, Club/Location, Computer, Max Alt,
Max Speed, Outcome, Notes. **Export CSV** writes them in that order, with the
video link last.

- **Read from the log.** `flight_report/log_entry.py` runs in the worker after
  the analysis modules: the liftoff time from the GNSS clock (the file name if
  there is none), the pad position (median of the fixes in the 30 s before
  first motion), the board revision and firmware commit from the settings
  frame, and the summary card's apogee, speed, acceleration, flight time and
  landing distance. Logs older than settings frame v9 carry no board byte, so
  the board shows as "not recorded" rather than a guess.
- **Typed by the flyer.** Motor (suggested from motors already in the log, and
  parsed loosely for its impulse class and delay), location, outcome
  (success / partial / failure), notes, and a link to a video of the flight
  (YouTube or any other site; only the link is kept).
- **The video link is checked everywhere it is read.** `flightlog.cleanVideoUrl`
  takes http and https only, with a dotted host and no user name, and adds
  `https://` to a bare `youtu.be/…`. The form will not save text that fails
  it, and every entry from another flyer's account goes through it in
  `sane()` before it can become an `href`, so an entry written straight to
  the database cannot put `javascript:` behind a "Watch" link. The link opens
  in a new tab with `noopener noreferrer`. It shows on the flight's page, as
  "▶ Video" beside the rocket in the log tables, and as the CSV's last column
  (after the spreadsheet's own).
- **Location is suggested, never forced.** If an earlier flight in the log was
  within 2 km, its name comes first. The flyer's "BARC" beats any map's
  "Hopewell Township, NJ". Otherwise the pad is reverse-geocoded through
  OpenStreetMap's Nominatim. Typing replaces either. A saved flight that already
  has a name is not geocoded again.

**My flights** keeps saved flights in IndexedDB in this browser, each with its
report and, by default, the flight's own files (its flight file as dropped, or
the `.bin`, its `.json` and any base-station log; the flight's `.csv` is derived
from the `.bin` and left out).
Clearing the site's data deletes them, which is why accounts and CSV export
exist.

**Regenerate report** runs a saved flight's own files through the analysis the
page now carries and replaces its report: the way a flight saved before an
update gets that update. `app.js` owns the one worker and hands the flight log a
runner (`logui.setAnalyzer`) that sends its progress to the caller's status line
instead of the Analyze page's panels, waits for the engine (starting it if this
page never opened Analyze) and for any run already going. `flightlog.applyFacts`
decides what moves: the log's columns (results, computer, and date and pad when
the new analysis finds them) take the new analysis, so the entry agrees with the
report it shows; the flyer's columns stay as typed; the id never moves, since it
is the store key and the account's folder. A flight in the account gets the new
report there too. **Regenerate all reports** does every flight that kept its
flight file or `.bin`, one at a time, and lists any that failed. A flight saved without its
files cannot be made again; analyzing its files on the Analyze page and saving
over it does the same thing.

#### Public logs

Public logs come from accounts (see [Accounts](#accounts)): every flyer with a
public flight, and the latest public flights across them. Any public flight has
a shareable link, `#/pilots/@<name>/<id>`, and opening one does not start the
Python engine. A link without the `@` (`#/pilots/<name>/<id>`, the form used
before accounts) goes to the account of that name, which keeps flight ids.

- **A public report never renders same-origin with this page.** The local
  report frame is same-origin with the tool, and a public report is someone
  else's HTML with scripts: rendered there, it could read this page's saved
  flights and the viewer's sign-in. There are two ways to show one, tried in
  this order:
  1. **The tool's service worker** (the end of `sw.js`). It serves the report
     at `account-report/<user id>/<flight id>/report.html`, fetched from the
     account's bucket as a visitor would, and every response carries
     `Content-Security-Policy: sandbox allow-scripts allow-popups
     allow-popups-to-escape-sandbox allow-downloads`, with no
     `allow-same-origin`. So the report has a real address, which the 3D globe
     and the table of contents need, and an opaque origin (`self.origin` is
     `"null"`; storage, IndexedDB and cookies throw). The header holds in a tab
     of its own as well as in the frame, so "Open report in tab" goes there.
     The frame carries `allowfullscreen`: an opaque origin is cross-origin to
     the tool, and without it the browser refuses the replay's and the globe's
     full screen buttons.
     Without the worker the same URL is the site's 404, so a report can never
     arrive there unsandboxed. The page pings `public-report/ping` first (it
     answers `2`): an older worker, or none (private windows), means the next
     option.
  2. **A `srcdoc` frame** sandboxed `allow-scripts allow-popups
     allow-downloads`. It is just as walled off, but has no real address. The
     globe cannot run, and an injected stylesheet folds it away with a line
     saying why. A tab of its own would be same-origin with the tool, so
     "Full screen" is offered instead. A small click handler restores the
     table-of-contents links, which such a frame kills. It runs inside the
     same sandbox, so it adds no reach.
- Entries read from the server are coerced to plain strings and numbers, and
  ids and file names are checked against strict patterns before they reach a
  URL.

`#/help` (the **Help** tab) covers analysis, the log, the account, sharing, and
the failures a flyer is likely to hit. `#/help/<section>` scrolls to one part of
it; the account panel and the log form link there.

`Flight.metadata` is still not read by any module; the log keeps the flyer's
answers in the entry instead.

#### Accounts

A flyer can also keep their log in a **TinkerRocket account**: a Supabase
project (`supabase/`), reached from the page with plain `fetch` (`cloud.js`,
no SDK). Sign-in is an emailed code, with no password. It is off
until `cloud-config.js` names the project; set-up is in
[supabase/README.md](supabase/README.md).

- **Signed in, every save goes to both places.** The account holds the
  entry (the same JSON this browser keeps) in a `flights` row, and
  the report and files in a private bucket under
  `<user id>/<flight id>/`. Files go up before the row, so a row never names a
  report that is not there; a log file goes up once, since its bytes never
  change, and the report again only when it was made again
  (`flightlog.accountChanges`).
- **This browser is a copy.** My flights lists the account's flights and
  this browser's, each once (`flightlog.mergeWithAccount`), and says which
  copies exist. Opening a flight brings the two into step (`syncFlight`):
  the account's copy when it is newer (edited or regenerated elsewhere), this
  browser's sent up when it is. A flight opened on a new device fetches its
  report; its log files come only when something needs them (Regenerate,
  Download flight files).
- **Public is a switch, enforced by the database.** A flight is private
  until **Make public**; its report is then readable by anyone, its log files
  only after **Share its files**, and only once the owner has a public name
  (`#/pilots/@<name>`). The page never decides who may read what: the migration's row
  and storage policies do, and they hold against any client.
- **Reports stay walled off**, as [Public logs](#public-logs) describes.

`dev/mock_supabase.py` answers every call the page makes from memory, with
the database's rules written again in Python and a seeded `@alice` whose
report tries to read the framing page's storage (it must say "blocked").
Point the page at it with
`localStorage.setItem("tr.dev.cloud", JSON.stringify({url: "http://127.0.0.1:8653", key: "dev"}))`.
It tests the page, not the SQL.

### Acceleration on the card

Two cells, because they answer two questions.

- **Max thrust acceleration** is what the motor did: the highest acceleration
  along the rocket (body X, thrust minus drag over mass) that was *held for
  10 ms or more* under thrust. It is the peak of a 20 ms running median, so a
  spike shorter than 10 ms cannot move it however tall it is. Each sample comes
  from the part the flight loop reads: low-G, or high-G where the low-G one
  railed. It used to be the burn's largest single sample, taken from the
  high-G part for the whole burn if one sample railed. On the 10/24 Piercer
  Mini that read 283 G, from a 2 ms ring at liftoff, for a motor that held
  10.5 G. On 15 of the 26 archived flights with a measured burn it overstated
  the motor by more than 2 G. The motor section's peak and thrust-to-weight
  use the same measure.
- **Peak shock** is the hardest knock anywhere in the flight, and when: "at
  touchdown, 75.5 s", "at ejection", "at liftoff", named from the measured
  events. It must hold for two samples in a row, so a single corrupt sample
  cannot set it.

### Deployment & Recovery

Answers the three questions a flyer asks after a recovery, all without needing
any metadata entry:

- **Was apogee called on time?** The lag between the true barometric peak and the
  `alt_apogee` flag, and how far below the peak the vehicle was when it fired.
  Reported in both directions — an early call means still climbing, a late one
  means already descending — because early is the safer and more common tuning
  and calling it "altitude lost" would be wrong by sign.
- **Did the pyro channels do their job?** Per-channel fire time relative to
  apogee, plus continuity. Only an *enabled* channel that failed to fire raises a
  warning; channels configured off are reported as motor ejection, which is the
  normal case for smaller rockets.
- **Was the descent survivable?** Mean descent rate, drogue-to-main transition
  when there is one, and touchdown rate, with a warning above 10 m/s.

### Moving between the two

Each report links to the other from a pill in the top-left — "Detailed data →"
and "← Flight report". The link is only emitted when both files are actually
written (i.e. `--level both`), since a link to a report that was never generated
is worse than no link. In the web tool, the **Report** selector picks which one
to generate.

### Units

A metric/imperial toggle sits in the top-right of every report. Values render in
SI carrying their unit as data attributes, and the toggle rewrites them in place
— including chart y-data and axis labels — so one file serves both systems, the
switch needs no regeneration, and a downloaded report keeps working. The choice
is remembered in `localStorage` and survives moving between the two reports.

Conversions are keyed by *purpose*, not just by unit, because one SI unit can
need more than one imperial idiom: airspeed becomes mph, but descent and
touchdown rates become ft/s, which is how the hobby quotes a sink rate. Units
that read the same in both systems (seconds, G, degrees) must be declared
explicitly, so a typo raises rather than silently passing through unconverted.

### 3D flight path

The flight report carries a rotatable 3D trajectory (`scatter3d`) built from the
nav-filter ENU position, with a grey ground-track shadow at z=0 — a bare line in
space is hard to read, and the shadow is what shows the drift. The scene uses
`aspectmode: "data"` so a 355 m climb over 200 m of drift reads truthfully
instead of being stretched to fill the box.

Two deliberate choices:

- **It costs ~550 KB, not a new library.** We swapped the vendored `plotly-basic`
  bundle (1.07 MB) for `plotly-gl3d` (1.62 MB), which is a superset — it still
  carries the `scatter` type every 2D chart uses. A separate 3D library, or
  Plotly's full bundle at 4.35 MB, would have cost far more.
- **It is windowed to launch→touchdown**, unlike the 2D charts. The nav filter
  runs for the whole session and the pad minutes are thousands of samples piled
  on the origin: slow to draw and not part of the trajectory. Within the window
  nothing is dropped (32,875 points on the sample flight; redraw ~18 ms). The 2D
  viewport renderer does not apply here — it is a windowing scheme over a 1-D x
  axis, and a trajectory has no such axis.

The metric/imperial toggle rescales all three axes and relabels the scene.

### Recovery map

The **Deployment & Recovery** section carries a Leaflet map of the GNSS track
over OpenStreetMap tiles, with the pad and the last fix marked — the fastest way
to work out which field to walk into. Notes:

- **It needs the network at view time**, unlike everything else in the report.
  Opened offline, the track, markers, scale bar and controls still draw (they are
  SVG); only the imagery is missing. The container is styled as graph paper and
  failed tiles resolve to a transparent pixel, so an offline map reads as a plot
  rather than a broken page.
- **Opened from disk or sandboxed, the OSM layer fetches its own tiles.** OSM's
  tile CDN answers a browser request that carries no Referer with an "Access
  blocked" notice tile, served as a valid PNG under HTTP 200, so `errorTileUrl`
  never sees it and the notice is painted as imagery. A `file://` or `blob:`
  page never sends a Referer, and neither does a page with an opaque origin,
  which is what a public report is: the service worker serves it under a CSP
  sandbox, in a tab or in a frame. On such pages the layer fetches each tile
  with the `X-Requested-With` header the OSM wiki names for referrer-less
  clients and hands the image an object URL. Other pages keep the plain `<img>`
  path: they send a Referer, and the header costs a CORS preflight per tile.
  Reports made before the sandbox case was added are widened by the service
  worker as it serves them (`upgradeReport` in sw.js).
- **Tiles are deliberately not cached into the file.** The OSM tile policy
  forbids bulk downloading and states plainly that offline use of
  `tile.openstreetmap.org` is not permitted; a report with baked-in tiles is a
  redistributed tile archive. Degrading gracefully is the compliant option.
- Attribution is required and is left visible in the corner. The tile URL is
  `https://tile.openstreetmap.org/{z}/{x}/{y}.png` — HTTPS, no subdomain
  sharding, both required by the policy.
- **Before shipping this to many customers**, check the policy again. Casual
  human viewing is explicitly permitted, but OSM's tile servers are donated
  infrastructure and a product with a large user base is expected to use its own
  or a commercial tile source.

#### Basemaps, and why not Google

The layer switcher offers the same free basemaps the Android app uses: OSM
streets (default, worldwide) and USGS Imagery / Imagery+Topo / Topo from
`basemap.nationalmap.gov` (satellite, **United States only**). USGS publishes no
tiles above zoom 16, so those layers set `maxNativeZoom: 16` and let Leaflet
upscale — without it a recovery map fitted to a few hundred metres of track sits
past z16 and renders nothing, which looks like a broken layer rather than a
zoom limit.

The Android app's fourth source, Google Satellite, is deliberately **not**
carried over. It is the Google **Map Tiles API** (session token + API key over
`tile.googleapis.com`), not the Maps SDK, and it does not port to a report we
hand to customers:

- The key would sit in plain text in every distributed report. HTTP-referrer
  restrictions cannot protect it — a report opened from `file://` sends no usable
  referrer, and reports get opened from arbitrary hosts.
- Billing is per map load by the *reader*, not per report generated, with no
  automatic cap. Every customer opening a report spends against your account.

This asymmetry is a Google billing-structure fact, not an implementation choice:
their mobile SDKs are free while the equivalent web usage is metered. The
practical consequence is that satellite imagery on the web comes from USGS here,
which costs nothing and needs no key, at the price of US-only coverage. If
worldwide satellite becomes a requirement, that is a paid-tile decision to make
deliberately.
- Leaflet's default marker uses PNGs from a relative `images/` path that does not
  exist in a standalone file, so the map uses `circleMarker` (pure SVG) instead.
  The ENU ground-track chart moved to the detailed report, where exact metres
  off the pad matter more than which field to search.

### Settings snapshot

Detailed-report-only, and shows **configuration only** — the sidecar's measured
results (`max_altitude_m` and friends) belong to the summary card, and printing
them in both places invites the two to disagree. Rendered as grouped tables with
dotted keys (`pyro.ch1.trigger_mode`) rather than a wall of JSON, so it can be
scanned and diffed against another flight.

Raw 1 kHz inertial data lives in the detailed report on purpose: it is several
hundred thousand samples, most of them the rocket sitting on the pad. Keeping it
out is what makes the flight report ~2 MB against the detailed report's ~9 MB
on a 154k-frame flight — and it makes the browser tool roughly 3x faster for the
common case, since the flight report renders no matplotlib figures at all.

## Interactive charts

The report opens with a **Flight Overview** section of six zoomable Plotly
charts — altitude (baro/GNSS/nav filter together), velocity, acceleration,
angular rate, GNSS ground track, and rocket state — with launch, burnout,
apogee and landing marked. Drag to zoom, double-click to reset, drag an axis to
pan, click the legend to hide a series, camera button to save a PNG.

They come from the shared `flight_report` package, so the CLI produces the same
interactive report; nothing about them is browser-tool-specific. The 26 static
matplotlib figures remain below as the full reference set.

Implementation notes worth knowing:

- No Plotly Python dependency. `flight_report/charts.py` builds trace and layout
  dicts by hand and `render.py` serializes them, against the vendored
  `flight_report/vendor/plotly-gl3d.min.js` (1.62 MB, MIT). The Plotly Python
  wheel would cost ~10 MB of download and ~38 MB unpacked in the Pyodide FS.
- The library is inlined once per report, so a downloaded report stays a single
  self-contained file that works offline.
- The altitude chart's y-axis is scaled to the bulk of the data. The ejection
  charge produces a barometric spike near −900 m that would otherwise squash the
  real 0–75 m flight into a few pixels; every sample is still in the chart, and
  the toolbar's Autoscale button fits them.
- **Every sample is embedded at full resolution and nothing is decimated away.**
  Drawing 10^5 SVG points per trace would be slow, so the report ships a small
  viewport renderer: the overview draws a min/max *envelope* (~1200 buckets, so
  every peak and trough survives — an nth-sample decimation would silently drop
  the ejection transient and peak-G spikes), and each zoom re-slices from the
  full arrays. Zoom in far enough and you are looking at raw samples. Measured on
  a 154k-frame flight: 203,193 accelerometer samples draw as 7,200 envelope
  points at full extent, and a 0.05 s window renders its 45 real samples.
- Samples are drawn as **points with no connecting line**, matching the static
  figures — every `plot_*` function in `plot_flight_data_mini` uses `ax.scatter`
  and none use `ax.plot`. A line through the samples reads as continuous data
  and, at full-flight zoom, visually swallows the markers completely. Size and
  opacity scale with density (2 px at 0.45 opacity when thousands are on screen,
  7 px opaque below a few hundred), so a dense run reads as a band of samples
  and a sparse one as individual dots. The GNSS ground track keeps a connecting
  line, since there the order of the points is the information.

## Notes / known limits

- The report header shows the in-browser virtual path
  (`/data/flights/run2/<rocket>/flight_….bin`) where the CLI shows a real one.
  Cosmetic; would need a small change in the shared report template.
- Scipy is deliberately not loaded; `roll_pid` uses its built-in numpy fallback.
- Each run gets a fresh virtual directory, because the analysis discovers
  sidecars and `lora_*` logs by scanning the folder the flight's file is in —
  reusing one directory would let an earlier flight's files leak into a later
  report.
- Payload fetches use `cache: "no-cache"` so a rebuilt `payload/` is never served
  stale from the browser cache. `index.html` / `app.js` / `worker.js` themselves
  are still subject to normal caching — after deploying an update, a hard refresh
  (or waiting out the host's max-age) guarantees users get the new version.
