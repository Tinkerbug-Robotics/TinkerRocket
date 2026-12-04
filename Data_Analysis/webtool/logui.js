/* The flight log's views: the entry form after a report, My flights, the
   public-log set-up, and browsing other flyers' logs.

   Everything is built with createElement and textContent. A public log is
   another person's JSON, and nothing in it may become markup here. */

import * as store from "./store.js";
import * as gh from "./github.js";
import * as cloud from "./cloud.js";
import {
  OUTCOMES, REPO_NAME, accountChanges, accountFiles, accountIsNewer, accountRow, applyDetails, applyFacts,
  canRegenerate, cleanHandle, cleanId, cleanLogin, computerText, emptyIndex,
  flightDir, flightPaths, fmtValue, localStamp, locationSuggestions, mergeWithAccount, motorSuggestions, newEntry,
  parseMotor, placeName, publicEntry, readme, removeFromIndex, sortEntries, toCSV, upsertIndex,
} from "./flightlog.js";
import { accountReportUrl, publicReportUrl, showLocalReport } from "./reports.js";

// Where shared links and a published README send people. Fixed rather than
// taken from location, so a link made while testing on localhost still points
// at the real tool. GitHub Pages serves the tool here (the repository's custom
// domain) and forwards the old tinkerbug-robotics.github.io/TinkerRocket/
// address to it, so links made before the move keep working.
const PUBLIC_SITE = "https://flights.tinkerbugrobotics.com/";

const el = (id) => document.getElementById(id);

function h(tag, attrs, ...kids) {
  const n = document.createElement(tag);
  for (const [k, v] of Object.entries(attrs || {})) {
    if (v == null || v === false) continue;
    if (k === "class") n.className = v;
    else if (k.startsWith("on") && typeof v === "function") n.addEventListener(k.slice(2), v);
    else if (v === true) n.setAttribute(k, "");
    else n.setAttribute(k, v);
  }
  for (const kid of kids.flat(Infinity)) {
    if (kid == null || kid === false) continue;
    n.append(kid instanceof Node ? kid : String(kid));
  }
  return n;
}

function external(href, text) {
  return h("a", { href, target: "_blank", rel: "noopener" }, text);
}

// ---------- units ----------

function imperial() {
  try { return localStorage.getItem("tr-units") === "imperial"; } catch (err) { return false; }
}

/* The report's own metric/imperial switch, same key, so a flyer who reads
   reports in feet reads the log in feet too. */
function fillUnitToggles(root, rerender) {
  for (const box of root.querySelectorAll("[data-units]")) {
    box.replaceChildren(
      ...[["metric", "m"], ["imperial", "ft"]].map(([key, label]) => h("button", {
        type: "button",
        class: (key === "imperial") === imperial() ? "on" : "",
        onclick: () => {
          try { localStorage.setItem("tr-units", key); } catch (err) { /* private window */ }
          rerender();
        },
      }, label))
    );
  }
}

function dateText(e) {
  const d = e.date || {};
  if (d.local) return d.local.slice(0, 10);
  if (d.utc) return d.utc.slice(0, 10);
  return "";
}

/* Which copies of a flight exist, in My flights while signed in. */
function whereChip(where) {
  if (where === "both") return h("span", { class: "pub on", title: "In your account and in this browser" }, "✓ account");
  if (where === "account") return h("span", { class: "pub on", title: "In your account; opening it brings it into this browser" }, "account");
  return h("span", { class: "pub", title: "Not in your account yet" }, "this browser only");
}

function outcomeChip(key) {
  const o = OUTCOMES.find((x) => x.key === key);
  return o ? h("span", { class: `outcome ${o.key}` }, o.label) : "";
}

// ---------- tables ----------

function logTable(entries, { href, pilot = null, publicCol = false, whereCol = false }) {
  if (!entries.length) return h("p", { class: "empty" }, "No flights yet.");
  const imp = imperial();
  const head = h("tr", null,
    h("th", null, "Date"),
    pilot ? h("th", null, "Flyer") : null,
    h("th", null, "Rocket"),
    h("th", null, "Motor"),
    h("th", null, "Location"),
    h("th", null, "Computer"),
    h("th", { class: "num" }, "Apogee"),
    h("th", { class: "num" }, "Max speed"),
    h("th", null, "Outcome"),
    whereCol ? h("th", null, "Saved") : null,
    publicCol ? h("th", null, "Public") : null,
  );
  const rows = sortEntries(entries).map((e) => {
    const link = href(e);
    const tr = h("tr", { onclick: (ev) => { if (!ev.target.closest("a")) location.hash = link; } },
      h("td", { class: "nowrap" }, h("a", { href: link }, dateText(e) || "—")),
      pilot ? h("td", null, pilot(e)) : null,
      h("td", null,
        h("div", { class: "rocket" }, e.rocket || ""),
        e.notes ? h("div", { class: "note", title: e.notes }, e.notes) : null),
      h("td", { class: "nowrap" }, e.motor || ""),
      h("td", { class: "place" }, (e.location && e.location.name) || ""),
      h("td", { class: "nowrap" }, computerText(e.computer)),
      h("td", { class: "num" }, fmtValue(e.results && e.results.apogee_m, "m", imp)),
      h("td", { class: "num" }, fmtValue(e.results && e.results.max_speed_mps, "m/s", imp)),
      h("td", null, outcomeChip(e.outcome)),
      whereCol ? h("td", { class: "nowrap" }, whereChip(e.where)) : null,
      publicCol ? h("td", null, e.published || (e.cloud && e.cloud.public)
        ? h("span", { class: "pub on" }, "✓ public")
        : h("span", { class: "pub" }, "—")) : null,
    );
    return tr;
  });
  return h("div", { class: "table-wrap" },
    h("table", { class: "log" }, h("thead", null, head), h("tbody", null, rows)));
}

// ---------- location ----------

async function reverseGeocode(pad) {
  // Nominatim's usage policy: an identifying Referer (the browser sends ours),
  // and at most one request a second — one per report is far inside that.
  const url = new URL("https://nominatim.openstreetmap.org/reverse");
  url.search = new URLSearchParams({
    format: "jsonv2", lat: String(pad.lat), lon: String(pad.lon), zoom: "14", addressdetails: "1",
    "accept-language": navigator.language || "en",
  });
  const ctl = new AbortController();
  const timer = setTimeout(() => ctl.abort(), 8000);
  try {
    const resp = await fetch(url, { signal: ctl.signal });
    if (!resp.ok) return null;
    return placeName(await resp.json()) || null;
  } catch (err) {
    return null;
  } finally {
    clearTimeout(timer);
  }
}

function osmLink(pad) {
  const lat = pad.lat.toFixed(5);
  const lon = pad.lon.toFixed(5);
  return `https://www.openstreetmap.org/?mlat=${lat}&mlon=${lon}#map=15/${lat}/${lon}`;
}

// ---------- the entry form ----------

/* One form for a new flight and for editing a saved one. `facts` is what the
   log said (read-only here); `values` the flyer's columns so far. */
function entryForm(form, { values, facts, entries, submitLabel, extras, onSubmit }) {
  const v = values || {};
  const f = facts || {};
  const state = { locationSource: v.locationSource || null, touched: !!v.locationName };

  const rocket = h("input", { type: "text", name: "rocket", value: v.rocket || "", required: true });

  const motorList = h("datalist", { id: `motors-${Math.random().toString(36).slice(2)}` },
    motorSuggestions(entries).map((m) => h("option", { value: m })));
  const motor = h("input", {
    type: "text", name: "motor", value: v.motor || "", list: motorList.id,
    placeholder: "e.g. H130W-8",
  });
  const motorHint = h("div", { class: "hint" });
  const describeMotor = () => {
    const m = parseMotor(motor.value);
    motorHint.textContent = !motor.value.trim() ? "" : m
      ? `${m.impulse} impulse class${m.delay ? ` · ${m.delay === "P" ? "plugged" : m.delay + " s delay"}` : ""}`
      : "";
  };
  motor.addEventListener("input", describeMotor);
  describeMotor();

  const loc = h("input", {
    type: "text", name: "location", value: v.locationName || "", placeholder: "Club or field",
  });
  const chips = h("div", { class: "chips" });
  const locHint = h("div", { class: "hint" });
  const sayWhere = () => {
    const src = state.locationSource;
    locHint.textContent = src === "log" ? "Suggested from your earlier flights here — type to change."
      : src === "map" ? "Suggested from the GNSS pad position — type a club or field name to change."
      : "";
  };
  loc.addEventListener("input", () => {
    state.touched = true;
    state.locationSource = loc.value.trim() ? "manual" : null;
    for (const c of chips.children) c.classList.remove("on");
    sayWhere();
  });
  const suggestions = [];
  const drawChips = () => {
    chips.replaceChildren(...suggestions.map((s) => h("button", {
      type: "button",
      class: `chip${loc.value === s.name ? " on" : ""}`,
      title: s.detail,
      onclick: () => {
        loc.value = s.name;
        state.locationSource = s.source;
        state.touched = true;
        drawChips();
        sayWhere();
      },
    }, s.name, h("span", { class: "muted" }, s.detail))));
  };
  const offer = (list) => {
    for (const s of list) if (!suggestions.some((x) => x.name === s.name)) suggestions.push(s);
    if (!state.touched && suggestions[0]) {
      loc.value = suggestions[0].name;
      state.locationSource = suggestions[0].source;
    }
    drawChips();
    sayWhere();
  };
  const pad = f.pad || (v.pad && v.pad.lat != null ? v.pad : null);
  if (pad) {
    offer(locationSuggestions(pad, entries, null));
    // Only asked while the field is empty: a saved flight that already has a
    // name does not send its pad to OpenStreetMap every time it is opened.
    if (!v.locationName) {
      reverseGeocode(pad).then((name) => {
        if (name) offer(locationSuggestions(pad, entries, name).filter((s) => s.source === "map"));
      });
    }
  }
  sayWhere();

  const outcome = h("div", { class: "seg", role: "radiogroup" },
    OUTCOMES.map((o) => h("label", { class: o.key },
      h("input", { type: "radio", name: "outcome", value: o.key, checked: v.outcome === o.key }),
      o.label)));

  const notes = h("textarea", {
    name: "notes", rows: "3", placeholder: "How it went: recovery, damage, what to change next time",
  });
  notes.value = v.notes || "";

  const imp = imperial();
  const r = f.results || f;
  const comp = f.computer || f;
  const stamp = f.date ? f.date : localStamp(f.date_utc, Intl.DateTimeFormat().resolvedOptions().timeZone);
  const when = stamp && (stamp.local || stamp.utc);
  const fromName = (f.date ? f.date.source : f.date_source) === "filename";
  const factSpans = [
    when ? h("span", { title: fromName ? "From the file name (the log had no GNSS time)" : "From the GNSS clock at liftoff" },
      h("b", null, when)) : null,
    comp.board ? h("span", {
      title: comp.board_asserted
        ? "As the firmware image was built for; the board had no revision of its own stored"
        : "The board's own stored revision",
    }, "Computer ", h("b", null, comp.board)) : (f.firmware || comp.firmware) ? h("span", {
      title: "The board started writing its revision into the log with settings frame v9",
    }, "Computer ", h("span", { class: "muted" }, "not recorded")) : null,
    comp.firmware ? h("span", {
      title: comp.firmware_dirty ? "Built with uncommitted changes" : "Firmware git commit",
    }, "Firmware ", h("b", null, comp.firmware + (comp.firmware_dirty ? "+" : ""))) : null,
    r.apogee_m != null ? h("span", null, "Apogee ", h("b", null, fmtValue(r.apogee_m, "m", imp))) : null,
    r.max_speed_mps != null ? h("span", null, "Max speed ", h("b", null, fmtValue(r.max_speed_mps, "m/s", imp))) : null,
    r.flight_time_s != null ? h("span", null, "Flight ", h("b", null, `${r.flight_time_s.toFixed(1)} s`)) : null,
  ].filter(Boolean);

  const status = h("span", { class: "status" });
  const submit = h("button", { type: "submit" }, submitLabel);

  form.replaceChildren(
    h("div", { class: "form-grid" },
      h("label", null, "Rocket"), rocket,
      h("label", null, "Motor"), h("div", null, motor, motorList, motorHint),
      h("label", null, "Location"), h("div", null, loc, chips, locHint,
        pad ? h("div", { class: "hint" },
          `Pad ${pad.lat.toFixed(5)}, ${pad.lon.toFixed(5)} · `, external(osmLink(pad), "map")) : null),
      h("label", null, "Outcome"), h("div", null, outcome),
      h("label", null, "Notes"), notes,
      factSpans.length ? h("label", null, "From the log") : null,
      factSpans.length ? h("div", { class: "facts" }, factSpans) : null,
      f.error ? h("label", null, "From the log") : null,
      f.error ? h("div", { class: "hint" }, `Could not read the log's own details (${f.error}); fill in what you know.`) : null,
      extras ? h("label", null, "") : null,
      extras ? extras.node : null,
    ),
    h("div", { class: "form-actions" }, submit, status),
  );

  form.onsubmit = async (ev) => {
    ev.preventDefault();
    const checked = form.querySelector('input[name="outcome"]:checked');
    const details = {
      rocket: rocket.value,
      motor: motor.value,
      locationName: loc.value,
      locationSource: loc.value.trim() ? state.locationSource || "manual" : null,
      outcome: checked ? checked.value : null,
      notes: notes.value,
    };
    submit.disabled = true;
    status.className = "status";
    status.textContent = "Saving…";
    try {
      const said = await onSubmit(details, extras ? extras.read() : {}, (msg) => { status.textContent = msg; });
      status.className = "status ok";
      status.replaceChildren(...(Array.isArray(said) ? said : [said || "Saved"]));
    } catch (err) {
      status.className = "status err";
      status.textContent = String(err.message || err);
    } finally {
      submit.disabled = false;
    }
  };
}

// ---------- after a report ----------

let navCount = () => {};
export function onCountChange(fn) { navCount = fn; }

async function refreshCount() {
  try {
    const local = await store.listFlights();
    const rows = cloud.signedIn() ? await accountRows().catch(() => null) : null;
    navCount((rows ? mergeWithAccount(local, rows) : local).length);
  } catch (err) {
    navCount(null);
  }
}

/* The flight's files worth keeping: the log, its sidecar, and base-station
   logs. A flight's .csv is left out — it is exported from the .bin, nothing
   reads it, and it is often the largest file dropped. */
function keptFiles(files) {
  const stems = new Set(files.filter((f) => /\.bin$/i.test(f.name)).map((f) => f.name.replace(/\.bin$/i, "")));
  return files.filter((f) => !(/\.csv$/i.test(f.name) && stems.has(f.name.replace(/\.csv$/i, ""))));
}

function mb(bytes) {
  return `${(bytes / 1e6).toFixed(1)} MB`;
}

export async function offerEntry({ html, facts, files, rocketName }) {
  const panel = el("log-panel");
  panel.hidden = false;
  const entries = await store.listFlights().catch(() => []);
  const conn = gh.savedConnection();
  const acct = cloud.me();
  el("log-where").textContent = acct
    ? "Optional. Saved in this browser and your account; make it public if you want others to see it."
    : "Optional. Saved in this browser; publish it if you want others to see it.";
  const profile = acct ? await cloud.myProfile().catch(() => null) : null;
  const keep = keptFiles(files);
  const keepBytes = keep.reduce((n, f) => n + f.blob.size, 0);
  const tz = Intl.DateTimeFormat().resolvedOptions().timeZone;

  // The same flight saved before — same file, same liftoff — is updated in
  // place rather than saved twice, and its answers come back into the form.
  const draft = newEntry(facts, { rocket: rocketName }, new Date(), tz);
  const prior = entries.find((e) => e.source_file && e.source_file === draft.source_file
    && (e.date && e.date.utc) === draft.date.utc);

  const keepBox = h("input", { type: "checkbox", checked: true });
  const pubBox = h("input", { type: "checkbox", checked: !!conn });
  const acctBox = h("input", { type: "checkbox", checked: true });
  const acctPubBox = h("input", {
    type: "checkbox",
    checked: !!(prior && prior.cloud && prior.cloud.public),
    disabled: !(profile && profile.handle),
  });
  const dataBox = h("input", { type: "checkbox", checked: true });
  const dataRow = h("label", null, dataBox, "Include the flight's files, so others can analyze it themselves");
  const syncData = () => {
    acctPubBox.disabled = !acctBox.checked || !(profile && profile.handle);
    if (acctPubBox.disabled) acctPubBox.checked = false;
    dataBox.disabled = !keepBox.checked || !((conn && pubBox.checked) || acctPubBox.checked);
    dataRow.style.opacity = dataBox.disabled ? ".5" : "";
  };
  for (const b of [keepBox, pubBox, acctBox, acctPubBox]) b.addEventListener("change", syncData);
  syncData();

  const extras = {
    node: h("div", { class: "checks" },
      h("label", null, keepBox, `Keep the flight's files with it (${mb(keepBytes)}) — needed to publish them later`),
      acct ? [
        h("label", null, acctBox, prior && prior.cloud ? "Update the copy in my account (" : "Save to my account (",
          h("b", null, acct.email), ")"),
        h("label", null, acctPubBox, "Make it public",
          profile && profile.handle ? [" as ", h("b", null, `@${profile.handle}`)]
            : h("span", { class: "hint" }, " (pick a public name in ", h("a", { href: "#/flights" }, "My flights"), " first)")),
      ] : cloud.enabled()
        ? h("span", { class: "hint" }, "Saved in this browser only. ",
          h("a", { href: "#/flights" }, "Sign in"), " to keep your flights in an account, on every device.")
        : null,
      conn
        ? h("label", null, pubBox, "Publish to my GitHub log (", h("b", null, conn.owner), ")")
        : cloud.enabled() ? null : h("span", { class: "hint" }, "Want others to see it? ",
          h("a", { href: "#/flights" }, "Set up a public log"), " in My flights."),
      (conn || acct) ? dataRow : null,
    ),
    read: () => ({
      keepData: keepBox.checked,
      publish: !!conn && pubBox.checked,
      account: !!acct && acctBox.checked,
      accountPublic: !!acct && acctBox.checked && acctPubBox.checked,
      includeData: keepBox.checked && dataBox.checked,
    }),
  };

  entryForm(el("log-form"), {
    values: prior ? {
      rocket: prior.rocket, motor: prior.motor, locationName: prior.location.name,
      locationSource: prior.location.source, outcome: prior.outcome, notes: prior.notes,
    } : { rocket: rocketName },
    facts,
    entries,
    submitLabel: prior ? "Update saved flight" : "Save to my flights",
    extras,
    onSubmit: async (details, opts, say) => {
      const all = await store.listFlights();
      const before = all.find((e) => e.id === (prior && prior.id))
        || all.find((e) => e.source_file === draft.source_file && e.date.utc === draft.date.utc);
      let entry = newEntry(facts, details, new Date(), tz);
      if (before) {
        entry.id = before.id;
        entry.created = before.created;
        entry.published = before.published || null;
        entry.cloud = before.cloud || null;
        await store.deleteFlight(before.id);
      }
      entry.files.report = "report.html";
      entry.report_made = entry.updated;
      entry.files.data = opts.keepData ? keep.map((f) => f.name) : [];
      entry.keepData = opts.keepData;
      await store.saveFlight(entry, [
        { name: "report.html", blob: new Blob([html], { type: "text/html" }) },
        ...(opts.keepData ? keep.map((f) => ({ name: `data/${f.name}`, blob: f.blob })) : []),
      ]);
      store.persist();
      refreshCount();
      const open = h("a", { href: `#/flights/${entry.id}` }, "open it in My flights");
      const said = ["Saved"];
      if (opts.account) {
        say("Saved here. Sending it to your account…");
        entry = await saveToAccount(entry, {
          isPublic: opts.accountPublic, shareData: opts.includeData, replaceReport: true,
        }, say);
        said.push(entry.cloud.public ? " to your account, public" : " to your account");
      }
      if (opts.publish || entry.published) {
        say("Publishing to GitHub…");
        entry = await publishFlight(entry, { includeData: opts.includeData, replaceReport: true }, say);
        said.push(", and published to GitHub");
      }
      return [said.join(""), " — ", open, "."];
    },
  });
}

export function hideEntry() {
  el("log-panel").hidden = true;
}

// ---------- publishing ----------

function publisher() {
  const conn = gh.savedConnection();
  if (!conn) throw new Error("Connect a public log first (My flights → Public flight log).");
  return new gh.Publisher(conn.owner, conn.token);
}

function explain(err) {
  if (err instanceof gh.GitHubError) {
    if (err.status === 401) return new Error("GitHub no longer accepts the saved token — it may have expired. Reconnect in My flights.");
    if (err.status === 403) return new Error(`GitHub refused the write (${err.message}). The token needs Contents: Read and write on ${REPO_NAME}.`);
    if (err.status === 404) return new Error(`GitHub cannot find ${REPO_NAME} for this token. Check the token has access to it.`);
  }
  return err;
}

/* Put one saved flight in the public log, or bring its public copy up to
   date. The report and files go up only when the public copy lacks them — an
   edit to the notes should not re-send 9 MB. */
async function publishFlight(entry, { includeData, replaceReport = false }, say = () => {}) {
  const pub = publisher();
  const dir = flightDir(entry.id);
  const shareData = includeData && (entry.files.data || []).length > 0;
  const out = publicEntry(entry);
  if (!shareData) out.files.data = [];
  try {
    await pub.check();
    await gh.updateLog(pub, async (index) => {
      const base = index || emptyIndex(pub.owner);
      const prev = base.flights.find((e) => e.id === entry.id);
      const changes = {};
      if (replaceReport || !prev || !(prev.files && prev.files.report)) {
        say("Uploading the report…");
        changes[`${dir}/report.html`] = await store.getBlob(entry.id, "report.html");
      }
      const had = new Set((prev && prev.files && prev.files.data) || []);
      if (shareData) {
        for (const name of out.files.data) {
          if (had.has(name)) continue;
          say(`Uploading ${name}…`);
          const blob = await store.getBlob(entry.id, `data/${name}`);
          if (!blob) throw new Error(`${name} is no longer saved in this browser.`);
          changes[`${dir}/data/${name}`] = blob;
        }
      }
      // Files the public copy has and this one no longer shares.
      const keep = new Set(flightPaths(out));
      if (prev) for (const p of flightPaths(prev)) if (!keep.has(p)) changes[p] = null;
      const next = upsertIndex(base, out);
      next.pilot = { ...(next.pilot || {}), login: pub.owner };
      changes["README.md"] = readme(next, PUBLIC_SITE);
      say("Committing…");
      return {
        index: next,
        changes,
        message: `${prev ? "Update" : "Add"} ${entry.rocket}${entry.date.local ? ` (${entry.date.local})` : ""}`,
      };
    });
  } catch (err) {
    throw explain(err);
  } finally {
    indexCache.delete(pub.owner);
  }
  const done = { ...entry, published: { owner: pub.owner, at: new Date().toISOString(), data: shareData } };
  await store.putFlight(done);
  return done;
}

async function unpublishFlight(entry) {
  const pub = publisher();
  try {
    await gh.updateLog(pub, async (index) => {
      const base = index || emptyIndex(pub.owner);
      const prev = base.flights.find((e) => e.id === entry.id);
      const changes = {};
      for (const p of flightPaths(prev || entry)) changes[p] = null;
      const next = removeFromIndex(base, entry.id);
      changes["README.md"] = readme(next, PUBLIC_SITE);
      return { index: next, changes, message: `Remove ${entry.rocket}${entry.date.local ? ` (${entry.date.local})` : ""}` };
    });
  } catch (err) {
    throw explain(err);
  } finally {
    indexCache.delete(pub.owner);
  }
  const done = { ...entry, published: null };
  await store.putFlight(done);
  return done;
}

function publicLink(owner, id) {
  return `${PUBLIC_SITE}#/pilots/${encodeURIComponent(owner)}/${id}`;
}

// ---------- the account ----------

/* Signed in, the account holds the flyer's flights and this browser keeps
   copies of the ones opened here. Every save goes to both. The account's
   rules (supabase/migrations/) decide what anyone else may read; nothing
   here is trusted to. */

function accountLink(handle, id) {
  return `${PUBLIC_SITE}#/pilots/@${encodeURIComponent(handle)}/${id}`;
}

let rowsCache = null;

function accountRows() {
  if (!rowsCache) {
    rowsCache = cloud.listMine();
    rowsCache.catch(() => { rowsCache = null; });
  }
  return rowsCache;
}

function forgetAccountRows() {
  rowsCache = null;
}

let profileCache = null;

function accountProfile() {
  if (!profileCache) {
    profileCache = cloud.myProfile();
    profileCache.catch(() => { profileCache = null; });
  }
  return profileCache;
}

function cloudState(row) {
  return { public: !!row.is_public, data: !!row.share_data, updated_at: row.updated_at || null };
}

/* Put one flight in the account, or bring the account's copy up to date: the
   files it lacks first (and the report, when it was made again), then the
   row, then the files the flight no longer has. `isPublic` and `shareData`
   left undefined keep what the account had. */
async function saveToAccount(entry, { isPublic, shareData, replaceReport = false } = {}, say = () => {}) {
  const prev = await cloud.getMine(entry.id);
  const { send, drop } = accountChanges(entry, prev && prev.entry, { replaceReport });
  for (const name of send) {
    say(name === "report.html" ? "Uploading the report…" : `Uploading ${name.replace(/^data\//, "")}…`);
    const blob = await store.getBlob(entry.id, name);
    if (!blob) throw new Error(`${name} is no longer saved in this browser, so it cannot go to the account.`);
    await cloud.upload(entry.id, name, blob);
  }
  say("Saving to your account…");
  const row = await cloud.putFlight(accountRow(entry, {
    isPublic: isPublic === undefined ? !!(prev && prev.is_public) : isPublic,
    shareData: shareData === undefined ? !!(prev && prev.share_data) : shareData,
  }));
  if (drop.length) await cloud.remove(entry.id, drop).catch(() => { /* left over; costs space only */ });
  const done = { ...entry, cloud: cloudState(row) };
  await store.putFlight(done);
  forgetAccountRows();
  return done;
}

/* The account's copy of a flight into this browser: the entry, and the
   report when this browser has none or an older one. The log files stay on
   the server until something needs them (flightBlob). */
async function pullFlight(row, local) {
  const entry = {
    ...row.entry,
    id: row.id,
    keepData: local ? local.keepData : true,
    published: local ? local.published || null : null,
    cloud: cloudState(row),
  };
  const files = [];
  const stale = !local || (row.entry.report_made || "") !== (local.report_made || "")
    || !(await store.getBlob(row.id, "report.html"));
  if (stale && entry.files && entry.files.report) {
    files.push({ name: "report.html", blob: await cloud.download(cloud.me().id, row.id, "report.html") });
  }
  await store.saveFlight(entry, files);
  return entry;
}

/* A file of a saved flight, from this browser, or else from the account
   (and kept here after). Null when neither has it. */
async function flightBlob(e, name) {
  const local = await store.getBlob(e.id, name);
  if (local) return local;
  if (!e.cloud || !cloud.signedIn()) return null;
  try {
    const blob = await cloud.download(cloud.me().id, e.id, name);
    await store.putBlob(e.id, name, blob);
    return blob;
  } catch (err) {
    if (err instanceof cloud.NotFound) return null;
    throw err;
  }
}

async function removeFromAccount(e) {
  const row = await cloud.getMine(e.id);
  if (row) {
    // The row first, so the flight stops being listed or readable before
    // its files go.
    await cloud.deleteRow(e.id);
    await cloud.remove(e.id, accountFiles(row.entry)).catch(() => { /* left over; costs space only */ });
  }
  forgetAccountRows();
  const local = await store.getFlight(e.id);
  if (local) await store.putFlight({ ...local, cloud: null });
}

/* Bring one flight's two copies into step when it is opened: the account's
   when it is newer, this browser's sent up when it is. Returns the entry to
   show, or null if neither has it. Offline or signed out, this browser's. */
async function syncFlight(id, say = () => {}) {
  const local = await store.getFlight(id).catch(() => null);
  if (!cloud.signedIn()) return local || null;
  let row;
  try {
    row = await cloud.getMine(id);
  } catch (err) {
    return local || null;
  }
  if (!row) {
    // Gone from the account (removed in another browser): this copy stays.
    if (local && local.cloud) {
      const e = { ...local, cloud: null };
      await store.putFlight(e);
      return e;
    }
    return local || null;
  }
  if (accountIsNewer(local, row)) return pullFlight(row, local);
  const newerHere = local && ((local.updated || "") > (row.entry.updated || "")
    || (local.report_made || "") > (row.entry.report_made || ""));
  if (newerHere) {
    say("Sending this browser's newer copy to your account…");
    return saveToAccount(local, {
      replaceReport: (local.report_made || "") > (row.entry.report_made || ""),
    });
  }
  const e = { ...local, cloud: cloudState(row) };
  await store.putFlight(e);
  return e;
}

// ---------- making a report again ----------

let analyzer = null;

/* app.js hands over its runner: the one Python worker belongs to it. */
export function setAnalyzer(fn) {
  analyzer = fn;
}

/* One saved flight's report made again from its own saved files, with the
   analysis this page now carries. The report and the log's columns are
   replaced (applyFacts); the flyer's answers stay; a public copy is brought up
   to date when this browser can still write to it. Returns the saved entry. */
async function regenerateFlight(e, say = () => {}) {
  if (!analyzer) throw new Error("The analysis engine is not available on this page.");
  if (!canRegenerate(e)) {
    throw new Error("This flight was saved without its .bin, so its report cannot be made again. "
      + "Analyze the flight's files and save over it instead.");
  }
  const files = [];
  for (const name of e.files.data) {
    if (e.where === "account" || !(await store.getBlob(e.id, `data/${name}`))) say(`Fetching ${name} from your account…`);
    const blob = await flightBlob(e, `data/${name}`);
    if (blob) files.push({ name, blob });
  }
  const { html, facts } = await analyzer(files, e.rocket, say);
  let next = applyFacts(e, facts, new Date());
  next.files = { ...next.files, report: "report.html" };
  await store.saveFlight(next, [{ name: "report.html", blob: new Blob([html], { type: "text/html" }) }]);
  if (next.cloud && cloud.signedIn()) {
    say("Report made again. Updating your account's copy…");
    next = await saveToAccount(next, { replaceReport: true }, say);
  }
  if (next.published && gh.savedConnection()) {
    say("Report made again. Updating the public copy…");
    next = await publishFlight(next, { includeData: !!next.published.data, replaceReport: true }, say);
  }
  return next;
}

// ---------- My flights ----------

async function renderFlights() {
  const view = el("view-flights");
  let local = [];
  let storeFailed = false;
  try {
    local = await store.listFlights();
  } catch (err) {
    storeFailed = true;
  }
  const signedIn = cloud.signedIn();
  let rows = null;
  let rowsFailed = null;
  if (signedIn) {
    try {
      rows = await accountRows();
    } catch (err) {
      rowsFailed = err;
    }
  }
  const entries = rows ? mergeWithAccount(local, rows) : local;
  // A sign-in the server no longer takes ends here: cloud.js has signed this
  // browser out, and the panels below draw as signed out.
  const expired = signedIn && !cloud.signedIn();
  navCount(entries.length);
  fillUnitToggles(view, renderFlights);
  const where = el("flights-where");
  where.textContent = !cloud.enabled()
    ? "Kept in this browser. Clearing the site's data deletes them, so publish or export the ones you want to keep."
    : signedIn && !expired
      ? `In your account (${cloud.me().email}), so they are on every device you sign in on. Opening one keeps a copy in this browser too.`
      : "Kept in this browser only. Sign in below to keep them in your account instead, on every device.";
  el("flights-list").replaceChildren(...[
    storeFailed ? h("p", { class: "status err" },
      "This browser would not open its saved-flights store (private windows often refuse).") : null,
    rowsFailed ? h("p", { class: "status err" }, expired
      ? `${rowsFailed.message || rowsFailed} Showing this browser's flights.`
      : `Could not read your account (${rowsFailed.message || rowsFailed}). Showing this browser's flights.`) : null,
    entries.length
      ? logTable(entries, {
        href: (e) => `#/flights/${e.id}`,
        publicCol: !!gh.savedConnection() || signedIn,
        whereCol: !!rows,
      })
      : h("p", { class: "empty" }, "No saved flights yet. Analyze a flight, then save it from the form under the progress list."),
  ].filter(Boolean));
  el("export-csv").onclick = () => {
    const blob = new Blob([toCSV(entries)], { type: "text/csv" });
    const a = h("a", { href: URL.createObjectURL(blob), download: "tinkerrocket-flight-log.csv" });
    a.click();
  };
  el("export-csv").disabled = !entries.length;
  const able = entries.filter(canRegenerate);
  const regenAll = el("regen-all");
  regenAll.disabled = !able.length || regenAllRunning;
  regenAll.title = able.length
    ? `Make the report again for the ${able.length} saved flight${able.length === 1 ? "" : "s"} that kept ${able.length === 1 ? "its" : "their"} files, with this page's analysis`
    : "No saved flight kept its files, so none can be made again";
  regenAll.onclick = () => regenerateAll(able, entries.length - able.length);
  renderAccountPanel(el("account-panel"), entries, !!rows);
  renderPublicPanel(entries);
}

let regenAllRunning = false;

/* Every saved flight that kept its files, made again one at a time. A flight
   that fails is reported and the rest carry on. */
async function regenerateAll(list, skipped) {
  if (regenAllRunning || !list.length) return;
  const conn = gh.savedConnection();
  const pub = conn ? list.filter((e) => e.published).length : 0;
  const n = list.length;
  if (!confirm(`Make the report again for ${n} saved flight${n === 1 ? "" : "s"} with this version of the analysis?`
    + ` They run one at a time, about a minute each${pub ? `, and the ${pub} in your public log ${pub === 1 ? "is" : "are"} updated there too` : ""}.`
    + " Your motor, location, outcome and notes are kept.")) return;
  regenAllRunning = true;
  const btn = el("regen-all");
  const status = el("regen-status");
  btn.disabled = true;
  status.hidden = false;
  status.className = "status";
  let ok = 0;
  const failed = [];
  for (const [i, e] of list.entries()) {
    const name = `${e.rocket}${dateText(e) ? ` (${dateText(e)})` : ""}`;
    try {
      await regenerateFlight(e, (m) => { status.textContent = `${i + 1} of ${n}, ${name}: ${m}`; });
      ok += 1;
    } catch (err) {
      failed.push(`${name}: ${err.message || err}`);
    }
  }
  regenAllRunning = false;
  status.className = failed.length ? "status err" : "status ok";
  status.replaceChildren(h("span", null,
    ok === n ? (n === 1 ? "Made the report again." : `Made all ${n} reports again.`)
      : `Made ${ok} of ${n} reports again.`,
    skipped ? ` ${skipped} saved without ${skipped === 1 ? "its" : "their"} files ${skipped === 1 ? "was" : "were"} left as ${skipped === 1 ? "it was" : "they were"}.` : "",
    failed.map((f) => [h("br"), f])));
  if (!el("view-flights").hidden) renderFlights();
}

// ---------- the account panel ----------

function gb(bytes) {
  return bytes >= 1e9 ? `${(bytes / 1e9).toFixed(1)} GB` : `${Math.round(bytes / 1e6)} MB`;
}

/* My flights' account panel: sign in, or, signed in, the public name, the
   room used, sending up flights that are only in this browser, signing out
   and leaving. */
function renderAccountPanel(panel, entries, haveRows) {
  if (!cloud.enabled()) {
    panel.hidden = true;
    return;
  }
  panel.hidden = false;
  if (!cloud.signedIn()) {
    renderSignIn(panel);
    return;
  }
  const u = cloud.me();
  const status = h("span", { class: "status" });
  const room = h("span", { class: "hint" });
  const handleBox = h("div");
  // Which flights are only here is known only once the account was read.
  const onlyHere = haveRows ? entries.filter((e) => e.where === "browser") : [];
  const n = onlyHere.length;
  const upload = haveRows ? h("button", {
    type: "button", class: "secondary", disabled: !n,
    onclick: async () => {
      upload.disabled = true;
      status.className = "status";
      const failed = [];
      for (const [i, e] of onlyHere.entries()) {
        const name = `${e.rocket}${dateText(e) ? ` (${dateText(e)})` : ""}`;
        try {
          await saveToAccount(e, { isPublic: false, shareData: false },
            (m) => { status.textContent = `${i + 1} of ${n}, ${name}: ${m}`; });
        } catch (err) {
          failed.push(`${name}: ${err.message || err}`);
        }
      }
      if (failed.length) {
        status.className = "status err";
        status.replaceChildren(`Sent ${n - failed.length} of ${n}.`, failed.map((f) => [h("br"), f]));
        upload.disabled = false;
      } else {
        renderFlights();
      }
    },
  }, n ? `Send ${n} flight${n === 1 ? "" : "s"} from this browser to your account` : "Every flight here is in your account")
    : null;
  const leave = h("button", {
    type: "button", class: "secondary",
    onclick: async () => {
      if (!confirm("Delete your TinkerRocket account, every flight in it and every file? "
        + "Public links to your flights stop working. This cannot be undone. "
        + "Flights saved in this browser stay here.")) return;
      if (!confirm(`Last check: delete the account for ${u.email}?`)) return;
      leave.disabled = true;
      status.className = "status";
      try {
        await cloud.deleteAccount((m) => { status.textContent = m; });
        for (const e of await store.listFlights()) if (e.cloud) await store.putFlight({ ...e, cloud: null });
        profileCache = null;
        forgetAccountRows();
        renderFlights();
      } catch (err) {
        status.className = "status err";
        status.textContent = String(err.message || err);
        leave.disabled = false;
      }
    },
  }, "Delete my account");
  panel.replaceChildren(
    h("div", { class: "panel-head" },
      h("h2", null, "Your account"),
      h("a", { href: "#/help/account" }, "Help")),
    h("p", null, "Signed in as ", h("b", null, u.email), ". ", room),
    handleBox,
    h("div", { class: "actions" },
      upload,
      h("button", {
        type: "button", class: "secondary",
        onclick: async () => {
          await cloud.signOut();
          profileCache = null;
          forgetAccountRows();
          renderFlights();
        },
      }, "Sign out"),
      status),
    h("details", { class: "leave" },
      h("summary", null, "Delete my account"),
      h("p", { class: "hint" }, "Deletes the account, every flight in it and every file, on the server. ",
        "Copies saved in this browser stay. Export CSV first if you want the log."),
      leave),
  );
  accountProfile().then((p) => drawHandle(handleBox, p), (err) => {
    handleBox.replaceChildren(h("p", { class: "status err" }, `Could not read your profile (${err.message || err}).`));
  });
  cloud.usage().then(({ used, quota }) => {
    room.textContent = quota ? `Files: ${gb(used)} of ${gb(quota)}.` : `Files: ${gb(used)}.`;
  }, () => { /* shown only when known */ });
}

/* The public name: shown with a Change link once chosen, asked for until
   then. Without one nothing can be made public (the database refuses). */
function drawHandle(box, profile, editing = false) {
  if (profile.handle && !editing) {
    box.replaceChildren(h("p", null, "Public name ",
      h("a", { href: `#/pilots/@${encodeURIComponent(profile.handle)}` }, `@${profile.handle}`),
      ". Your public flights are listed under it. ",
      h("button", { type: "button", class: "linky", onclick: () => drawHandle(box, profile, true) }, "Change")));
    return;
  }
  const input = h("input", {
    type: "text", value: profile.handle || "", placeholder: "e.g. chris-p", "aria-label": "Public name",
    autocomplete: "off", spellcheck: "false", maxlength: "31",
  });
  const status = h("span", { class: "status" });
  const save = h("button", { type: "submit", class: "secondary" }, "Save name");
  const form = h("form", {
    class: "row",
    onsubmit: async (ev) => {
      ev.preventDefault();
      const handle = cleanHandle(input.value);
      if (!handle) {
        status.className = "status err";
        status.textContent = "2 to 30 letters, digits or dashes, starting with a letter or digit.";
        return;
      }
      save.disabled = true;
      try {
        await cloud.setHandle(handle);
        profileCache = null;
        renderFlights();
      } catch (err) {
        status.className = "status err";
        status.textContent = String(err.message || err);
      } finally {
        save.disabled = false;
      }
    },
  }, input, save, status);
  box.replaceChildren(
    h("p", null, profile.handle
      ? "A new public name. Links you already shared with the old one stop working."
      : "Pick a public name to make flights public. Public logs and the links you share show it; your email is never shown."),
    form);
}

/* Signing in: an email address, then the code the server sends to it. A new
   address makes a new account; there is no password. */
function renderSignIn(panel) {
  const email = h("input", {
    type: "email", placeholder: "you@example.com", autocomplete: "email", "aria-label": "Email", required: true,
  });
  const code = h("input", {
    type: "text", inputmode: "numeric", autocomplete: "one-time-code", placeholder: "Code from the email",
    "aria-label": "Code from the email", maxlength: "12",
  });
  const status = h("span", { class: "status" });
  const send = h("button", { type: "submit" }, "Email me a code");
  const verify = h("button", { type: "submit" }, "Sign in");
  const say = (cls, text) => { status.className = `status ${cls}`; status.textContent = text; };
  const step2 = h("form", {
    class: "row", hidden: true,
    onsubmit: async (ev) => {
      ev.preventDefault();
      if (!code.value.trim()) { say("err", "Type the code from the email."); return; }
      verify.disabled = true;
      say("", "Checking the code…");
      try {
        await cloud.verifyCode(email.value, code.value);
        profileCache = null;
        forgetAccountRows();
        renderFlights();
      } catch (err) {
        say("err", String(err.message || err));
      } finally {
        verify.disabled = false;
      }
    },
  }, code, verify, h("button", {
    type: "button", class: "linky",
    onclick: () => { step2.hidden = true; step1.hidden = false; say("", ""); email.focus(); },
  }, "Use a different email"));
  const step1 = h("form", {
    class: "row",
    onsubmit: async (ev) => {
      ev.preventDefault();
      if (!/^[^\s@]+@[^\s@]+\.[^\s@]+$/.test(email.value.trim())) { say("err", "That does not look like an email address."); return; }
      send.disabled = true;
      say("", "Sending…");
      try {
        await cloud.sendCode(email.value);
        step1.hidden = true;
        step2.hidden = false;
        say("ok", `Code sent to ${email.value.trim()}. It can take a minute; check spam if it does not come.`);
        code.focus();
      } catch (err) {
        say("err", String(err.message || err));
      } finally {
        send.disabled = false;
      }
    },
  }, email, send);
  panel.replaceChildren(
    h("div", { class: "panel-head" },
      h("h2", null, "Keep your flights in an account"),
      h("a", { href: "#/help/account" }, "Help")),
    h("p", null, "Signed in, each flight you save goes to your TinkerRocket account as well as this browser. ",
      "It is then on every device you sign in on, it survives clearing this browser, and you can make any flight public with one switch. ",
      "There is no password: you sign in with a code sent to your email."),
    step1, step2, status,
  );
}

async function renderPublicPanel(entries) {
  const panel = el("public-panel");
  const conn = gh.savedConnection();
  if (!conn) {
    if (cloud.enabled()) {
      // Accounts replace the GitHub log for new flyers; it stays for anyone
      // who wants their log in a repository of their own.
      const inner = h("div");
      renderSetup(inner);
      panel.replaceChildren(h("details", null,
        h("summary", null, "Or publish to a GitHub repository of your own"), inner));
      return;
    }
    renderSetup(panel);
    return;
  }

  const unpublished = (entries || []).filter((e) => !e.published);
  const status = h("span", { class: "status" });
  const pages = h("span", { class: "hint" }, "Checking GitHub Pages…");
  const publishAll = h("button", {
    type: "button", class: "secondary", disabled: !unpublished.length,
    onclick: async () => {
      publishAll.disabled = true;
      try {
        for (const [i, e] of unpublished.entries()) {
          status.className = "status";
          status.textContent = `Publishing ${i + 1} of ${unpublished.length}: ${e.rocket}…`;
          await publishFlight(e, { includeData: (e.files.data || []).length > 0 });
        }
        renderFlights();
      } catch (err) {
        status.className = "status err";
        status.textContent = String(err.message || err);
        publishAll.disabled = false;
      }
    },
  }, unpublished.length
    ? `Publish ${unpublished.length} unpublished flight${unpublished.length === 1 ? "" : "s"}`
    : "Every flight is published");
  panel.replaceChildren(
    h("div", { class: "panel-head" },
      h("h2", null, "Public flight log"),
      h("a", { href: `#/pilots/${encodeURIComponent(conn.owner)}` }, "View it as others see it")),
    h("p", null, "Publishing as ", h("b", null, conn.owner), " to ",
      external(gh.repoUrl(conn.owner), `${conn.owner}/${REPO_NAME}`), ". ", pages),
    h("div", { class: "actions" },
      publishAll,
      h("button", {
        type: "button", class: "secondary",
        onclick: () => {
          if (!confirm("Forget the GitHub token in this browser? Your public log stays as it is.")) return;
          gh.forgetConnection();
          renderFlights();
        },
      }, "Disconnect"),
      status),
  );
  gh.pagesLive(conn.owner).then((live) => {
    pages.replaceChildren(live
      ? "GitHub Pages is on, so your reports also have their own address on github.io."
      : h("span", null, "Your reports show here for everyone, 3D flight path included. Optional: turn on GitHub Pages to give each one its own address on github.io as well — ",
        external(gh.pagesSettingsUrl(conn.owner), "open the Pages settings"), " and set ",
        h("i", null, "Source: Deploy from a branch"), ", ", h("i", null, "Branch: main"), ", ",
        h("i", null, "/ (root)"), ", then Save. ",
        h("a", { href: "#/help/publish" }, "Help")));
  });
}

/* A link that does nothing until it has somewhere real to go. The Pages
   settings and the token form both need the flyer's login in them; a link
   built before it is typed goes to a GitHub 404. */
function stepLink(text) {
  const a = h("a", { target: "_blank", rel: "noopener", class: "step-link", "aria-disabled": "true" }, text);
  return {
    node: a,
    set(href) {
      if (href) { a.href = href; a.removeAttribute("aria-disabled"); }
      else { a.removeAttribute("href"); a.setAttribute("aria-disabled", "true"); }
    },
  };
}

function stepState(node, state, text) {
  node.className = `step-state ${state}`;
  node.textContent = text;
}

/* Setting up a public log: the login first, because every link after it is
   the flyer's own; then what each step is for, so a flyer who has never made
   a token knows what they are handing over and why. */
function renderSetup(panel) {
  const user = h("input", {
    type: "text", placeholder: "GitHub username", "aria-label": "GitHub username",
    autocomplete: "username", spellcheck: "false",
  });
  const token = h("input", { type: "password", placeholder: "github_pat_…", "aria-label": "GitHub token", autocomplete: "off" });
  const status = h("span", { class: "status" });
  const repoLink = stepLink("Open GitHub's form");
  const pagesLink = stepLink("Open its Pages settings");
  const tokenLink = stepLink("Open the token form");
  const userState = h("span", { class: "step-state" });
  const repoState = h("span", { class: "step-state" });
  const pagesState = h("span", { class: "step-state" });
  repoLink.set(gh.newRepoUrl());

  let check = 0;
  const refresh = async () => {
    const login = cleanLogin(user.value);
    repoLink.set(gh.newRepoUrl(login));
    pagesLink.set(login && gh.pagesSettingsUrl(login));
    tokenLink.set(login && gh.newTokenUrl(login));
    for (const n of [userState, repoState, pagesState]) stepState(n, "", "");
    if (!user.value.trim()) return;
    if (!login) { stepState(userState, "bad", "That is not a GitHub username."); return; }
    const mine = ++check;
    stepState(repoState, "wait", "Checking…");
    const [repo, live] = await Promise.all([gh.repoState(login), gh.pagesLive(login)]);
    if (mine !== check) return;
    stepState(repoState, repo === "ok" ? "ok" : repo === "missing" ? "todo" : "",
      repo === "ok" ? `✓ ${login}/${REPO_NAME} is there` : repo === "missing" ? "Not created yet (or not public)" : "");
    stepState(pagesState, live ? "ok" : "", live ? "✓ Pages is on" : "Not on");
  };
  let timer = null;
  user.addEventListener("input", () => { clearTimeout(timer); timer = setTimeout(refresh, 500); });

  const connect = h("button", {
    type: "button",
    onclick: async () => {
      const login = cleanLogin(user.value);
      if (!login) { status.className = "status err"; status.textContent = "Enter your GitHub username in step 1."; return; }
      if (!token.value.trim()) { status.className = "status err"; status.textContent = "Paste the token from step 4."; return; }
      connect.disabled = true;
      status.className = "status";
      status.textContent = "Checking with GitHub…";
      try {
        const who = await new gh.Publisher(login, token.value.trim()).check();
        gh.saveConnection(who.login, token.value.trim());
        renderFlights();
      } catch (err) {
        status.className = "status err";
        status.textContent = String(err.message || err);
      } finally {
        connect.disabled = false;
      }
    },
  }, "Connect");

  panel.replaceChildren(
    h("div", { class: "panel-head" },
      h("h2", null, "Public flight log"),
      h("a", { href: "#/help/publish" }, "Step-by-step help")),
    h("p", null, "Publishing puts your flights where anyone can browse them, under Public logs and at a link you can share. ",
      "There is no TinkerRocket server or account: your log is kept on GitHub, in a repository that belongs to you. ",
      "Setting it up takes two things on GitHub, once, and a third if you want it:"),
    h("ul", { class: "explain" },
      h("li", null, h("b", null, "A repository"), " named ", h("code", null, REPO_NAME),
        ". It is where your log, reports and flight files are stored. It is yours; delete it and everything is gone."),
      h("li", null, h("b", null, "GitHub Pages"), " (optional), GitHub's free web hosting for that repository. ",
        "Your reports show without it, 3D flight path included; with it, each also gets its own address (",
        h("i", null, "you"), ".github.io)."),
      h("li", null, h("b", null, "A token"), ", a key that lets this page write to that one repository and nothing else on your account. ",
        "It stays in this browser and is only ever sent to GitHub.")),
    h("p", { class: "hint" }, "Nothing is public until you press Publish on a flight. A published flight shows its report ",
      "(including the GPS track and launch site), the details you entered, and the flight's files if you choose to include them."),
    h("ol", { class: "setup" },
      h("li", null, h("b", null, "Your GitHub username. "), "No account? ", external("https://github.com/signup", "Sign up"),
        " — it is free.",
        h("div", { class: "setup-token" }, user), userState),
      h("li", null, h("b", null, "Create the repository. "), repoLink.node,
        ": keep it ", h("i", null, "Public"), ", turn on ", h("i", null, "Add README"),
        " (Pages needs something to serve), and press ", h("i", null, "Create repository"), ". ", repoState),
      h("li", null, h("b", null, "Turn on GitHub Pages (optional). "), pagesLink.node, ": under ",
        h("i", null, "Build and deployment"), " set Source to ", h("i", null, "Deploy from a branch"), ", Branch to ",
        h("i", null, "main"), " and ", h("i", null, "/ (root)"), ", and Save. ", pagesState),
      h("li", null, h("b", null, "Make a token. "), tokenLink.node, ": the form is filled in for you — under ",
        h("i", null, "Repository access"), " choose ", h("i", null, "Only select repositories"), " and pick ",
        h("code", null, REPO_NAME), ", then ", h("i", null, "Generate token"),
        " and copy it (GitHub shows it only once). It lasts a year."),
      h("li", null, h("b", null, "Connect. "), "Paste the token here.",
        h("div", { class: "setup-token" }, token, connect),
        status),
    ),
  );
}

// ---------- one saved flight ----------

function metaList(e, { pilot, made } = {}) {
  const imp = imperial();
  const r = e.results || {};
  const c = e.computer || {};
  const rows = [
    ["Date", e.date && (e.date.local
      ? `${e.date.local}${e.date.tz ? ` (${e.date.tz})` : ""}`
      : e.date.utc || "")],
    pilot ? ["Flyer", pilot] : null,
    ["Motor", e.motor],
    ["Location", e.location && e.location.name],
    ["Pad", e.location && e.location.lat != null
      ? h("span", null, `${e.location.lat.toFixed(5)}, ${e.location.lon.toFixed(5)} · `, external(osmLink(e.location), "map"))
      : null],
    ["Computer", c.board ? `${c.board}${c.board_asserted ? " (as built for)" : ""}` : null],
    ["Firmware", c.firmware ? `${c.firmware}${c.firmware_dirty ? " (built with uncommitted changes)" : ""}` : null],
    ["Apogee", fmtValue(r.apogee_m, "m", imp)],
    ["Max speed", fmtValue(r.max_speed_mps, "m/s", imp)],
    ["Max thrust acceleration", r.max_accel_g != null ? `${r.max_accel_g.toFixed(1)} G` : null],
    ["Peak shock", r.peak_shock_g != null ? `${r.peak_shock_g.toFixed(0)} G` : null],
    ["Flight time", r.flight_time_s != null ? `${r.flight_time_s.toFixed(1)} s` : null],
    ["Landed", fmtValue(r.landing_distance_m, "m", imp) ? `${fmtValue(r.landing_distance_m, "m", imp)} from the pad` : null],
    ["Outcome", outcomeChip(e.outcome) || null],
    ["Notes", e.notes],
    made && e.report_made ? ["Report made", (localStamp(e.report_made) || {}).local] : null,
  ].filter((row) => row && row[1] != null && row[1] !== "");
  return h("dl", { class: "meta" }, rows.map(([k, v]) => [h("dt", null, k), h("dd", null, v)]));
}

function subtitle(e) {
  return [e.motor, e.location && e.location.name, e.date && (e.date.local || e.date.utc)]
    .filter(Boolean).join(" · ");
}

async function renderLocalFlight(id, notice) {
  const view = el("view-flight");
  const back = h("a", { class: "back", href: "#/flights" }, "← My flights");
  let e;
  if (cloud.signedIn()) {
    const wait = h("p", { class: "hint" }, "Checking your account…");
    view.replaceChildren(back, h("section", { class: "panel" }, wait));
    try {
      e = await syncFlight(id, (m) => { wait.textContent = m; });
    } catch (err) {
      e = await store.getFlight(id).catch(() => null);
      notice = `Could not bring this flight up to date with your account (${err.message || err}).`;
    }
  } else {
    e = await store.getFlight(id).catch(() => null);
  }
  if (!e) {
    view.replaceChildren(back, h("section", { class: "panel" }, h("p", null, cloud.signedIn()
      ? "That flight is not in your account or in this browser."
      : "That flight is not saved in this browser.")));
    return;
  }
  const conn = gh.savedConnection();
  const signedIn = cloud.signedIn();
  const inAccount = signedIn && !!e.cloud;
  const status = h("span", { class: notice ? (/^Could not/.test(notice) ? "status err" : "status ok") : "status" }, notice || "");
  const frame = h("iframe", { class: "report-frame", sandbox: "allow-scripts allow-same-origin" });
  const openLink = h("a", { class: "button secondary", target: "_blank", rel: "noopener" }, "Open in tab");
  const download = h("a", { class: "button secondary" }, "Download report");
  const editPanel = h("section", { class: "panel", hidden: true },
    h("div", { class: "panel-head" }, h("h2", null, "Edit")), h("form", { autocomplete: "off" }));

  const run = (fn) => async () => {
    status.className = "status";
    status.textContent = "Working…";
    try {
      const msg = await fn((m) => { status.textContent = m; });
      status.className = "status ok";
      status.replaceChildren(...(Array.isArray(msg) ? msg : [msg || "Done"]));
    } catch (err) {
      status.className = "status err";
      status.textContent = String(err.message || err);
    }
  };

  const acctButtons = [];
  if (signedIn && inAccount) {
    const hasData = (e.files.data || []).length > 0;
    const visibility = (isPublic, shareData, said) => run(async () => {
      if (isPublic) {
        const p = await accountProfile();
        if (!p.handle) throw new Error("Pick a public name in My flights first: public flights are listed under it.");
      }
      await cloud.setVisibility(e.id, { isPublic, shareData });
      forgetAccountRows();
      renderLocalFlight(id, said);
      return said;
    });
    if (e.cloud.public) {
      acctButtons.push(
        h("button", {
          type: "button", class: "secondary",
          onclick: run(async () => {
            const p = await accountProfile();
            await navigator.clipboard.writeText(accountLink(p.handle, e.id));
            return "Public link copied.";
          }),
        }, "Copy public link"),
        h("button", { type: "button", class: "secondary", onclick: visibility(false, false, "Private again: only you can see it.") },
          "Make private"),
        hasData ? h("button", {
          type: "button", class: "secondary",
          onclick: visibility(true, !e.cloud.data, e.cloud.data
            ? "The flight's files are no longer shared. The report stays public."
            : "Shared: anyone can download the flight's files from its public page."),
        }, e.cloud.data ? "Stop sharing files" : "Share its files") : null,
      );
    } else {
      acctButtons.push(h("button", {
        type: "button",
        title: "Anyone can then see the report and your details for this flight. The flight's files stay private unless you share them.",
        onclick: visibility(true, false, "Public: listed under your name on Public logs."),
      }, "Make public"));
    }
    acctButtons.push(h("button", {
      type: "button", class: "secondary",
      onclick: run(async () => {
        if (!confirm(`Remove ${e.rocket} (${dateText(e)}) from your account? It stays saved in this browser. `
          + "Its public link, if it has one, stops working.")) return "Kept.";
        await removeFromAccount(e);
        renderLocalFlight(id, "Removed from your account. It is still saved in this browser.");
        return "Removed from your account.";
      }),
    }, "Remove from account"));
  } else if (signedIn) {
    acctButtons.push(h("button", {
      type: "button",
      onclick: run(async (say) => {
        await saveToAccount(e, { isPublic: false, shareData: false }, say);
        renderLocalFlight(id, "Saved to your account.");
        return "Saved to your account.";
      }),
    }, "Save to my account"));
  }

  const pubButtons = [];
  if (conn) {
    if (e.published) {
      const link = publicLink(e.published.owner, e.id);
      pubButtons.push(
        h("button", {
          type: "button", class: "secondary",
          onclick: run(async () => {
            await navigator.clipboard.writeText(link);
            return "GitHub link copied.";
          }),
        }, "Copy GitHub link"),
        h("button", {
          type: "button", class: "secondary",
          onclick: run(async () => {
            if (!confirm("Remove this flight from your GitHub log? It stays saved here.")) return "Kept.";
            await unpublishFlight(e);
            renderLocalFlight(id);
            return "Removed from the GitHub log.";
          }),
        }, "Unpublish from GitHub"),
      );
    } else {
      pubButtons.push(h("button", {
        type: "button", class: signedIn ? "secondary" : null,
        onclick: run(async (say) => {
          await publishFlight(e, { includeData: (e.files.data || []).length > 0 }, say);
          renderLocalFlight(id);
          return "Published.";
        }),
      }, signedIn ? "Publish to GitHub" : "Publish"));
    }
  }

  const regenBtn = canRegenerate(e) ? h("button", {
    type: "button", class: "secondary",
    title: "Run this page's analysis again on the flight's saved files and replace the report. "
      + "Your motor, location, outcome and notes are kept.",
    onclick: run(async (say) => {
      regenBtn.disabled = true;
      try {
        const next = await regenerateFlight(e, say);
        const stale = next.published && !gh.savedConnection();
        const said = stale
          ? "Report made again. The GitHub copy still has the old one: connect your GitHub log to update it."
          : next.published ? "Report made again, and the GitHub copy updated."
            : next.cloud && cloud.signedIn() ? "Report made again, and your account's copy updated."
              : "Report made again.";
        // Redrawn only if the reader is still on this flight: a run takes about
        // a minute, and they may have moved on to another.
        if (location.hash.replace(/^#\/?/, "").split("/").map(decodeURIComponent).join("/") === `flights/${id}`) {
          renderLocalFlight(id, said);
        }
        return said;
      } finally {
        regenBtn.disabled = false;
      }
    }),
  }, "Regenerate report") : null;

  const chips = [
    inAccount ? h("span", { class: "pub on" }, e.cloud.public ? "✓ public" : "✓ in your account") : null,
    e.published ? h("span", { class: "pub on" }, `✓ on GitHub (${e.published.owner})`) : null,
  ];

  view.replaceChildren(
    back,
    h("section", { class: "panel" },
      h("div", { class: "panel-head" },
        h("h2", { class: "flight-title" }, e.rocket),
        h("span", { class: "units", "data-units": true }),
        chips),
      h("p", { class: "flight-sub" }, subtitle(e)),
      metaList(e, { made: true }),
      h("div", { class: "actions" },
        h("button", {
          type: "button", class: "secondary",
          onclick: () => { editPanel.hidden = !editPanel.hidden; },
        }, "Edit details"),
        regenBtn,
        ...acctButtons,
        ...pubButtons,
        openLink, download,
        (e.files.data || []).length ? h("button", {
          type: "button", class: "secondary",
          onclick: run(async (say) => {
            let n = 0;
            for (const name of e.files.data) {
              say(`Getting ${name}…`);
              const blob = await flightBlob(e, `data/${name}`);
              if (blob) { h("a", { href: URL.createObjectURL(blob), download: name }).click(); n += 1; }
            }
            return `Downloading ${n} file(s).`;
          }),
        }, "Download flight files") : null,
        h("button", {
          type: "button", class: "secondary",
          onclick: run(async () => {
            const alsoPublic = e.published && conn
              && confirm("Also remove it from your GitHub log? (Cancel keeps the GitHub copy.)");
            const where = inAccount ? "your account and this browser" : "this browser";
            if (!confirm(`Delete ${e.rocket} (${dateText(e)}) from ${where}?${inAccount ? " It cannot be undone." : ""}`)) return "Kept.";
            if (alsoPublic) await unpublishFlight(e);
            if (inAccount) await removeFromAccount(e);
            await store.deleteFlight(e.id);
            refreshCount();
            location.hash = "#/flights";
            return "Deleted.";
          }),
        }, "Delete"),
        status),
    ),
    editPanel,
    h("section", { class: "panel" }, frame),
  );
  fillUnitToggles(view, () => renderLocalFlight(id));

  const entries = await store.listFlights().catch(() => []);
  entryForm(editPanel.querySelector("form"), {
    values: {
      rocket: e.rocket, motor: e.motor, locationName: e.location.name,
      locationSource: e.location.source, outcome: e.outcome, notes: e.notes, pad: e.location,
    },
    facts: { ...e, date_source: e.date && e.date.source },
    entries: entries.filter((x) => x.id !== e.id),
    submitLabel: e.published ? "Save and update GitHub copy" : inAccount ? "Save to your account" : "Save",
    onSubmit: async (details, _opts, say) => {
      let next = applyDetails(e, details);
      await store.putFlight(next);
      if (next.cloud && cloud.signedIn()) {
        say("Saved. Updating your account…");
        next = await saveToAccount(next, {}, say);
      }
      if (next.published && gh.savedConnection()) {
        say("Saved. Updating the GitHub copy…");
        next = await publishFlight(next, { includeData: !!next.published.data }, say);
      }
      setTimeout(() => renderLocalFlight(id), 600);
      return next.published ? "Saved and published." : "Saved.";
    },
  });

  let blob = null;
  try {
    blob = await flightBlob(e, "report.html");
  } catch (err) {
    frame.replaceWith(h("p", { class: "status err" }, `Could not fetch the report from your account (${err.message || err}).`));
    return;
  }
  if (blob) await showLocalReport(blob, `${e.id}_report`, { frame, open: openLink, download });
  else frame.replaceWith(h("p", { class: "empty" }, "The report for this flight is no longer saved."));
}

// ---------- public logs ----------

let pilotsCache = null;
const indexCache = new Map();

/* A flyer's index. One's own comes through the API with the saved token:
   raw.githubusercontent.com caches for five minutes, and a flyer checking a
   flight they just published should see it. */
async function publicIndex(login) {
  if (!indexCache.has(login)) {
    const conn = gh.savedConnection();
    const own = conn && conn.owner.toLowerCase() === login.toLowerCase();
    const p = own
      ? new gh.Publisher(conn.owner, conn.token).readIndex().then((idx) => {
        if (!idx) throw new gh.NotFound(`${login} has not published a flight yet`);
        return idx;
      })
      : gh.readPublicIndex(login);
    indexCache.set(login, p);
    p.catch(() => indexCache.delete(login));
  }
  return indexCache.get(login);
}

/* Only what a well-formed entry would hold reaches the page: an id that is
   safe in a path, and file names that are plain names. */
function sane(e) {
  if (!e || typeof e !== "object" || !cleanId(e.id)) return null;
  const obj = (o) => (o && typeof o === "object" ? o : {});
  const str = (v) => (typeof v === "string" ? v.slice(0, 4000) : "");
  const num = (v) => (typeof v === "number" && isFinite(v) ? v : null);
  const name = (v) => typeof v === "string" && /^[\w.\- ]{1,120}$/.test(v) && !/^[. ]/.test(v);
  const files = obj(e.files), loc = obj(e.location), r = obj(e.results), c = obj(e.computer), d = obj(e.date);
  const lat = num(loc.lat), lon = num(loc.lon);
  return {
    id: e.id,
    rocket: str(e.rocket),
    motor: str(e.motor),
    notes: str(e.notes),
    outcome: str(e.outcome),
    files: {
      report: name(files.report) ? files.report : null,
      data: Array.isArray(files.data) ? files.data.filter(name) : [],
    },
    location: { name: str(loc.name), lat: lat != null && lon != null ? lat : null, lon: lat != null && lon != null ? lon : null },
    results: Object.fromEntries(["apogee_m", "max_speed_mps", "max_accel_g", "peak_shock_g", "flight_time_s", "landing_distance_m"]
      .map((k) => [k, num(r[k])])),
    computer: { board: str(c.board), board_asserted: c.board_asserted === true,
      firmware: str(c.firmware), firmware_dirty: c.firmware_dirty === true },
    date: { utc: str(d.utc), local: str(d.local), tz: str(d.tz), source: str(d.source) },
  };
}

function saneFlights(index) {
  return ((index && Array.isArray(index.flights)) ? index.flights : []).map(sane).filter(Boolean);
}

async function renderPilots() {
  const box = el("pilots-list");
  el("pilot-lookup").onsubmit = (ev) => {
    ev.preventDefault();
    const text = el("pilot-name").value.trim();
    // "@name" is an account; a bare name is a GitHub login, as it always was.
    const handle = text.startsWith("@") ? cleanHandle(text) : null;
    if (handle) { location.hash = `#/pilots/@${encodeURIComponent(handle)}`; return; }
    const login = cleanLogin(text);
    if (login) location.hash = `#/pilots/${encodeURIComponent(login)}`;
  };
  fillUnitToggles(el("view-pilots"), renderPilots);
  box.replaceChildren(h("p", { class: "hint" }, "Looking for public logs…"));
  if (!pilotsCache) {
    pilotsCache = gh.searchPilots().catch((err) => { pilotsCache = null; throw err; });
  }
  const [acct, ghr] = await Promise.allSettled([
    cloud.enabled() ? cloud.listFlyers() : Promise.resolve([]),
    pilotsCache,
  ]);
  const flyers = acct.status === "fulfilled" ? acct.value.filter((f) => cleanHandle(f.handle) === f.handle) : [];
  const pilots = ghr.status === "fulfilled" ? ghr.value : [];
  const errors = [];
  if (acct.status === "rejected") {
    errors.push(h("p", { class: "status err" }, `Could not list TinkerRocket accounts (${acct.reason.message || acct.reason}).`));
  }
  if (ghr.status === "rejected") {
    errors.push(h("p", { class: "status err" },
      `${ghr.reason.message || ghr.reason}. GitHub limits searches without sign-in to ten a minute; try again shortly, or open a log by username above.`));
  }
  if (!flyers.length && !pilots.length) {
    box.replaceChildren(...errors, errors.length ? "" : h("p", { class: "empty" },
      "No public logs found yet. GitHub can take a few minutes to list a new repository; a log can always be opened by username above."));
    el("recent-panel").hidden = true;
    return;
  }
  const plural = (n) => `${n} flight${n === 1 ? "" : "s"}`;
  const acctCards = flyers.map((f) => h("a", { class: "pilot", href: `#/pilots/@${encodeURIComponent(f.handle)}` },
    h("span", { class: "initial", "aria-hidden": "true" }, f.handle[0].toUpperCase()),
    h("div", null,
      h("div", { class: "who" }, `@${f.handle}`),
      h("div", { class: "what" }, `${plural(Number(f.flights) || 0)}${f.last_flown ? ` · last ${String(f.last_flown).slice(0, 10)}` : ""}`))));
  const ghCards = pilots.map((p) => {
    const what = h("div", { class: "what" }, "…");
    publicIndex(p.login).then((idx) => {
      const flights = saneFlights(idx);
      const last = sortEntries(flights)[0];
      what.textContent = `${plural(flights.length)}${last ? ` · last ${dateText(last)}` : ""} · GitHub`;
    }, () => { what.textContent = "no log yet"; });
    return h("a", { class: "pilot", href: `#/pilots/${encodeURIComponent(p.login)}` },
      h("img", { src: p.avatar, alt: "", loading: "lazy", onerror: (ev) => { ev.target.style.visibility = "hidden"; } }),
      h("div", null, h("div", { class: "who" }, p.login), what));
  });
  box.replaceChildren(...errors, h("div", { class: "pilots" }, acctCards, ghCards));

  // Every GitHub log is already being fetched for its card, so the latest
  // flights across them come for free; the accounts' come in one query.
  const [fromAcct, ...fromGh] = await Promise.allSettled([
    cloud.enabled() ? cloud.recentPublic(25) : Promise.resolve([]),
    ...pilots.slice(0, 30).map((p) => publicIndex(p.login).then((idx) => saneFlights(idx).map((e) => ({
      ...e,
      _href: `#/pilots/${encodeURIComponent(p.login)}/${e.id}`,
      _pilot: [`#/pilots/${encodeURIComponent(p.login)}`, p.login],
    })))),
  ]);
  const acctRecent = (fromAcct.status === "fulfilled" ? fromAcct.value : [])
    .filter((r) => cleanHandle(r.handle) === r.handle)
    .map((r) => {
      const e = saneRow(r);
      return e && {
        ...e,
        _href: `#/pilots/@${encodeURIComponent(r.handle)}/${e.id}`,
        _pilot: [`#/pilots/@${encodeURIComponent(r.handle)}`, `@${r.handle}`],
      };
    }).filter(Boolean);
  const recent = sortEntries([...acctRecent, ...fromGh.flatMap((r) => (r.status === "fulfilled" ? r.value : []))]).slice(0, 25);
  el("recent-panel").hidden = !recent.length;
  el("recent-list").replaceChildren(logTable(recent, {
    href: (e) => e._href,
    pilot: (e) => h("a", { href: e._pilot[0] }, e._pilot[1]),
  }));
}

async function renderPilot(login) {
  const view = el("view-pilot");
  const back = h("a", { class: "back", href: "#/pilots" }, "← Public logs");
  view.replaceChildren(back, h("section", { class: "panel" }, h("p", { class: "hint" }, `Reading ${login}'s log…`)));
  let idx;
  try {
    idx = await publicIndex(login);
  } catch (err) {
    view.replaceChildren(back, h("section", { class: "panel" },
      h("p", null, err instanceof gh.NotFound
        ? `${login} has no public TinkerRocket flight log (no ${REPO_NAME} repository with a flightlog.json).`
        : String(err.message || err))));
    return;
  }
  const flights = saneFlights(idx);
  const exportBtn = h("button", {
    type: "button", class: "secondary",
    onclick: () => h("a", {
      href: URL.createObjectURL(new Blob([toCSV(flights)], { type: "text/csv" })),
      download: `${login}-flight-log.csv`,
    }).click(),
  }, "Export CSV");
  view.replaceChildren(
    back,
    h("section", { class: "panel" },
      h("div", { class: "pilot-head" },
        h("img", {
          class: "avatar", src: `${gh.endpoints().web}/${encodeURIComponent(login)}.png?size=112`, alt: "",
          onerror: (ev) => { ev.target.style.visibility = "hidden"; },
        }),
        h("div", { class: "spacer" },
          h("h2", { class: "flight-title" }, `${login}'s flight log`),
          h("div", { class: "hint" }, `${flights.length} flight${flights.length === 1 ? "" : "s"} · `,
            external(gh.repoUrl(login), `github.com/${login}/${REPO_NAME}`))),
        h("span", { class: "units", "data-units": true }),
        exportBtn),
      logTable(flights, { href: (e) => `#/pilots/${encodeURIComponent(login)}/${e.id}` })),
  );
  fillUnitToggles(view, () => renderPilot(login));
}

async function renderPublicFlight(login, id) {
  const view = el("view-flight");
  const back = h("a", { class: "back", href: `#/pilots/${encodeURIComponent(login)}` }, `← ${login}'s log`);
  let e;
  try {
    e = saneFlights(await publicIndex(login)).find((x) => x.id === id);
  } catch (err) {
    view.replaceChildren(back, h("section", { class: "panel" }, h("p", null, String(err.message || err))));
    return;
  }
  if (!e) {
    view.replaceChildren(back, h("section", { class: "panel" }, h("p", null, `That flight is not in ${login}'s public log.`)));
    return;
  }
  const status = h("span", { class: "status" });
  const reportPath = e.files.report ? `${flightDir(e.id)}/${e.files.report}` : null;
  const page = reportPath ? gh.pagesUrl(login, reportPath) : null;
  const downloadRaw = (path, name) => async () => {
    status.className = "status";
    status.textContent = `Downloading ${name}…`;
    try {
      const blob = await gh.readPublicBlob(login, path);
      h("a", { href: URL.createObjectURL(blob), download: name }).click();
      status.textContent = "";
    } catch (err) {
      status.className = "status err";
      status.textContent = String(err.message || err);
    }
  };
  const reportBox = h("section", { class: "panel" });
  const openSlot = h("span", { class: "open-slot" });
  view.replaceChildren(
    back,
    h("section", { class: "panel" },
      h("div", { class: "panel-head" },
        h("h2", { class: "flight-title" }, e.rocket || "Flight"),
        h("span", { class: "units", "data-units": true })),
      h("p", { class: "flight-sub" }, subtitle(e)),
      metaList(e, { pilot: h("a", { href: `#/pilots/${encodeURIComponent(login)}` }, login) }),
      h("div", { class: "actions" },
        openSlot,
        reportPath ? h("button", { type: "button", class: "secondary", onclick: downloadRaw(reportPath, `${e.id}_report.html`) }, "Download report") : null,
        e.files.data.map((name) => h("button", {
          type: "button", class: "secondary", onclick: downloadRaw(`${flightDir(e.id)}/data/${name}`, name),
        }, name)),
        h("button", {
          type: "button", class: "secondary",
          onclick: async () => {
            await navigator.clipboard.writeText(publicLink(login, e.id));
            status.className = "status ok";
            status.textContent = "Link copied.";
          },
        }, "Copy link"),
        status),
    ),
    reportBox,
  );
  for (const a of view.querySelectorAll(".actions > a")) a.classList.add("button", "secondary");
  fillUnitToggles(view, () => renderPublicFlight(login, id));

  if (!page) {
    reportBox.replaceChildren(h("p", { class: "empty" }, "This flight was published without a report."));
    return;
  }
  reportBox.replaceChildren(h("p", { class: "hint" }, "Loading the report…"));
  let live = false;
  try {
    live = (await fetch(page, { method: "HEAD", cache: "no-store" })).ok;
  } catch (err) { /* offline, or Pages off */ }

  if (live) {
    // From the flyer's own Pages origin (see pagesUrl): walled off from this
    // page, with a real address, so everything in it works, the globe too.
    openSlot.replaceChildren(external(page, "Open report in tab"));
    openSlot.firstChild.classList.add("button", "secondary");
    reportBox.replaceChildren(h("iframe", {
      class: "report-frame", src: page,
      sandbox: "allow-scripts allow-same-origin allow-popups allow-downloads",
    }));
    return;
  }

  // No Pages: this tool's service worker serves it at a real address with no
  // origin of its own, which keeps it walled off and lets the globe run, in
  // the frame or in a tab (see the end of sw.js). Failing that, a srcdoc.
  const dev = gh.endpoints().raw;
  const served = await publicReportUrl(login, reportPath,
    dev !== "https://raw.githubusercontent.com" ? dev : null);
  const conn = gh.savedConnection();
  const own = conn && conn.owner.toLowerCase() === login.toLowerCase();
  await showWalledReport(reportBox, openSlot, {
    served,
    fetchHtml: () => gh.readPublicBlob(login, reportPath).then((b) => b.text()),
    hint: own ? h("span", null, " Turning on GitHub Pages for your log brings them back everywhere: ",
      external(gh.pagesSettingsUrl(login), "Pages settings"), ".") : null,
  });
}

// ---------- account logs ----------

const accountLogCache = new Map();

/* One account's public log: {owner, handle, rows}. Read as a visitor even
   when signed in, so a flyer sees their own log as everyone else does. */
function accountLog(handle) {
  if (!accountLogCache.has(handle)) {
    const p = cloud.flyer(handle).then(async (f) => ({
      owner: f.id, handle: f.handle, rows: await cloud.publicFlights(f.id),
    }));
    accountLogCache.set(handle, p);
    p.catch(() => accountLogCache.delete(handle));
    // Read again on the next visit after a minute, so a flight just made
    // public or private shows as it now is.
    setTimeout(() => accountLogCache.delete(handle), 60000);
  }
  return accountLogCache.get(handle);
}

/* An account row as the page may show it: the entry through sane(), and its
   files listed only when the owner shares them. */
function saneRow(r) {
  const e = r && sane({ ...r.entry, id: r.id });
  if (!e) return null;
  if (!r.share_data) e.files.data = [];
  return e;
}

async function renderAccountPilot(handle) {
  const view = el("view-pilot");
  const back = h("a", { class: "back", href: "#/pilots" }, "← Public logs");
  view.replaceChildren(back, h("section", { class: "panel" }, h("p", { class: "hint" }, `Reading @${handle}'s log…`)));
  let log;
  try {
    log = await accountLog(handle);
  } catch (err) {
    view.replaceChildren(back, h("section", { class: "panel" }, h("p", null, String(err.message || err))));
    return;
  }
  const flights = log.rows.map(saneRow).filter(Boolean);
  view.replaceChildren(
    back,
    h("section", { class: "panel" },
      h("div", { class: "pilot-head" },
        h("span", { class: "initial big", "aria-hidden": "true" }, handle[0].toUpperCase()),
        h("div", { class: "spacer" },
          h("h2", { class: "flight-title" }, `@${handle}'s flight log`),
          h("div", { class: "hint" }, `${flights.length} public flight${flights.length === 1 ? "" : "s"}`)),
        h("span", { class: "units", "data-units": true }),
        h("button", {
          type: "button", class: "secondary",
          onclick: () => h("a", {
            href: URL.createObjectURL(new Blob([toCSV(flights)], { type: "text/csv" })),
            download: `${handle}-flight-log.csv`,
          }).click(),
        }, "Export CSV")),
      logTable(flights, { href: (e) => `#/pilots/@${encodeURIComponent(handle)}/${e.id}` })),
  );
  fillUnitToggles(view, () => renderAccountPilot(handle));
}

async function renderAccountFlight(handle, id) {
  const view = el("view-flight");
  const back = h("a", { class: "back", href: `#/pilots/@${encodeURIComponent(handle)}` }, `← @${handle}'s log`);
  let log;
  try {
    log = await accountLog(handle);
  } catch (err) {
    view.replaceChildren(back, h("section", { class: "panel" }, h("p", null, String(err.message || err))));
    return;
  }
  const e = saneRow(log.rows.find((r) => r.id === id));
  if (!e) {
    view.replaceChildren(back, h("section", { class: "panel" },
      h("p", null, `That flight is not in @${handle}'s public log. Its owner may have made it private.`)));
    return;
  }
  const status = h("span", { class: "status" });
  const fetchFile = (name) => cloud.download(log.owner, e.id, name, { anonymous: true });
  const downloadFile = (name, saveAs) => async () => {
    status.className = "status";
    status.textContent = `Downloading ${saveAs}…`;
    try {
      const blob = await fetchFile(name);
      h("a", { href: URL.createObjectURL(blob), download: saveAs }).click();
      status.textContent = "";
    } catch (err) {
      status.className = "status err";
      status.textContent = String(err.message || err);
    }
  };
  const reportBox = h("section", { class: "panel" });
  const openSlot = h("span", { class: "open-slot" });
  view.replaceChildren(
    back,
    h("section", { class: "panel" },
      h("div", { class: "panel-head" },
        h("h2", { class: "flight-title" }, e.rocket || "Flight"),
        h("span", { class: "units", "data-units": true })),
      h("p", { class: "flight-sub" }, subtitle(e)),
      metaList(e, { pilot: h("a", { href: `#/pilots/@${encodeURIComponent(handle)}` }, `@${handle}`) }),
      h("div", { class: "actions" },
        openSlot,
        e.files.report ? h("button", {
          type: "button", class: "secondary", onclick: downloadFile("report.html", `${e.id}_report.html`),
        }, "Download report") : null,
        e.files.data.map((name) => h("button", {
          type: "button", class: "secondary", onclick: downloadFile(`data/${name}`, name),
        }, name)),
        h("button", {
          type: "button", class: "secondary",
          onclick: async () => {
            await navigator.clipboard.writeText(accountLink(handle, e.id));
            status.className = "status ok";
            status.textContent = "Link copied.";
          },
        }, "Copy link"),
        status),
    ),
    reportBox,
  );
  fillUnitToggles(view, () => renderAccountFlight(handle, id));

  if (!e.files.report) {
    reportBox.replaceChildren(h("p", { class: "empty" }, "This flight was saved without a report."));
    return;
  }
  reportBox.replaceChildren(h("p", { class: "hint" }, "Loading the report…"));
  const c = cloud.config();
  const devUrl = c && c.url !== String((globalThis.TR_CLOUD || {}).url || "").replace(/\/+$/, "") ? c.url : null;
  const served = await accountReportUrl(log.owner, e.id, devUrl);
  await showWalledReport(reportBox, openSlot, {
    served,
    fetchHtml: () => fetchFile("report.html").then((b) => b.text()),
    hint: null,
  });
}

/* Another flyer's report, walled off from this page. `served` is an address
   where this tool's service worker serves it with a sandbox header (see the
   end of sw.js); without one, the report goes into a srcdoc frame with no
   origin of its own, which costs the 3D globe and a tab of its own. */
async function showWalledReport(reportBox, openSlot, { served, fetchHtml, hint }) {
  if (served) {
    openSlot.replaceChildren(external(served, "Open report in tab"));
    openSlot.firstChild.classList.add("button", "secondary");
    reportBox.replaceChildren(h("iframe", {
      class: "report-frame", src: served,
      // The response's own sandbox takes away same-origin; this one adds that
      // the frame may not navigate the tool or submit forms.
      sandbox: "allow-scripts allow-same-origin allow-popups allow-popups-to-escape-sandbox allow-downloads",
    }));
    return;
  }
  let html;
  try {
    html = lockHtml(await fetchHtml());
  } catch (err) {
    reportBox.replaceChildren(h("p", { class: "status err" }, String(err.message || err)));
    return;
  }
  // The sandbox goes on before the document does: an iframe takes its flags
  // when it navigates, and srcdoc navigates it.
  const frame = h("iframe", { class: "report-frame", sandbox: LOCKED_SANDBOX, allowfullscreen: true });
  frame.srcdoc = html;
  openSlot.replaceChildren(h("button", {
    type: "button", class: "secondary",
    onclick: () => (frame.requestFullscreen ? frame.requestFullscreen() : null),
  }, "Full screen"));
  reportBox.replaceChildren(
    h("p", { class: "hint" }, "This browser is not running the tool's service worker (a private window does not), ",
      "so the 3D flight path and Open report in tab are not available here.", hint || ""),
    frame);
}

/* A public report, shown without the flyer's Pages site.

   Someone else's HTML, with scripts. Put in as srcdoc, in a frame sandboxed
   with scripts allowed and no same-origin, so it runs at an opaque origin: it
   cannot read this page's storage (saved flights, the viewer's token), reach
   its DOM, or navigate it. Not a blob: URL, which Chrome will not navigate a
   sandboxed frame to, and which in a tab of its own would be same-origin with
   this page. That is also why "open in tab" is not offered here, and full
   screen is.

   What an opaque origin costs the report: its own localStorage (the unit and
   draw-mode choices are guarded and just are not remembered) and the 3D
   globe, which needs a real address (see sw.js) and otherwise sits black on
   "Loading imagery…". So the copy gets a few lines put in front of it, all
   running inside the same sandbox and adding no reach: a stylesheet that
   folds the globe away and says why in its place (in CSS, so the globe's own
   script cannot write over it), and a click handler for the table of
   contents, whose links go dead in such a frame. */
const LOCKED_SANDBOX = "allow-scripts allow-popups allow-downloads";
const LOCKED_SHIM =
  "<style>.globe,.globe-legend{display:none!important}.globe-status{font-size:0!important}" +
  ".globe-status::after{font-size:13px;color:#667;content:\"The 3D view shows when this log's owner turns on " +
  "GitHub Pages, or in a normal (not private) window. The track is also on the map under Deployment & Recovery.\"}</style>" +
  "<script>document.addEventListener(\"click\",function(e){var a=e.target.closest&&e.target.closest('a[href^=\"#\"]');" +
  "if(!a)return;var t=document.getElementById(decodeURIComponent(a.hash.slice(1)));if(t){e.preventDefault();t.scrollIntoView();}});</script>";

function lockHtml(text) {
  const head = /<head[^>]*>/i.exec(text);
  return head
    ? text.slice(0, head.index + head[0].length) + LOCKED_SHIM + text.slice(head.index + head[0].length)
    : LOCKED_SHIM + text;
}

// ---------- routing ----------

export function render(view, parts) {
  if (view === "flights") return renderFlights();
  if (view === "flight" && parts[0] === "flights") {
    const id = cleanId(parts[1]);
    return id ? renderLocalFlight(id) : renderFlights();
  }
  if (view === "pilots") return renderPilots();
  if (parts[1] && parts[1].startsWith("@")) {
    // #/pilots/@<handle>[/<id>]: a TinkerRocket account's public log.
    const handle = cleanHandle(parts[1]);
    if (!handle || !cloud.enabled()) return renderPilots();
    if (view === "pilot") return renderAccountPilot(handle);
    const fid = cleanId(parts[2]);
    return fid ? renderAccountFlight(handle, fid) : renderAccountPilot(handle);
  }
  const login = cleanLogin(parts[1]);
  if (!login) return renderPilots();
  if (view === "pilot") return renderPilot(login);
  const id = cleanId(parts[2]);
  return id ? renderPublicFlight(login, id) : renderPilot(login);
}

refreshCount();
