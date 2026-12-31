/* Main-thread UI logic for the post-flight analysis web tool.

   A module: the flight log (logui.js and the modules under it) is imported
   here, and the analysis hands each finished report to it. */

import { showLocalReport } from "./reports.js";
import * as logui from "./logui.js";
import { contentsText, isFlightFile, readFlightFile } from "./flightfile.js";

const el = (id) => document.getElementById(id);

const startupList = el("startup-list");
const dropzone = el("dropzone");
const fileInput = el("file-input");
const rocketNameInput = el("rocket-name");
const sampleBtn = el("sample-btn");
const generateBtn = el("generate-btn");
const stagedBox = el("staged");
const stagedList = el("staged-list");
const stagedNote = el("staged-note");
const stagedSummary = el("staged-summary");
const clearBtn = el("clear-btn");
const runPanel = el("run-panel");
const moduleList = el("module-list");
const runStatus = el("run-status");
const resultPanel = el("result-panel");
const reportFrame = el("report-frame");
const downloadBtn = el("download-btn");
const openBtn = el("open-btn");
const globeNote = el("globe-note");
const errorBox = el("error-box");

let engineReady = false;
let running = false; // a run is executing in the worker
let pending = false; // file reads / sample fetches in flight, before the run starts
let runStartMs = 0;
let runTimer = null;
let reportBlobUrl = null;
let currentBinStem = "flight";
let currentBinName = null;
let lastFacts = null;
let keptFiles = [];
let keptRocketName = "";

// Started on the first visit to the analyze view rather than on page load: a
// link to someone's public log should not download a Python runtime.
let worker = null;

// A run the flight log asked for (Regenerate report): the same worker, but its
// progress goes to the caller's status line and its report back to the caller,
// not into this page's panels. {resolve, reject, say, facts, binName}
let directRun = null;
const readyWaiters = [];

// ---------- startup progress ----------

const STARTUP_STAGES = ["runtime", "packages", "source"];
const startupRows = {};
for (const stage of STARTUP_STAGES) {
  const li = document.createElement("li");
  li.className = "pending";
  li.textContent = stage;
  startupList.appendChild(li);
  startupRows[stage] = li;
}

function setStartupStage(stage, detail) {
  for (const s of STARTUP_STAGES) {
    const row = startupRows[s];
    if (s === stage) {
      row.className = "active";
      row.textContent = detail;
    } else if (STARTUP_STAGES.indexOf(s) < STARTUP_STAGES.indexOf(stage)) {
      row.className = "done";
    }
  }
}

function setEngineReady() {
  engineReady = true;
  for (const s of STARTUP_STAGES) startupRows[s].className = "done";
  el("startup-panel").classList.add("collapsed");
  el("engine-badge").textContent = "engine ready";
  el("engine-badge").className = "badge ready";
  updateControls();
}

function setEngineFailed(message) {
  errorBox.hidden = false;
  errorBox.textContent =
    message +
    "\nThe engine could not start. The first load needs internet access to download the Python runtime — reconnect and reload the page.";
  el("engine-badge").textContent = "engine failed";
  el("engine-badge").className = "badge failed";
  for (const s of STARTUP_STAGES) {
    if (startupRows[s].className !== "done") startupRows[s].className = "failed";
  }
}

// ---------- run progress ----------

function beginRun(label) {
  running = true;
  errorBox.hidden = true;
  resultPanel.hidden = true;
  logui.hideEntry();
  lastFacts = null;
  runPanel.hidden = false;
  moduleList.innerHTML = "";
  runStatus.textContent = `Analyzing ${label}…`;
  runStartMs = performance.now();
  if (runTimer) clearInterval(runTimer);
  runTimer = setInterval(() => {
    const s = ((performance.now() - runStartMs) / 1000).toFixed(0);
    el("run-elapsed").textContent = `${s}s`;
  }, 250);
  updateControls();
}

function endRun() {
  running = false;
  clearInterval(runTimer);
  runTimer = null;
  updateControls();
}

function addModuleRow(name) {
  const li = document.createElement("li");
  li.className = "active";
  li.dataset.name = name;
  li.innerHTML = `<span class="mod-status"></span><span class="mod-name"></span><span class="mod-detail"></span>`;
  li.querySelector(".mod-name").textContent = name;
  moduleList.appendChild(li);
  return li;
}

function finishModuleRow(info) {
  const li = moduleList.querySelector(`li[data-name="${CSS.escape(info.name)}"]`);
  if (!li) return;
  li.className = info.status; // ok | warn | error
  const mark = { ok: "✓", warn: "⚠", error: "✗" }[info.status] || "";
  li.querySelector(".mod-status").textContent = mark;
  const figs = info.figures === 1 ? "1 figure" : `${info.figures} figures`;
  li.querySelector(".mod-detail").textContent = `${figs} · ${info.seconds}s`;
}

function clearError() {
  errorBox.hidden = true;
  errorBox.textContent = "";
}

function showError(message) {
  errorBox.hidden = false;
  errorBox.textContent = message;
  // A failed run shouldn't hide a previous good report.
  if (reportBlobUrl) resultPanel.hidden = false;
}

// ---------- worker messages ----------

function startEngine() {
  if (worker) return;
  // The badge belongs to the analyze view; route() shows or hides it.
  worker = new Worker("worker.js");
  worker.onmessage = onWorkerMessage;
  worker.onerror = onWorkerError;
}

function onWorkerMessage(ev) {
  const msg = ev.data;
  switch (msg.type) {
    case "status":
      setStartupStage(msg.stage, msg.detail);
      for (const w of readyWaiters) w.say(`Starting the analysis engine: ${msg.detail}`);
      break;
    case "ready":
      setEngineReady();
      for (const w of readyWaiters.splice(0)) w.resolve();
      break;
    case "progress":
      if (directRun) directProgress(msg);
      else handleProgress(msg);
      break;
    case "done": {
      if (directRun) {
        const r = endDirectRun();
        r.resolve({ html: msg.html, facts: { ...(r.facts || {}), file: (r.facts && r.facts.file) || r.binName } });
        break;
      }
      endRun();
      runStatus.textContent = `Report ready in ${((performance.now() - runStartMs) / 1000).toFixed(1)}s`;
      showReport(msg.html);
      const facts = { ...(lastFacts || {}) };
      facts.file = facts.file || currentBinName;
      logui.offerEntry({ html: msg.html, facts, files: keptFiles, rocketName: keptRocketName });
      break;
    }
    case "error":
      if (!engineReady) {
        setEngineFailed(msg.message);
        for (const w of readyWaiters.splice(0)) w.reject(new Error(msg.message));
        break;
      }
      if (directRun) {
        endDirectRun().reject(new Error(msg.message));
        break;
      }
      endRun();
      runStatus.textContent = "Failed";
      showError(msg.message);
      break;
  }
}

function onWorkerError(ev) {
  const text = `Worker error: ${ev.message || "unknown"} (${ev.filename}:${ev.lineno})`;
  if (!engineReady) {
    setEngineFailed(text);
    for (const w of readyWaiters.splice(0)) w.reject(new Error(text));
    return;
  }
  if (directRun) {
    endDirectRun().reject(new Error(text));
    return;
  }
  endRun();
  runStatus.textContent = "Failed";
  showError(text);
}

function handleProgress(msg) {
  switch (msg.kind) {
    case "parse_start":
      runStatus.textContent = "Parsing binary flight log…";
      break;
    case "parse_done": {
      const info = JSON.parse(msg.detail);
      runStatus.textContent = `Parsed ${info.frames.toLocaleString()} frames in ${info.seconds}s — running analysis modules…`;
      break;
    }
    case "module_start":
      addModuleRow(msg.detail);
      break;
    case "module_done":
      finishModuleRow(JSON.parse(msg.detail));
      break;
    case "facts":
      lastFacts = JSON.parse(msg.detail);
      break;
    case "render_start":
      runStatus.textContent = "Rendering report (encoding figures and charts)…";
      break;
  }
}

// ---------- runs for the flight log ----------

/* Make a report from files already in hand — a saved flight's own flight file,
   or its .bin and sidecars — for the flight log's Regenerate. Resolves {html, facts} as the
   Analyze page's run would hand them to the log; rejects with the run's error.
   It waits for the engine (starting it if this page never visited Analyze) and
   for any run already going, since there is one worker and one run at a time.
   `say` gets one line of progress at a time. */
async function analyzeFiles(files, rocketName, say = () => {}) {
  const bins = files.filter((f) => isFlight(f.name));
  if (bins.length !== 1) {
    throw new Error(bins.length ? "More than one flight log is saved with this flight."
      : "This flight was saved without its log, so its report cannot be made again.");
  }
  startEngine();
  if (!engineReady) {
    say("Starting the analysis engine (the first run on this page takes a little longer)…");
    await new Promise((resolve, reject) => readyWaiters.push({ resolve, reject, say }));
  }
  while (running || pending) {
    say("Waiting for the analysis already running…");
    await new Promise((r) => setTimeout(r, 500));
  }
  const payload = await Promise.all(files.map(async (f) => ({ name: f.name, buffer: await f.blob.arrayBuffer() })));
  if (running || pending) return analyzeFiles(files, rocketName, say);
  return new Promise((resolve, reject) => {
    directRun = { resolve, reject, say, facts: null, binName: bins[0].name };
    running = true;
    updateControls();
    say("Reading the flight log…");
    worker.postMessage(
      { type: "run", files: payload, rocketName, binName: bins[0].name, level: "flight" },
      payload.map((f) => f.buffer)
    );
  });
}

function endDirectRun() {
  const r = directRun;
  directRun = null;
  running = false;
  updateControls();
  return r;
}

function directProgress(msg) {
  const say = directRun.say;
  switch (msg.kind) {
    case "parse_start":
      say("Parsing the flight log…");
      break;
    case "parse_done": {
      const info = JSON.parse(msg.detail);
      say(`Parsed ${info.frames.toLocaleString()} frames — running the analysis…`);
      break;
    }
    case "module_start":
      say(`Running the analysis: ${msg.detail}…`);
      break;
    case "facts":
      directRun.facts = JSON.parse(msg.detail);
      break;
    case "render_start":
      say("Rendering the report…");
      break;
  }
}

logui.setAnalyzer(analyzeFiles);

// ---------- report display ----------

async function showReport(html) {
  resultPanel.hidden = false;
  reportBlobUrl = true;
  resultPanel.scrollIntoView({ behavior: "smooth", block: "start" });
  // Old URLs are intentionally never revoked mid-session: an "Open in tab" tab
  // may still resolve one on reload. All report URLs die with this page.
  const served = await showLocalReport(html, currentBinStem, {
    frame: reportFrame, open: openBtn, download: downloadBtn,
  });
  // Say so rather than letting the reader wonder why one section is black.
  globeNote.hidden = served;
}

// ---------- file intake ----------

// Files wait here until the reader presses Generate. Dropping used to start the
// run on the spot, which meant the rocket name — the one thing only they can
// supply, and which titles the report — could only be set by knowing to type it
// before dragging anything in.
//
// Each drop or pick adds to the list rather than replacing it, so a flight's
// files can come from more than one folder (the log from the flight computer,
// the rocket's .ork from wherever the design lives). A file of the same name
// replaces the one already there. Every file is listed under the box with its
// own Remove.
let staged = [];

// #850: base-station logs are BINARY now (lora_*.bin), so ".bin" alone no
// longer identifies the rocket flight.
const isBaseStationLog = (name) => /^lora_/i.test(name);
const isFlightLog = (name) => /\.bin$/i.test(name) && !isBaseStationLog(name);
// #2210: a flight comes as its .bin, or as the one flight file the apps share
// (.trflight), which holds the .bin, its details and its base station logs.
const isFlight = (name) => isFlightLog(name) || isFlightFile(name);
const stemOf = (name) => name.replace(/\.[^.]*$/, "");

/* A dropped flight file, looked into: `held` is what it holds, `problem` why
   it is not a flight file. Anything else comes back as it was. */
function lookedInto(entry) {
  if (!isFlightFile(entry.name)) return entry;
  try {
    return { ...entry, held: readFlightFile(entry.buffer) };
  } catch (err) {
    return { ...entry, problem: (err && err.message) || String(err) };
  }
}

/* What the report makes of a file, as the worker will see it. Only names the
   report reads get a role; anything else is listed without one. */
function fileRole(f, flightStems, flightFileStems) {
  const name = f.name;
  const lower = name.toLowerCase();
  if (isFlightFile(name)) return f.problem ? "not a flight file" : contentsText(f.held);
  if (isFlightLog(name)) return "flight log";
  if (isBaseStationLog(name)) return "base-station log";
  if (lower.endsWith(".ork")) return "OpenRocket design, drawn in the replay";
  if (flightStems.has(stemOf(name)) && lower.endsWith(".json")) return "the flight log's details";
  if (flightStems.has(stemOf(name)) && lower.endsWith(".csv")) return "the flight log as CSV";
  if (flightFileStems.has(stemOf(name)) && lower.endsWith(".json")) return "not read: the flight file has its own";
  return "";
}

// The rocket's name in the box when the page put it there: the page's own
// "My Rocket", the sample's, or the one a flight file carries. A name the
// reader typed is theirs and is never replaced.
let pageName = rocketNameInput.value;
const DEFAULT_ROCKET_NAME = rocketNameInput.value;

function suggestName(name) {
  if (rocketNameInput.value !== pageName) return;
  pageName = name || DEFAULT_ROCKET_NAME;
  rocketNameInput.value = pageName;
}

function formatBytes(n) {
  if (n < 1024) return `${n} B`;
  if (n < 1024 * 1024) return `${(n / 1024).toFixed(0)} KB`;
  return `${(n / (1024 * 1024)).toFixed(1)} MB`;
}

/* A problem the list can see before Generate is pressed. runFiles still
   checks the flight logs, since the sample flight never passes through here. */
function stagedProblem(flightLogs, orks) {
  const broken = flightLogs.find((f) => f.problem);
  if (broken) return `${broken.name}: ${broken.problem}`;
  if (flightLogs.length > 1) {
    return `${flightLogs.length} flights: a report is one flight, so remove all but one.`;
  }
  if (!flightLogs.length) return "Add the flight's file (.trflight) or its .bin log: the report needs one.";
  const stem = stemOf(flightLogs[0].name);
  if (orks.length > 1 && !orks.some((f) => stemOf(f.name) === stem)) {
    return "More than one .ork: the replay can't tell which is this rocket, so it will draw a generic one. Remove the others.";
  }
  return "";
}

function renderStaged() {
  stagedBox.hidden = !staged.length;
  stagedList.textContent = "";
  if (!staged.length) return;
  const flightLogs = staged.filter((f) => isFlight(f.name));
  const orks = staged.filter((f) => /\.ork$/i.test(f.name));
  const flightStems = new Set(flightLogs.filter((f) => isFlightLog(f.name)).map((f) => stemOf(f.name)));
  const flightFileStems = new Set(flightLogs.filter((f) => isFlightFile(f.name)).map((f) => stemOf(f.name)));
  // The rocket's name from the flight file, where it is the one flight here.
  const named = flightLogs.length === 1 && flightLogs[0].held && flightLogs[0].held.stored
    ? flightLogs[0].held.flight.rocket : null;
  suggestName(named);
  // The flight log first, then the rest as they were added.
  const order = [...flightLogs, ...staged.filter((f) => !isFlight(f.name))];
  for (const f of order) {
    const li = document.createElement("li");
    const name = document.createElement("span");
    name.className = "name";
    name.textContent = f.name;
    const role = document.createElement("span");
    role.className = "role";
    role.textContent = fileRole(f, flightStems, flightFileStems);
    const size = document.createElement("span");
    size.className = "size";
    size.textContent = formatBytes(f.buffer.byteLength);
    const remove = document.createElement("button");
    remove.type = "button";
    remove.className = "linky";
    remove.textContent = "Remove";
    remove.dataset.name = f.name;
    remove.setAttribute("aria-label", `Remove ${f.name}`);
    li.append(name, role, size, remove);
    stagedList.append(li);
  }
  const problem = stagedProblem(flightLogs, orks);
  stagedNote.hidden = !problem;
  stagedNote.textContent = problem;
  const total = staged.reduce((n, f) => n + f.buffer.byteLength, 0);
  stagedSummary.textContent =
    `${staged.length} file${staged.length === 1 ? "" : "s"}, ${formatBytes(total)}`;
}

function setStaged(entries) {
  staged = entries;
  renderStaged();
  updateControls();
}

function addStaged(entries) {
  const incoming = new Set(entries.map((f) => f.name));
  setStaged([...staged.filter((f) => !incoming.has(f.name)), ...entries]);
}

function updateControls() {
  const enabled = engineReady && !running && !pending;
  sampleBtn.disabled = !enabled;
  fileInput.disabled = !enabled;
  generateBtn.disabled = !enabled || !staged.length;
  for (const b of stagedBox.querySelectorAll("button")) b.disabled = !enabled;
  dropzone.classList.toggle("disabled", !enabled);
}

function runFiles(fileEntries, rocketName) {
  if (running) return;
  // #850: counting base-station logs as flights made dropping a flight together
  // with its base-station log fail as "two flights" — the exact combination
  // the fuller report wants.
  const bins = fileEntries.filter((f) => isFlight(f.name));
  if (bins.length === 0) {
    showError(
      "Select at least the flight's file (.trflight) or its .bin log (add the matching .json/.csv and any lora_* log for a fuller report)."
    );
    return;
  }
  if (bins.length > 1) {
    showError(
      `Found ${bins.length} flights (${bins.map((f) => f.name).join(", ")}) — drop one flight at a time.`
    );
    return;
  }
  const binEntry = bins[0];
  if (binEntry.problem) {
    showError(`${binEntry.name}: ${binEntry.problem}`);
    return;
  }
  currentBinName = binEntry.name;
  keptRocketName = rocketName;
  // The buffers are transferred to the worker and gone from here after the
  // postMessage, so the log keeps its own copies: the dropped File where there
  // is one (a reference, not a copy), a Blob of the bytes otherwise.
  keptFiles = fileEntries.map((f) => ({ name: f.name, blob: f.blob || new Blob([f.buffer]) }));
  // One report level, so nothing to choose. Same filename the CLI writes, so a
  // downloaded report sits alongside one generated locally without colliding.
  const level = "flight";
  currentBinStem = stemOf(binEntry.name) + "_report";
  beginRun(binEntry.name);
  const payload = fileEntries.map((f) => ({ name: f.name, buffer: f.buffer }));
  worker.postMessage(
    { type: "run", files: payload, rocketName, binName: binEntry.name, level },
    payload.map((f) => f.buffer)
  );
}

// Serializes the async intake phase (file reads / sample fetches) so a second
// gesture during that window can't start an interleaved run.
async function withIntakeLock(fn) {
  if (!engineReady || running || pending) return;
  pending = true;
  updateControls();
  try {
    await fn();
  } finally {
    pending = false;
    updateControls();
  }
}

function intakeFileList(fileList) {
  if (!fileList.length) return;
  withIntakeLock(async () => {
    let entries;
    try {
      entries = await Promise.all(
        Array.from(fileList).map(async (f) => ({ name: f.name, buffer: await f.arrayBuffer(), blob: f }))
      );
    } catch (err) {
      showError(
        "Couldn't read a dropped item — if you dropped the flight folder, open it and drop the files inside it instead."
      );
      return;
    }
    addStaged(entries.map(lookedInto));
    clearError();
  });
}

generateBtn.addEventListener("click", () => {
  if (!staged.length) return;
  // The buffers are transferred to the worker, so this is a one-shot: keep the
  // summary on screen for context but drop our claim on the memory.
  const entries = staged;
  setStaged([]);
  runFiles(entries, rocketNameInput.value);
});

clearBtn.addEventListener("click", () => {
  setStaged([]);
  clearError();
});

stagedList.addEventListener("click", (ev) => {
  const b = ev.target.closest("button[data-name]");
  if (!b || running || pending) return;
  setStaged(staged.filter((f) => f.name !== b.dataset.name));
  clearError();
});

fileInput.addEventListener("change", () => {
  intakeFileList(fileInput.files);
  fileInput.value = "";
});

dropzone.addEventListener("dragover", (ev) => {
  ev.preventDefault();
  if (engineReady && !running && !pending) dropzone.classList.add("dragging");
});
dropzone.addEventListener("dragleave", () => dropzone.classList.remove("dragging"));
dropzone.addEventListener("drop", (ev) => {
  ev.preventDefault();
  dropzone.classList.remove("dragging");
  intakeFileList(ev.dataTransfer.files);
});
dropzone.addEventListener("click", (ev) => {
  if (ev.target.closest("label")) return; // the label opens the picker itself
  if (engineReady && !running && !pending) fileInput.click();
});

// ---------- sample flight ----------

sampleBtn.addEventListener("click", () => {
  withIntakeLock(async () => {
    try {
      // no-cache for the same reason as the source zip in worker.js: stable URLs
      // across rebuilds, so revalidate rather than trust heuristic freshness.
      const manifest = await (
        await fetch("payload/sample/manifest.json", { cache: "no-cache" })
      ).json();
      const entries = await Promise.all(
        manifest.files.map(async (name) => {
          const resp = await fetch(`payload/sample/${encodeURIComponent(name)}`, {
            cache: "no-cache",
          });
          if (!resp.ok) throw new Error(`fetching sample ${name} failed (HTTP ${resp.status})`);
          return { name, buffer: await resp.arrayBuffer() };
        })
      );
      // The page's own doing, so the next flight dropped does not keep it.
      pageName = manifest.rocket_name;
      rocketNameInput.value = pageName;
      runFiles(entries, manifest.rocket_name);
    } catch (err) {
      showError(`Loading sample flight failed: ${err.message || err}`);
    }
  });
});

updateControls();

// ---------- views ----------

const VIEWS = ["analyze", "flights", "flight", "pilots", "pilot", "help"];

/* #/                        analyze a flight
   #/flights                 my saved flights
   #/flights/<id>            one saved flight
   #/pilots                  public logs
   #/pilots/@<name>          one flyer's public log
   #/pilots/@<name>/<id>     one public flight — the link a flyer shares
   #/help, #/help/<section>  help, scrolled to a section */
function route() {
  const parts = location.hash.replace(/^#\/?/, "").split("/").filter(Boolean).map((p) => {
    try { return decodeURIComponent(p); } catch (err) { return ""; }
  });
  let view = "analyze";
  if (parts[0] === "flights") view = parts[1] ? "flight" : "flights";
  else if (parts[0] === "pilots") view = parts[2] ? "flight" : parts[1] ? "pilot" : "pilots";
  else if (parts[0] === "help") view = "help";
  for (const v of VIEWS) el(`view-${v}`).hidden = v !== view;
  const tab = view === "analyze" ? "analyze" : parts[0];
  for (const a of document.querySelectorAll("#nav a")) a.classList.toggle("current", a.dataset.view === tab);
  if (view === "analyze") startEngine();
  el("engine-badge").hidden = view !== "analyze";
  if (view === "help") {
    // In-page anchors cannot be plain #ids here, because the hash is the route.
    const section = parts[1] && document.getElementById(`help-${parts[1]}`);
    if (section) section.scrollIntoView();
    else window.scrollTo(0, 0);
  } else if (view !== "analyze") {
    logui.render(view, parts);
    window.scrollTo(0, 0);
  }
}

logui.onCountChange((n) => { el("nav-count").textContent = n ? `(${n})` : ""; });
window.addEventListener("hashchange", route);
route();
