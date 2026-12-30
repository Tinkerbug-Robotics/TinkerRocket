/* Tests for the web tool's flight log rules (Data_Analysis/webtool/flightlog.js).
 *
 * Run with:  node --test tests/js/
 *
 * The module is plain ESM with no DOM, so it is imported exactly as the page
 * imports it. Each case is a decision a flyer would notice going wrong: two
 * flights sharing an id, a field named after the wrong town, a CSV that will
 * not open in the spreadsheet it replaces, a public log that drops a flight.
 */

import { test } from "node:test";
import assert from "node:assert/strict";

import {
  accountChanges, accountEntry, accountFiles, accountIsNewer, accountRow, applyDetails, applyFacts, canRegenerate,
  cleanHandle, cleanId, cleanVideoUrl, flightId, flownAt, localStamp,
  locationSuggestions, mergeWithAccount, motorSuggestions, newEntry, parseMotor, placeName, previousField,
  slug, sortEntries, toCSV, videoSite,
} from "../../Data_Analysis/webtool/flightlog.js";

// What flight_report.log_entry.log_facts says about the Goblin's 10/24 flight.
const GOBLIN = {
  file: "flight_20261024_144610.bin", rocket: "01 Goblin WM 4in",
  date_utc: "2026-10-24T14:45:10Z", date_source: "gnss",
  pad: { lat: 39.468661, lon: -75.292815, alt_m: 33.9, fixes: 30 },
  board: "V9", board_asserted: true, firmware: "41b2ab92", firmware_dirty: false,
  apogee_m: 844.76, max_speed_mps: 398.62, max_accel_g: 11.46, flight_time_s: 58.51,
  landing_distance_m: 374.6,
};

const NOW = new Date("2026-10-25T12:00:00Z");

test("an id is the liftoff time to the second, then the rocket", () => {
  assert.equal(flightId(GOBLIN, "Goblin WM 4in"), "20261024-144510-goblin-wm-4in");
  // Two rockets off one rack a minute apart never collide.
  assert.notEqual(
    flightId({ ...GOBLIN, date_utc: "2026-10-24T14:46:10Z" }, "Goblin WM 4in"),
    flightId(GOBLIN, "Goblin WM 4in"));
});

test("a log with no date falls back to its file name, not to a shared default", () => {
  const a = flightId({ file: "flight_20260101_120000.bin" }, "X");
  const b = flightId({ file: "flight_20260101_130000.bin" }, "X");
  assert.notEqual(a, b);
  assert.ok(cleanId(a), a);
});

test("slugs survive accents, punctuation and empty names", () => {
  assert.equal(slug("Rolly Polly 54mm"), "rolly-polly-54mm");
  assert.equal(slug("Égalité / 2.0!"), "egalite-2-0");
  assert.equal(slug("///"), "flight");
});

test("the local date is the flyer's day, not UTC's", () => {
  // 9 pm in California is already the next day in UTC.
  const s = localStamp("2026-10-25T04:00:00Z", "America/Los_Angeles");
  assert.deepEqual(s, { local: "2026-10-24 21:00", tz: "America/Los_Angeles" });
  // A filename date has no zone and is shown as the board's clock had it.
  assert.deepEqual(localStamp("2026-07-05T17:45:32", "America/New_York"), { local: "2026-07-05 17:45", tz: null });
});

test("a new entry carries the log's facts and the flyer's answers, and nothing else", () => {
  const e = newEntry(GOBLIN, {
    rocket: " Goblin WM 4in ", motor: "J350W-L", locationName: "BARC",
    locationSource: "log", outcome: "success", notes: "  Nominal. ",
  }, NOW, "America/New_York");
  assert.equal(e.rocket, "Goblin WM 4in");
  assert.equal(e.notes, "Nominal.");
  assert.equal(e.date.local, "2026-10-24 10:45");
  assert.deepEqual(e.computer, { board: "V9", board_asserted: true, firmware: "41b2ab92", firmware_dirty: false });
  assert.equal(e.location.lat, 39.468661);
  assert.equal(e.results.apogee_m, 844.76);
  assert.equal(e.outcome, "success");
  assert.equal(newEntry(GOBLIN, { outcome: "great" }, NOW).outcome, null);
});

test("edits change the flyer's columns and leave the log's alone", () => {
  const e = newEntry(GOBLIN, { rocket: "Goblin", motor: "J350W" }, NOW, "UTC");
  const later = new Date("2026-10-26T00:00:00Z");
  const f = applyDetails(e, { motor: "J350W-L", notes: "Recovered intact", outcome: "partial" }, later);
  assert.equal(f.motor, "J350W-L");
  assert.equal(f.outcome, "partial");
  assert.deepEqual(f.computer, e.computer);
  assert.deepEqual(f.results, e.results);
  assert.equal(f.created, e.created);
  assert.equal(f.updated, later.toISOString());
  assert.equal(e.motor, "J350W", "the original is not mutated");
});

test("a regenerated report updates the log's columns and keeps every answer the flyer gave", () => {
  const saved = newEntry(GOBLIN, {
    rocket: "Goblin", motor: "J350W-L", locationName: "BARC", locationSource: "log",
    outcome: "success", notes: "Nominal.",
  }, NOW, "America/New_York");
  saved.files = { report: "report.html", data: ["flight_20261024_144610.bin"] };
  saved.keepData = true;
  const later = new Date("2026-11-29T13:00:00Z");
  // A newer analysis: the apogee read differently, a landing distance it no
  // longer finds, and a liftoff time moved by a second.
  const facts = { ...GOBLIN, apogee_m: 851.2, landing_distance_m: null, date_utc: "2026-10-24T14:45:11Z" };
  const e = applyFacts(saved, facts, later);
  assert.equal(e.results.apogee_m, 851.2);
  assert.equal(e.results.landing_distance_m, null, "the results match the new report, gaps included");
  for (const k of ["id", "rocket", "motor", "outcome", "notes", "created", "files", "keepData", "source_file"]) {
    assert.deepEqual(e[k], saved[k], `${k} moved`);
  }
  assert.equal(e.location.name, "BARC");
  assert.equal(e.date.utc, "2026-10-24T14:45:11Z");
  assert.equal(e.date.local, "2026-10-24 10:45", "the local date stays in the zone it was saved in");
  assert.equal(e.report_made, later.toISOString());
  assert.equal(saved.results.apogee_m, 844.76, "the saved entry is not mutated");
});

test("a regenerated report never loses the date or pad that say which flight it is", () => {
  const saved = newEntry(GOBLIN, { rocket: "Goblin" }, NOW, "UTC");
  const e = applyFacts(saved, { ...GOBLIN, date_utc: null, pad: null }, NOW);
  assert.deepEqual(e.date, saved.date);
  assert.deepEqual(e.location, saved.location);
});

test("only a flight saved with its own log can be regenerated", () => {
  assert.equal(canRegenerate({ files: { data: ["flight_20261024_144610.bin", "flight_20261024_144610.json"] } }), true);
  assert.equal(canRegenerate({ files: { data: ["lora_20261024_140000.bin"] } }), false, "a base-station log is not the flight");
  // #2210: the one flight file the apps share holds the log.
  assert.equal(canRegenerate({ files: { data: ["flight_20261024_144610__a1cae150.trflight"] } }), true);
  assert.equal(canRegenerate({ files: { data: ["flight_20261024_144610.json", "lora_20261024_140000.bin"] } }), false);
  assert.equal(canRegenerate({ files: { report: "report.html", data: [] } }), false);
  assert.equal(canRegenerate({}), false);
});

test("a pad near an earlier named flight is suggested that name, nearest first", () => {
  const saved = [
    { id: "a", location: { name: "BARC", lat: 39.4687, lon: -75.2930 } },       // ~20 m
    { id: "b", location: { name: "Far field", lat: 39.4800, lon: -75.2928 } },  // ~1.3 km
    { id: "c", location: { name: "", lat: 39.4686, lon: -75.2928 } },           // unnamed
    { id: "d", location: { name: "CENJARS", lat: 40.1631, lon: -74.0807 } },    // another state
  ];
  const prev = previousField(GOBLIN.pad, saved);
  assert.equal(prev.name, "BARC");
  assert.ok(prev.km < 0.05);
  assert.equal(previousField({ lat: 0.5, lon: 0.5 }, saved), null);
});

test("the map's name is offered after the flyer's own, and only once", () => {
  const saved = [{ id: "a", location: { name: "BARC", lat: 39.4687, lon: -75.2930 } }];
  const s = locationSuggestions(GOBLIN.pad, saved, "Hopewell Township, NJ");
  assert.deepEqual(s.map((x) => [x.name, x.source]), [["BARC", "log"], ["Hopewell Township, NJ", "map"]]);
  const same = locationSuggestions(GOBLIN.pad, [{ id: "z", location: { name: "Hopewell Township, NJ", lat: 39.4687, lon: -75.293 } }],
    "hopewell township, nj");
  assert.equal(same.length, 1);
});

test("Nominatim answers become short place names", () => {
  // The real answer for the Goblin's pad.
  assert.equal(placeName({
    name: "Hopewell Township",
    address: { town: "Hopewell Township", county: "Cumberland County", state: "New Jersey",
      "ISO3166-2-lvl4": "US-NJ", country: "United States", country_code: "us" },
  }), "Hopewell Township, NJ");
  assert.equal(placeName({ address: { village: "Kiel", state: "Schleswig-Holstein", country_code: "de" } }),
    "Kiel, Schleswig-Holstein");
  assert.equal(placeName({ address: { county: "Black Rock", state: "Nevada", "ISO3166-2-lvl4": "US-NV", country_code: "us" } }),
    "Black Rock, NV");
  assert.equal(placeName({}), "");
});

test("motor designations parse loosely and never throw", () => {
  assert.deepEqual(parseMotor("H130W-8"), { impulse: "H", thrust: 130, propellant: "W", delay: "8" });
  assert.deepEqual(parseMotor("g80t-7"), { impulse: "G", thrust: 80, propellant: "T", delay: "7" });
  assert.deepEqual(parseMotor("J350W-P"), { impulse: "J", thrust: 350, propellant: "W", delay: "P" });
  assert.deepEqual(parseMotor("1/2A3-4T"), { impulse: "1/2A", thrust: 3, propellant: "", delay: "4" });
  assert.equal(parseMotor("Estes"), null);
  assert.equal(parseMotor(null), null);
});

test("motor suggestions are this flyer's motors, newest first, each once", () => {
  const entries = [
    { motor: "G74-6", date: { utc: "2026-10-18T00:00:00Z" } },
    { motor: "H128W-14", date: { utc: "2026-07-05T00:00:00Z" } },
    { motor: "g74-6", date: { utc: "2026-06-01T00:00:00Z" } },
    { motor: "", date: { utc: "2026-10-20T00:00:00Z" } },
  ];
  assert.deepEqual(motorSuggestions(entries), ["G74-6", "H128W-14"]);
});

test("flights sort by when they flew, not when they were saved", () => {
  const sorted = sortEntries([
    { id: "old", date: { utc: "2025-09-27T15:00:00Z" }, created: "2026-10-25T00:00:00Z" },
    { id: "new", date: { utc: "2026-10-24T14:45:10Z" }, created: "2026-10-01T00:00:00Z" },
  ]);
  assert.deepEqual(sorted.map((e) => e.id), ["new", "old"]);
});

test("the CSV opens in the spreadsheet it replaces", () => {
  const e = newEntry(GOBLIN, {
    rocket: "Goblin", motor: "J350W", locationName: "BARC", outcome: "partial",
    notes: 'Chute "mostly" open,\nfin cracked',
  }, NOW, "America/New_York");
  const csv = toCSV([e]);
  const [header, row] = csv.split("\r\n");
  assert.ok(header.startsWith("Date,Rocket,Motor,Club/Location,Computer,Firmware,Max Alt (m),Max Speed (m/s)"));
  assert.ok(row.startsWith("2026-10-24 10:45,Goblin,J350W,BARC,V9,41b2ab92,844.8,398.6,58.5,Partial,"));
  assert.ok(csv.includes('"Chute ""mostly"" open,\nfin cracked"'));
});

// ---------- video link ----------

test("a video link is any http(s) web address, tidied as pasted", () => {
  assert.equal(cleanVideoUrl("https://www.youtube.com/watch?v=dQw4w9WgXcQ&t=42s"),
    "https://www.youtube.com/watch?v=dQw4w9WgXcQ&t=42s");
  assert.equal(cleanVideoUrl("http://vimeo.com/123456"), "http://vimeo.com/123456");
  // Whitespace from a paste, a link typed without its scheme, a shouted one.
  assert.equal(cleanVideoUrl("  https://youtu.be/abc123\n"), "https://youtu.be/abc123");
  assert.equal(cleanVideoUrl("youtu.be/abc123"), "https://youtu.be/abc123");
  assert.equal(cleanVideoUrl("youtube.com:443/shorts/xyz"), "https://youtube.com/shorts/xyz");
  assert.equal(cleanVideoUrl("HTTPS://YouTube.com/shorts/xyz"), "https://youtube.com/shorts/xyz");
});

test("nothing but a web address can become a video link", () => {
  for (const bad of [
    "", "   ", null, undefined, 42, "great flight", "youtube",
    "javascript:alert(1)", "JavaScript:alert(1)", " javascript:alert(1)", "javascript://%0aalert(1)",
    "data:text/html,<script>alert(1)</script>", "vbscript:msgbox", "file:///etc/passwd",
    "ftp://example.com/video.mp4", "mailto:me@example.com", "localhost/video", "https://localhost:8080/",
    "https://user:pass@example.com/video", "https://youtube.com@evil.example/", "https://.com/x",
    "https://example.com/" + "x".repeat(2000),
  ]) assert.equal(cleanVideoUrl(bad), null, String(bad));
});

test("the site a video link names is its host without www", () => {
  assert.equal(videoSite("https://www.youtube.com/watch?v=abc"), "youtube.com");
  assert.equal(videoSite("https://youtu.be/abc"), "youtu.be");
  assert.equal(videoSite(""), "");
});

test("the flyer's video link is kept, edited and cleared like their other columns", () => {
  const e = newEntry(GOBLIN, { rocket: "Goblin", video: " youtu.be/abc123 " }, NOW, "UTC");
  assert.equal(e.video, "https://youtu.be/abc123");
  assert.equal(newEntry(GOBLIN, { rocket: "Goblin" }, NOW, "UTC").video, "");
  // A link that is not one is never stored (the form refuses it first).
  assert.equal(newEntry(GOBLIN, { rocket: "Goblin", video: "javascript:alert(1)" }, NOW, "UTC").video, "");

  const edited = applyDetails(e, { video: "https://vimeo.com/123456" }, NOW);
  assert.equal(edited.video, "https://vimeo.com/123456");
  assert.equal(applyDetails(e, { notes: "windy" }, NOW).video, e.video, "an edit that leaves it out keeps it");
  assert.equal(applyDetails(e, { video: "" }, NOW).video, "", "clearing the field removes it");
  // A report made again keeps it: it is the flyer's, not the log's.
  assert.equal(applyFacts(e, GOBLIN, NOW).video, e.video);
});

test("the video link is the CSV's last column, after the spreadsheet's own", () => {
  const e = newEntry(GOBLIN, { rocket: "Goblin", video: "https://youtu.be/abc123" }, NOW, "UTC");
  const [header, row] = toCSV([e]).split("\r\n");
  assert.ok(header.endsWith(",Pad Lat,Pad Lon,Video"), header);
  assert.ok(row.endsWith(",https://youtu.be/abc123"), row);
});

test("only well-formed ids reach a URL", () => {
  assert.equal(cleanId("20261024-144510-goblin"), "20261024-144510-goblin");
  for (const bad of ["../../etc", "A", "-x", "x/y"]) assert.equal(cleanId(bad), null, bad);
});

// ---------- TinkerRocket accounts ----------

function savedGoblin(over = {}) {
  const e = newEntry(GOBLIN, { rocket: "Goblin WM 4in", motor: "J350W-M" }, NOW, "America/New_York");
  e.files = { report: "report.html", data: ["flight_20261024_144610.bin", "flight_20261024_144610.json"] };
  e.report_made = e.updated;
  return { ...e, ...over };
}

test("a public name is lowercase letters, digits and dashes, and keeps clear of odd input", () => {
  assert.equal(cleanHandle("@Chris-P"), "chris-p");
  assert.equal(cleanHandle("  goblin42 "), "goblin42");
  assert.equal(cleanHandle("a"), null, "one letter is too short");
  assert.equal(cleanHandle("-lead"), null);
  assert.equal(cleanHandle("dots.not.ok"), null);
  assert.equal(cleanHandle("x".repeat(31)), null);
  assert.equal(cleanHandle("../etc"), null);
});

test("the account keeps the flight, not this browser's notes about where its copies are", () => {
  const e = savedGoblin({ published: { owner: "alice" }, keepData: true, cloud: { public: true } });
  const a = accountEntry(e);
  assert.equal(a.published, undefined);
  assert.equal(a.keepData, undefined);
  assert.equal(a.cloud, undefined);
  assert.equal(a.rocket, "Goblin WM 4in");
  assert.equal(e.cloud.public, true, "the original is not changed");
});

test("a liftoff with a zone sorts by time; a file-name date with none sorts last rather than guessing", () => {
  assert.equal(flownAt(savedGoblin()), "2026-10-24T14:45:10Z");
  assert.equal(flownAt({ date: { utc: "2026-10-24T14:45:10" } }), null);
  assert.equal(flownAt({ date: { utc: null } }), null);
});

test("an account row can only share files the flight has", () => {
  const e = savedGoblin();
  assert.equal(accountRow(e, { isPublic: true, shareData: true }).share_data, true);
  assert.equal(accountRow({ ...e, files: { report: "report.html", data: [] } }, { isPublic: true, shareData: true }).share_data, false);
  const row = accountRow(e);
  assert.equal(row.is_public, false, "private unless asked");
  assert.equal(row.id, e.id);
  assert.equal(row.entry.id, row.id, "the database checks these match");
});

test("first save sends every file; saving again sends only what changed", () => {
  const e = savedGoblin();
  assert.deepEqual(accountFiles(e), ["report.html", "data/flight_20261024_144610.bin", "data/flight_20261024_144610.json"]);
  assert.deepEqual(accountChanges(e, null), { send: accountFiles(e), drop: [] });
  // An edit to the notes moves no file at all.
  assert.deepEqual(accountChanges(e, e), { send: [], drop: [] });
  // A report made again goes up; the log files, whose bytes never change, do not.
  assert.deepEqual(accountChanges(e, e, { replaceReport: true }), { send: ["report.html"], drop: [] });
  // Saved again without its files: the account's copies go.
  const bare = { ...e, files: { report: "report.html", data: [] } };
  assert.deepEqual(accountChanges(bare, e), { send: [], drop: ["data/flight_20261024_144610.bin", "data/flight_20261024_144610.json"] });
});

test("the account's copy wins when it was edited or its report made again somewhere else", () => {
  const here = savedGoblin();
  const row = (over) => ({ id: here.id, entry: { ...accountEntry(here), ...over } });
  assert.equal(accountIsNewer(here, row({})), false, "the same copy");
  assert.equal(accountIsNewer(here, row({ updated: "2026-10-26T00:00:00.000Z" })), true);
  assert.equal(accountIsNewer(here, row({ report_made: "2026-10-26T00:00:00.000Z" })), true);
  assert.equal(accountIsNewer(here, row({ updated: "2026-10-01T00:00:00.000Z" })), false, "this browser's is newer");
  assert.equal(accountIsNewer(null, row({})), true, "not in this browser at all");
});

test("My flights, signed in, lists each flight once and says where its copies are", () => {
  const both = savedGoblin();
  const hereOnly = savedGoblin({ id: "20261025-100000-here-only", date: { utc: "2026-10-25T10:00:00Z" } });
  const thereOnly = { ...accountEntry(savedGoblin()), id: "20261020-090000-there-only", date: { utc: "2026-10-20T09:00:00Z" } };
  const edited = { ...accountEntry(both), notes: "edited on the phone", updated: "2026-10-27T00:00:00.000Z" };
  const rows = [
    { id: both.id, entry: edited, is_public: true, share_data: false, updated_at: "2026-10-27T00:00:01Z" },
    { id: thereOnly.id, entry: thereOnly, is_public: false, share_data: false },
    { id: "../bad", entry: { id: "../bad" } },
  ];
  const out = mergeWithAccount([both, hereOnly], rows);
  assert.deepEqual(out.map((e) => [e.id, e.where]), [
    ["20261025-100000-here-only", "browser"],
    [both.id, "both"],
    ["20261020-090000-there-only", "account"],
  ]);
  const b = out.find((e) => e.id === both.id);
  assert.equal(b.notes, "edited on the phone", "the newer copy is shown");
  assert.equal(b.cloud.public, true);
  assert.equal(out.find((e) => e.where === "browser").cloud, null, "a stale account note is not trusted");
});
