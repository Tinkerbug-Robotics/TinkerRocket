/* Tests for the page's reader of a flight file (Data_Analysis/webtool/flightfile.js).
 *
 * Run with:  node --test tests/js/
 *
 * The cases are the shared table both apps' writers and the report's reader
 * are tested with (tests_cpp/fixtures/app_behavior/flight_file.json), so the
 * page says of a file what the report will say of it.
 */

import { test } from "node:test";
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import { fileURLToPath } from "node:url";
import path from "node:path";

import {
  contentsText, crc32, FlightFileError, isFlightFile, MESSAGES, plainName, readFlightFile,
} from "../../Data_Analysis/webtool/flightfile.js";

const HERE = path.dirname(fileURLToPath(import.meta.url));
const FIXTURES = path.join(HERE, "..", "..", "tests_cpp", "fixtures", "app_behavior");
const TABLE = JSON.parse(readFileSync(path.join(FIXTURES, "flight_file.json"), "utf8"));
const bytesOf = (file) => new Uint8Array(readFileSync(path.join(FIXTURES, "flight_file", file)));

for (const c of TABLE.read) {
  test(`${c.file} reads as the table says`, () => {
    const bytes = bytesOf(c.file);
    if (c.error) {
      assert.throws(() => readFlightFile(bytes), (err) => {
        assert.ok(err instanceof FlightFileError);
        assert.equal(err.code, c.error);
        assert.ok(err.message.startsWith(MESSAGES[c.error]));
        return true;
      });
      return;
    }
    const held = readFlightFile(bytes);
    assert.equal(held.stored, c.ok.stored);
    if (!c.ok.stored) {
      assert.deepEqual(held, { stored: false });
      return;
    }
    assert.deepEqual(held.flight, c.ok.flight);
    assert.deepEqual(held.baseLogs, c.ok.base_logs);
    assert.deepEqual(held.files, c.ok.files);
  });
}

test("the table has a file of each kind", () => {
  const kinds = new Set(TABLE.read.map((c) => c.error || (c.ok.stored ? "ok" : "compressed")));
  assert.deepEqual([...kinds].sort(), ["compressed", "damaged", "missing_file", "no_manifest", "not_flight_file", "ok"]);
});

test("every file a writer makes is read back as what went in", () => {
  for (const c of TABLE.write.filter((w) => !w.refused)) {
    const held = readFlightFile(bytesOf(c.file));
    assert.deepEqual(held.flight, c.flight, c.name);
    assert.deepEqual(held.baseLogs, c.base_logs, c.name);
    assert.deepEqual(held.files, c.files.map((f) => f.name), c.name);
    assert.deepEqual(held.manifest, JSON.parse(c.manifest), c.name);
  }
});

test("an ArrayBuffer, and a view into a larger one, read the same", () => {
  const bytes = bytesOf("one_base_log.trflight");
  const whole = readFlightFile(bytes.buffer.slice(bytes.byteOffset, bytes.byteOffset + bytes.byteLength));
  const padded = new Uint8Array(bytes.length + 64);
  padded.set(bytes, 32);
  const inside = readFlightFile(padded.subarray(32, 32 + bytes.length));
  assert.deepEqual(whole.files, inside.files);
  assert.equal(whole.flight.rocket, "Rolly Polly");
});

test("bytes in front of the zip do not hide it, as the report's reader takes them", () => {
  const bytes = bytesOf("alone.trflight");
  const shifted = new Uint8Array(bytes.length + 100);
  shifted.set(bytes, 100);
  assert.deepEqual(readFlightFile(shifted).files, readFlightFile(bytes).files);
});

test("one changed byte in a log is caught, whichever log it is in", () => {
  const c = TABLE.write.find((w) => w.file === "one_base_log.trflight");
  const good = bytesOf(c.file);
  // Each entry: 30 bytes, its name, its bytes. manifest.json is the first.
  let at = 30 + "manifest.json".length + new TextEncoder().encode(c.manifest).length;
  for (const f of c.files) {
    const size = f.text != null ? new TextEncoder().encode(f.text).length : f.size;
    const bad = new Uint8Array(good);
    bad[at + 30 + f.name.length + Math.floor(size / 2)] ^= 0x01;
    assert.throws(() => readFlightFile(bad), (err) => err.code === "damaged" && err.message.includes(f.name), f.name);
    at += 30 + f.name.length + size;
  }
  // And in the manifest itself.
  const bad = new Uint8Array(good);
  bad[30 + "manifest.json".length + 5] ^= 0x01;
  assert.throws(() => readFlightFile(bad), (err) => err.code === "damaged");
});

test("nothing, and a few bytes, are not flight files", () => {
  for (const bytes of [new Uint8Array(0), new Uint8Array(21), new Uint8Array(4096)]) {
    assert.throws(() => readFlightFile(bytes), (err) => err.code === "not_flight_file");
  }
});

test("the checksum is the zip's", () => {
  assert.equal(crc32(new TextEncoder().encode("123456789")), 0xcbf43926);
  assert.equal(crc32(new Uint8Array(0)), 0);
});

test("a flight file is told by its name", () => {
  assert.equal(isFlightFile("flight_20261230_101500__a1cae150.trflight"), true);
  assert.equal(isFlightFile("FLIGHT.TRFLIGHT"), true);
  assert.equal(isFlightFile("flight.bin"), false);
  assert.equal(isFlightFile("flight.trflight.zip"), false);
  assert.equal(isFlightFile(null), false);
});

test("only a plain file name is one", () => {
  for (const good of ["flight_20261230_101500__a1cae150.bin", "lora_00012.bin", "a b.csv"]) {
    assert.equal(plainName(good), true, good);
  }
  for (const bad of ["", ".hidden", "a/b.bin", "a\\b.bin", "..", "manifest.json", "flüg.bin", "a\nb", "x".repeat(201), null, 7]) {
    assert.equal(plainName(bad), false, String(bad));
  }
});

test("the list under the box says what a flight file holds", () => {
  const say = (file) => contentsText(readFlightFile(bytesOf(file)));
  assert.equal(say("one_base_log.trflight"), "flight file: the flight log, its details and 1 base station log");
  assert.equal(say("two_base_logs.trflight"), "flight file: the flight log, its details and 2 base station logs");
  assert.equal(say("alone.trflight"), "flight file: the flight log");
  assert.equal(say("compressed.trflight"), "flight file");
  assert.equal(contentsText(null), "flight file");
});
