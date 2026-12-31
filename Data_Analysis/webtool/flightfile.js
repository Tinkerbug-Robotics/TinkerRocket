/* A flight file (.trflight, #2210): one flight's logs in one file.

   A zip with no compression holding manifest.json, the rocket's log, its
   details and the base station logs of the flight. The apps share a flight as
   one; flight_report/flight_file.py is the format's reference and the reader
   the report itself uses.

   This is the page's own small reader. It says what is in a dropped flight
   file before the analysis runs: which files, whose rocket, and whether the
   file arrived whole. It reads a file whose entries are stored, which is how
   the apps write it. One that somebody zipped again with compression is left
   to the report's reader, which takes it all the same.

   Plain ESM with no DOM, so node tests it as the page loads it
   (tests/js/flightfile.test.mjs, against the case table both apps share). */

export const EXTENSION = ".trflight";
export const FORMAT = "tinkerrocket.flight";
export const MANIFEST_NAME = "manifest.json";

// The words of flight_file.FlightFileError, so the page says the same thing
// whether it or the report finds the fault.
export const MESSAGES = {
  not_flight_file: "This is not a flight file (.trflight), or it was cut short on the way.",
  no_manifest: "This file has no list of what is in it that this reader knows. It may need a newer version.",
  missing_file: "A file this flight file lists is not in it.",
  damaged: "A file in this flight file does not match its checksum: the file is damaged. Share the flight again.",
};

export class FlightFileError extends Error {
  constructor(code, detail = "") {
    super(detail ? `${MESSAGES[code]} (${detail})` : MESSAGES[code]);
    this.name = "FlightFileError";
    this.code = code;
  }
}

/* Told by the name alone, as a .bin is. */
export const isFlightFile = (name) => /\.trflight$/i.test(String(name == null ? "" : name));

/* A file name and nothing else: ASCII, no folder, not hidden. */
export function plainName(name) {
  if (typeof name !== "string" || !name || name.length > 200) return false;
  if (name.startsWith(".") || name === MANIFEST_NAME) return false;
  for (let i = 0; i < name.length; i += 1) {
    const c = name.charCodeAt(i);
    if (c < 0x20 || c >= 0x7f || '/\\:*?"<>|'.includes(name[i])) return false;
  }
  return true;
}

const CRC_TABLE = (() => {
  const table = new Uint32Array(256);
  for (let n = 0; n < 256; n += 1) {
    let c = n;
    for (let k = 0; k < 8; k += 1) c = c & 1 ? 0xedb88320 ^ (c >>> 1) : c >>> 1;
    table[n] = c >>> 0;
  }
  return table;
})();

export function crc32(bytes) {
  let c = 0xffffffff;
  for (let i = 0; i < bytes.length; i += 1) c = CRC_TABLE[(c ^ bytes[i]) & 0xff] ^ (c >>> 8);
  return (c ^ 0xffffffff) >>> 0;
}

const whole = (v) => (typeof v === "number" && Number.isInteger(v) ? v : null);

/* The zip's list of what it holds: name -> {method, crc, size, packed, at}.
   null where this reader cannot tell (a zip64 or a split one), which the
   report's reader may still take. */
function directory(bytes, view) {
  // The end record is the last thing in the file, but for a comment.
  let end = -1;
  for (let i = bytes.length - 22; i >= 0 && i >= bytes.length - 22 - 0xffff; i -= 1) {
    if (view.getUint32(i, true) === 0x06054b50 && i + 22 + view.getUint16(i + 20, true) <= bytes.length) {
      end = i;
      break;
    }
  }
  if (end < 0) throw new FlightFileError("not_flight_file");
  const count = view.getUint16(end + 10, true);
  const size = view.getUint32(end + 12, true);
  const offset = view.getUint32(end + 16, true);
  if (view.getUint16(end + 4, true) !== 0 || count === 0xffff || size === 0xffffffff || offset === 0xffffffff) {
    return null;
  }
  // Bytes in front of the zip move everything after them by the same amount.
  const start = end - size;
  const moved = start - offset;
  if (start < 0 || moved < 0) throw new FlightFileError("not_flight_file");
  const names = new TextDecoder("utf-8");
  const entries = new Map();
  let at = start;
  for (let n = 0; n < count; n += 1) {
    if (at + 46 > end || view.getUint32(at, true) !== 0x02014b50) throw new FlightFileError("not_flight_file");
    const nameLength = view.getUint16(at + 28, true);
    const next = at + 46 + nameLength + view.getUint16(at + 30, true) + view.getUint16(at + 32, true);
    if (next > end) throw new FlightFileError("not_flight_file");
    entries.set(names.decode(bytes.subarray(at + 46, at + 46 + nameLength)), {
      locked: (view.getUint16(at + 8, true) & 1) !== 0,
      method: view.getUint16(at + 10, true),
      crc: view.getUint32(at + 16, true),
      packed: view.getUint32(at + 20, true),
      size: view.getUint32(at + 24, true),
      at: view.getUint32(at + 42, true) + moved,
    });
    at = next;
  }
  return entries;
}

/* A stored entry's bytes, checked against its checksum. */
function member(bytes, view, name, entry) {
  const at = entry.at;
  if (at + 30 > bytes.length || view.getUint32(at, true) !== 0x04034b50) throw new FlightFileError("damaged", name);
  const from = at + 30 + view.getUint16(at + 26, true) + view.getUint16(at + 28, true);
  if (entry.packed !== entry.size || from + entry.size > bytes.length) throw new FlightFileError("damaged", name);
  const data = bytes.subarray(from, from + entry.size);
  if (crc32(data) !== entry.crc) throw new FlightFileError("damaged", name);
  return data;
}

/* What a flight file holds, from its bytes (an ArrayBuffer or a Uint8Array).

   {stored: true, manifest, flight, baseLogs, files}: `flight` is the
   manifest's {log, summary, rocket, network_id, rocket_id, flight_id} with
   null for what the app did not know; `baseLogs` is [{log, basis}]; `files`
   are the names the manifest lists, in its order, each one in the file and
   matching its checksum.

   {stored: false}: a zip this reader does not look inside.

   Throws FlightFileError, whose `code` is the shared case table's, where the
   file is not a flight file. */
export function readFlightFile(source) {
  const bytes = source instanceof Uint8Array ? source : new Uint8Array(source);
  const view = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength);
  if (bytes.length < 22) throw new FlightFileError("not_flight_file");
  const entries = directory(bytes, view);
  if (!entries) return { stored: false };
  const listed = entries.get(MANIFEST_NAME);
  if (!listed) throw new FlightFileError("no_manifest");
  if (listed.locked) throw new FlightFileError("not_flight_file");
  if (listed.method !== 0) return { stored: false };

  let manifest;
  try {
    const text = new TextDecoder("utf-8", { fatal: true, ignoreBOM: true })
      .decode(member(bytes, view, MANIFEST_NAME, listed));
    manifest = JSON.parse(text);
  } catch (err) {
    if (err instanceof FlightFileError) throw err;
    throw new FlightFileError("no_manifest");
  }
  const isObject = (o) => !!o && typeof o === "object" && !Array.isArray(o);
  const flight = isObject(manifest) ? manifest.flight : null;
  const version = isObject(manifest) ? whole(manifest.version) : null;
  if (!isObject(flight) || manifest.format !== FORMAT || version === null || version < 1 || !plainName(flight.log)) {
    throw new FlightFileError("no_manifest");
  }
  const logs = manifest.base_logs == null ? [] : manifest.base_logs;
  if (!Array.isArray(logs) || !logs.every((b) => isObject(b) && plainName(b.log))) {
    throw new FlightFileError("no_manifest");
  }
  const summary = flight.summary == null ? null : flight.summary;
  if (summary !== null && !plainName(summary)) throw new FlightFileError("no_manifest");

  const files = [flight.log, ...(summary ? [summary] : []), ...logs.map((b) => b.log)];
  let stored = true;
  for (const name of files) {
    const entry = entries.get(name);
    if (!entry) throw new FlightFileError("missing_file", name);
    if (entry.locked) throw new FlightFileError("not_flight_file", name);
    if (entry.method !== 0) stored = false;
    else member(bytes, view, name, entry);
  }
  if (!stored) return { stored: false };
  const rocket = typeof flight.rocket === "string" ? flight.rocket.trim() || null : null;
  return {
    stored: true,
    manifest,
    flight: {
      log: flight.log,
      summary,
      rocket,
      network_id: whole(flight.network_id),
      rocket_id: whole(flight.rocket_id),
      flight_id: whole(flight.flight_id),
    },
    baseLogs: logs.map((b) => ({ log: b.log, basis: typeof b.basis === "string" ? b.basis : null })),
    files,
  };
}

/* What the page says a dropped flight file is, in the list under the box. */
export function contentsText(held) {
  if (!held || !held.stored) return "flight file";
  const parts = ["the flight log"];
  if (held.flight.summary) parts.push("its details");
  const n = held.baseLogs.length;
  if (n) parts.push(`${n} base station log${n === 1 ? "" : "s"}`);
  const last = parts.pop();
  return `flight file: ${parts.length ? `${parts.join(", ")} and ${last}` : last}`;
}
