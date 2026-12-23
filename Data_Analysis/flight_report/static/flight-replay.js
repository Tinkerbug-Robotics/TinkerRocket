// Flight replay: a 3D re-creation of one TinkerRocket flight from its log.
//
// A classic script, inlined into the report after vendor/three-replay.js
// (which sets globalThis.TRThree). It defines globalThis.FlightReplay:
//
//   const replay = FlightReplay.mount(containerEl, spec, { units: 'metric' });
//   replay.play(); replay.seek(t); replay.setUnits('imperial'); replay.destroy();
//
// Options: units ('metric' | 'imperial'), unitsToggle (false hides the
// viewer's own m/ft button, for a page that has one), showWarnings (false
// leaves the spec's warnings to the page), lengthM / diameterM / accent (the
// generic rocket), rocketModel ('generic' ignores an attached design).
//
// `spec` is what flight_report/modules/replay.py builds. Frames, as the log has them:
//   position  ENU metres from the pad origin the firmware froze
//   attitude  quaternion body->NED (w,x,y,z), nose on body +X
// The scene is Y-up: x = east, y = up, z = south (so -z is north).
//
// Everything drawn at time T is a pure function of T — the smoke, the trail,
// the canopies — so scrubbing backwards is exact, not a re-simulation.

(function () {
'use strict';

const { THREE, OrbitControls, LineSegments2, LineSegmentsGeometry, LineMaterial } = globalThis.TRThree || {};
// Without three.js there is nothing to draw with; the page reports it.
if (!THREE) return;

const DEG = Math.PI / 180;
const UP = new THREE.Vector3(0, 1, 0);
const ESRI = 'https://services.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile';
const ESRI_CREDIT = 'Imagery: Esri, Maxar, Earthstar Geographics, and the GIS User Community';

// NED -> scene. Columns are where N, E, D land: N -> -z, E -> +x, D -> -y.
const Q_NED_TO_SCENE = new THREE.Quaternion().setFromRotationMatrix(
  new THREE.Matrix4().makeBasis(
    new THREE.Vector3(0, 0, -1), new THREE.Vector3(1, 0, 0), new THREE.Vector3(0, -1, 0)));

const COLORS = {
  boost: 0xff6b1a, coast: 0xffd23f, descent: 0xffffff, bridged: 0xc0c4c8,
  gnss: 0xff9d3c, ghost: 0xffffff,
};

const ACCENTS = {
  blue: 0x1f6feb, red: 0xd7263d, green: 0x2a9d4b, orange: 0xff6a13, purple: 0x7b3fe4,
  yellow: 0xf2c200, black: 0x1d1f22, pink: 0xe0559a, silver: 0x9aa3ad, gold: 0xc9a227,
};

// ---------------------------------------------------------------------------
// data

function column(a) {
  const out = new Float64Array(a.length);
  let last = 0;
  for (let i = 0; i < a.length; i++) {
    const v = a[i];
    if (v === null || v === undefined || !Number.isFinite(v)) out[i] = last;
    else { out[i] = v; last = v; }
  }
  return out;
}

/** Index i with t[i] <= T < t[i+1], and the fraction between them. */
function locate(t, T) {
  const n = t.length;
  if (n < 2 || T <= t[0]) return [0, 0];
  if (T >= t[n - 1]) return [n - 2, 1];
  let lo = 0, hi = n - 1;
  while (hi - lo > 1) {
    const mid = (lo + hi) >> 1;
    if (t[mid] <= T) lo = mid; else hi = mid;
  }
  const span = t[lo + 1] - t[lo];
  return [lo, span > 0 ? (T - t[lo]) / span : 0];
}

function lerpAt(t, y, T) {
  const [i, f] = locate(t, T);
  return y[i] + (y[i + 1] - y[i]) * f;
}

function smoothstep(a, b, x) {
  const k = Math.min(1, Math.max(0, (x - a) / (b - a)));
  return k * k * (3 - 2 * k);
}

function prepare(spec) {
  const nav = spec.nav;
  const d = {
    spec,
    t: column(nav.t), e: column(nav.e), n: column(nav.n), u: column(nav.u),
    ve: column(nav.ve), vn: column(nav.vn), vu: column(nav.vu),
    qw: column(nav.qw), qx: column(nav.qx), qy: column(nav.qy), qz: column(nav.qz),
    roll: column(nav.roll),
    bridged: nav.bridged ? Uint8Array.from(nav.bridged) : null,
    window: spec.window,
    events: spec.events || [],
  };
  d.N = d.t.length;
  const ev = Object.fromEntries(d.events.map(x => [x.key, x.t]));
  d.ev = ev;
  d.launch = ev.launch ?? d.window[0];
  d.burnout = ev.burnout ?? null;
  d.apogee = ev.apogee ?? null;
  d.landed = ev.landed ?? null;
  d.chutes = d.events.filter(x => x.chute);
  d.firstChute = d.chutes.length ? d.chutes[0].t : null;

  // On the pad the nav position wanders with GNSS noise; the rocket does not.
  // Hold it where it was at launch.
  const [li, lf] = locate(d.t, d.launch);
  d.launchE = d.e[li] + (d.e[li + 1] - d.e[li]) * lf;
  d.launchN = d.n[li] + (d.n[li + 1] - d.n[li]) * lf;
  d.launchU = d.u[li] + (d.u[li + 1] - d.u[li]) * lf;
  d.h0 = 0;   // set once the rocket's size is known (restHeight)

  // The ground is drawn flat at the pad's height, but the log lands a few
  // metres off it (a field that slopes, a barometer that drifted). Ramp a
  // vertical correction in across the descent so touchdown meets the ground
  // at the moment the log says it did. Display only: the HUD reads the log.
  d.uLand = d.launchU;
  if (d.landed !== null && d.apogee !== null && d.landed > d.apogee) {
    let s = 0, c = 0;
    for (let i = 0; i < d.N; i++) {
      if (d.t[i] >= d.landed && d.t[i] <= d.landed + 2) { s += d.u[i]; c++; }
    }
    if (c) d.uLand = s / c;
    if (Math.abs(d.uLand - d.launchU) > 30) d.uLand = d.launchU;
  }

  // Wind: the canopy drifts with it, so read it off the final descent.
  d.wind = new THREE.Vector3();
  const lastChute = d.chutes.length ? d.chutes[d.chutes.length - 1].t : null;
  if (lastChute !== null && d.landed !== null && d.landed - lastChute > 6) {
    let se = 0, sn = 0, c = 0;
    for (let i = 0; i < d.N; i++) {
      if (d.t[i] > lastChute + 3 && d.t[i] < d.landed - 1 && !(d.bridged && d.bridged[i])) {
        se += d.ve[i]; sn += d.vn[i]; c++;
      }
    }
    if (c) d.wind.set(se / c, 0, -sn / c);
  }
  if (d.wind.length() > 15) d.wind.setLength(15);

  // IMU: |a| and axial, for the HUD and the motor flame.
  const a = spec.accel;
  if (a && a.t && a.t.length > 1) {
    d.accT = column(a.t); d.accG = column(a.g);
    d.accAx = a.axial ? column(a.axial) : null;
  }
  d.axialPeak = 1;
  if (d.accAx && d.burnout !== null) {
    for (let i = 0; i < d.accT.length; i++) {
      if (d.accT[i] >= d.launch && d.accT[i] <= d.burnout) d.axialPeak = Math.max(d.axialPeak, d.accAx[i]);
    }
  }

  // Altitude for the HUD (modules/replay.py): the barometer on the report's
  // reference with deployment-charge pulses cut out, and the flown track where
  // the barometer has nothing (src 1).
  if (spec.alt && spec.alt.t && spec.alt.t.length > 1) {
    d.altT = column(spec.alt.t); d.altM = column(spec.alt.m);
    d.altSrc = spec.alt.src ? Uint8Array.from(spec.alt.src) : null;
  }

  if (spec.gnss && spec.gnss.t && spec.gnss.t.length) {
    d.gT = column(spec.gnss.t); d.gE = column(spec.gnss.e);
    d.gN = column(spec.gnss.n); d.gU = column(spec.gnss.u);
  }

  // Apogee by the trusted track, for scene sizing.
  d.maxU = 0; d.maxRange = 0;
  for (let i = 0; i < d.N; i++) {
    d.maxU = Math.max(d.maxU, d.u[i]);
    d.maxRange = Math.max(d.maxRange, Math.hypot(d.e[i] - d.launchE, d.n[i] - d.launchN));
  }
  return d;
}

/** Height to draw at. The log's `u` is the flight computer's height above the
 *  pad origin; the drawing wants the rocket standing on the pad at liftoff
 *  (offset h0 - launchU) and on the grass at touchdown (offset -uLand), with
 *  the change spread across the descent. The HUD reads the log, not this. */
function visualU(d, T, u) {
  let off = d.h0 - d.launchU;
  if (d.landed !== null && d.apogee !== null && d.landed > d.apogee && T > d.apogee) {
    const k = Math.min(1, (T - d.apogee) / (d.landed - d.apogee));
    off += (-d.uLand - off) * k;
  }
  return u + off;
}

const _qa = new THREE.Quaternion(), _qb = new THREE.Quaternion();

/** Everything the frame needs at time T, written into `S` (no allocation). */
function sampleInto(d, T, S) {
  const Tc = Math.max(T, d.launch);       // pad hold for position
  let [i, f] = locate(d.t, Tc);
  const e = d.e[i] + (d.e[i + 1] - d.e[i]) * f;
  const n = d.n[i] + (d.n[i + 1] - d.n[i]) * f;
  const u = d.u[i] + (d.u[i + 1] - d.u[i]) * f;
  S.e = T < d.launch ? d.launchE : e;
  S.n = T < d.launch ? d.launchN : n;
  S.u = T < d.launch ? d.launchU : u;
  S.pos.set(S.e, visualU(d, T, S.u), -S.n);

  [i, f] = locate(d.t, T);
  S.ve = d.ve[i] + (d.ve[i + 1] - d.ve[i]) * f;
  S.vn = d.vn[i] + (d.vn[i + 1] - d.vn[i]) * f;
  S.vu = d.vu[i] + (d.vu[i + 1] - d.vu[i]) * f;
  if (T < d.launch) { S.ve = S.vn = S.vu = 0; }
  S.vel.set(S.ve, S.vu, -S.vn);
  S.speed = Math.hypot(S.ve, S.vn, S.vu);
  S.roll = d.roll[i] + (d.roll[i + 1] - d.roll[i]) * f;
  S.bridged = d.bridged ? (d.bridged[i] || d.bridged[i + 1]) : 0;

  _qa.set(d.qx[i], d.qy[i], d.qz[i], d.qw[i]).normalize();
  _qb.set(d.qx[i + 1], d.qy[i + 1], d.qz[i + 1], d.qw[i + 1]).normalize();
  _qa.slerp(_qb, f);
  const { x, y, z, w } = _qa;
  S.noseUp = Math.max(-1, Math.min(1, -2 * (x * z - w * y)));
  S.tilt = Math.acos(S.noseUp) / DEG;
  S.quat.copy(Q_NED_TO_SCENE).multiply(_qa);

  S.accel = d.accT ? lerpAt(d.accT, d.accG, T) : NaN;
  S.axial = d.accAx ? lerpAt(d.accT, d.accAx, T) : NaN;
  S.range = Math.hypot(S.e - d.launchE, S.n - d.launchN);
  return S;
}

/** How far below its centre the rocket reaches at a given attitude. */
function reachDown(dims, noseUp) {
  const R = dims.D / 2;
  return (dims.L / 2 + dims.D * 0.35) * Math.abs(noseUp) + (R + dims.D * 1.3) * Math.sqrt(Math.max(0, 1 - noseUp * noseUp));
}

function setRestHeight(d, dims, S) {
  d.h0 = 0;
  sampleInto(d, d.launch - 0.05, S);
  d.h0 = 0.06 + reachDown(dims, S.noseUp);
}

function newState() {
  return {
    pos: new THREE.Vector3(), vel: new THREE.Vector3(), quat: new THREE.Quaternion(),
    e: 0, n: 0, u: 0, ve: 0, vn: 0, vu: 0, speed: 0, roll: 0, tilt: 0, noseUp: 1,
    accel: NaN, axial: NaN, range: 0, bridged: 0,
  };
}

function phaseAt(d, T) {
  if (T < d.launch) return { key: 'pad', label: 'On the pad' };
  if (d.landed !== null && T >= d.landed) return { key: 'landed', label: 'Landed' };
  const chutes = d.chutes.filter(c => T >= c.t);
  if (chutes.length) {
    const c = chutes[chutes.length - 1];
    if (c.chute === 'drogue') return { key: 'drogue', label: 'Under drogue' };
    return { key: 'main', label: d.chutes.length > 1 ? 'Under main' : 'Under canopy' };
  }
  if (d.burnout !== null && T < d.burnout) return { key: 'boost', label: 'Powered ascent' };
  if (d.burnout === null && T < d.launch + 1.5) return { key: 'boost', label: 'Powered ascent' };
  if (d.apogee === null || T < d.apogee) return { key: 'coast', label: 'Coasting' };
  return { key: 'fall', label: 'Descending' };
}

// ---------------------------------------------------------------------------
// playback rate: slow through the quick moments, fast through the long descent

function autoRate(d, T) {
  const wins = [];
  const burn = d.burnout ?? d.launch + 1.5;
  wins.push([d.launch - 0.6, burn + 0.6, 0.25, 0.4]);
  const marks = d.chutes.map(c => c.t);
  if (d.apogee !== null && !marks.some(t => Math.abs(t - d.apogee) < 2)) marks.push(d.apogee);
  for (const m of marks) wins.push([m - 1.0, m + 2.0, 0.5, 0.5]);
  const lastSlow = Math.max(burn + 0.6, ...marks.map(m => m + 2.0));
  if (d.landed !== null) {
    const span = d.landed - 3 - (lastSlow + 1);
    if (span > 8) wins.push([lastSlow + 1, d.landed - 3, span > 60 ? 8 : span > 25 ? 5 : 3, 1.5]);
  }
  let lr = 0;
  for (const [a, b, r, ramp] of wins) {
    const w = smoothstep(a - ramp, a, T) * (1 - smoothstep(b, b + ramp, T));
    if (w > 0) lr += w * Math.log(r);
  }
  return Math.exp(Math.max(Math.log(0.25), Math.min(Math.log(8), lr)));
}

// ---------------------------------------------------------------------------
// units

const UNITS = {
  metric: {
    len: v => `${fmt(v, Math.abs(v) < 100 ? 1 : 0)} m`,
    vz: v => `${fmt(v, 1)} m/s`,
    spd: v => `${fmt(v, Math.abs(v) < 100 ? 1 : 0)} m/s`,
    ringStep: [50, 100, 250, 500, 1000, 2000], ringUnit: 1, ringLabel: 'm',
  },
  imperial: {
    len: v => `${fmt(v * 3.280839895, 0)} ft`,
    vz: v => `${fmt(v * 3.280839895, 1)} ft/s`,
    spd: v => `${fmt(v * 2.236936292, 0)} mph`,
    ringStep: [200, 500, 1000, 2000, 3000, 5000], ringUnit: 0.3048, ringLabel: 'ft',
  },
};

function fmt(v, nd) {
  if (!Number.isFinite(v)) return '—';
  // Round first so a value that rounds to zero does not print as "-0".
  const r = Number(v.toFixed(nd)) || 0;
  return r.toLocaleString('en-US', { minimumFractionDigits: nd, maximumFractionDigits: nd });
}

// ---------------------------------------------------------------------------
// geometry

/** The OpenRocket design attached to the flight, if it can be drawn. */
function orkModelOf(spec) {
  const m = spec.rocketModel;
  return m && m.profile && m.profile.length && m.length > 0 && m.diameter > 0 ? m : null;
}

function rocketDims(spec, opts) {
  const name = `${spec.flight?.label || ''} ${spec.flight?.rocket || ''}`;
  const mm = /(\d{2,3})\s*mm/i.exec(name);
  const ork = orkModelOf(spec);
  const D = opts.diameterM ?? (ork ? ork.diameter : mm ? Number(mm[1]) / 1000 : 0.054);
  const L = opts.lengthM ?? (ork ? ork.length : Math.min(2.6, Math.max(0.6, D * 15)));
  let accent = opts.accent ?? null;
  if (accent === null) {
    for (const [word, c] of Object.entries(ACCENTS)) {
      if (new RegExp(`\\b${word}\\b`, 'i').test(name)) { accent = c; break; }
    }
  }
  return { L, D, accent: accent ?? ACCENTS.orange };
}

/** Body-tube paint: off-white with V-2-style quadrant bands near the nose and
 *  the fins, plus one stripe along the length, so roll reads from any camera.
 *  u runs around the tube, v along it (0 = aft end). `bands` are [from, to]
 *  in metres from the aft end; `base` replaces the off-white (no bands then
 *  unless given). */
function bodyTexture(accentCss, bodyLen, D, { bands = null, base = '#f1f2ee' } = {}) {
  const c = document.createElement('canvas');
  c.width = 256; c.height = 1024;
  const x = c.getContext('2d');
  x.fillStyle = base;
  x.fillRect(0, 0, c.width, c.height);
  const dark = '#1d1f22';
  const vAt = m => c.height * (1 - m / bodyLen);   // metres from the aft end -> canvas y
  const band = (from, to, invert) => {
    for (let q = 0; q < 4; q++) {
      if ((q % 2 === 0) !== invert) {
        x.fillStyle = dark;
        x.fillRect((q * c.width) / 4, vAt(to), c.width / 4 + 0.5, vAt(from) - vAt(to));
      }
    }
  };
  const bs = bands ?? [[bodyLen - 4.2 * D, bodyLen - 2.4 * D], [2.9 * D, 4.4 * D]];  // below the nose, above the fins
  bs.forEach(([from, to], k) => { if (to > from) band(from, to, k % 2 === 1); });
  // A stripe down one side, in the accent colour.
  x.fillStyle = accentCss;
  x.fillRect(c.width * 0.355, 0, c.width * 0.04, c.height);
  // Hairline panel seams catch the light.
  x.fillStyle = 'rgba(0,0,0,0.12)';
  for (const m of [bodyLen * 0.5]) x.fillRect(0, vAt(m), c.width, 2);
  const t = new THREE.CanvasTexture(c);
  t.colorSpace = THREE.SRGBColorSpace;
  t.anisotropy = 8;
  return t;
}

function buildRocket({ L, D, accent }) {
  const g = new THREE.Group();
  const R = D / 2;
  const noseLen = Math.min(4.5 * D, 0.3 * L);
  const bodyLen = L - noseLen;
  const accentCss = `#${new THREE.Color(accent).getHexString()}`;
  const paint = { roughness: 0.38, metalness: 0.0, clearcoat: 0.8, clearcoatRoughness: 0.18 };
  const bodyMat = new THREE.MeshPhysicalMaterial({ ...paint, map: bodyTexture(accentCss, bodyLen, D) });
  const accentMat = new THREE.MeshPhysicalMaterial({ ...paint, color: accent });
  const darkMat = new THREE.MeshStandardMaterial({ color: 0x222428, roughness: 0.55, metalness: 0.6 });
  const sootMat = new THREE.MeshStandardMaterial({ color: 0x0c0c0d, roughness: 0.9, metalness: 0.0 });
  const add = (geo, mat) => { const m = new THREE.Mesh(geo, mat); m.castShadow = true; m.receiveShadow = true; g.add(m); return m; };

  const body = new THREE.CylinderGeometry(R, R, bodyLen, 48, 1, true);
  body.rotateZ(-Math.PI / 2);
  body.translate(-L / 2 + bodyLen / 2, 0, 0);
  add(body, bodyMat);

  // Tangent ogive, from the shoulder to the tip.
  const rho = (R * R + noseLen * noseLen) / (2 * R);
  const pts = [];
  for (let i = 0; i <= 32; i++) {
    const x = noseLen * (1 - i / 32);           // distance from the tip
    const r = Math.max(0, Math.sqrt(Math.max(0, rho * rho - (noseLen - x) ** 2)) + R - rho);
    pts.push(new THREE.Vector2(r, noseLen - x));
  }
  const nose = new THREE.LatheGeometry(pts, 48);
  nose.rotateZ(-Math.PI / 2);
  nose.translate(L / 2 - noseLen, 0, 0);
  add(nose, accentMat);

  // Clipped-delta fins with rounded edges: root along +x, span along +y.
  const cr = Math.min(2.4 * D, 0.24 * L), ct = 0.9 * D, span = 1.3 * D, sweep = cr - ct;
  const th = Math.max(0.003, D * 0.05);
  const shape = new THREE.Shape();
  shape.moveTo(0, 0); shape.lineTo(cr, 0); shape.lineTo(cr - sweep * 0.55, span);
  shape.lineTo(cr - sweep * 0.55 - ct, span); shape.lineTo(0, 0);
  const bev = th * 0.45;
  const finGeo = new THREE.ExtrudeGeometry(shape, {
    depth: th - 2 * bev, bevelEnabled: true, bevelThickness: bev, bevelSize: bev, bevelSegments: 2,
  });
  finGeo.translate(-L / 2 + D * 0.15, R * 0.98, -(th - 2 * bev) / 2);
  const nFins = 4;
  for (let k = 0; k < nFins; k++) {
    const m = add(finGeo, accentMat);
    m.rotation.x = (k * 2 * Math.PI) / nFins + Math.PI / 4;
  }

  // Rail buttons on body +y, the side the rail sits on (see buildPad).
  const btn = new THREE.CylinderGeometry(D * 0.09, D * 0.11, D * 0.12, 12);
  for (const at of [-L / 2 + D * 1.2, -L / 2 + bodyLen * 0.62]) {
    const b = add(btn.clone().translate(at, R + D * 0.05, 0), darkMat);
    b.castShadow = false;
  }

  // Motor: retainer ring, nozzle, sooty throat.
  const ring = new THREE.CylinderGeometry(R * 0.72, R * 0.72, D * 0.16, 32, 1, false);
  ring.rotateZ(-Math.PI / 2);
  ring.translate(-L / 2 - D * 0.06, 0, 0);
  add(ring, darkMat);
  const nozzle = new THREE.CylinderGeometry(R * 0.36, R * 0.5, D * 0.3, 24, 1, true);
  nozzle.rotateZ(-Math.PI / 2);
  nozzle.translate(-L / 2 - D * 0.2, 0, 0);
  add(nozzle, darkMat);
  const throat = new THREE.CircleGeometry(R * 0.36, 24);
  throat.rotateY(-Math.PI / 2);
  throat.translate(-L / 2 - D * 0.33, 0, 0);
  add(throat, sootMat);
  const tail = new THREE.CircleGeometry(R, 48);
  tail.rotateY(-Math.PI / 2);
  tail.translate(-L / 2, 0, 0);
  add(tail, darkMat);

  g.userData = { L, D, R, span, tailX: -L / 2 - D * 0.35 };
  return g;
}

/** The rocket from its OpenRocket design (spec.rocketModel, from
 *  flight_report/openrocket.py): the airframe's outline turned on a lathe part by part,
 *  each fin set from its own outline, launch lugs or rail buttons, and the
 *  motor's retainer and nozzle. Colours come from the design where it has
 *  them; elsewhere the generic model's paint (off-white body with roll bands,
 *  the accent on the nose and fins), so roll still reads. Design x runs aft
 *  from the nose tip; the model's +x is the nose, centred on the airframe. */
function buildOrkRocket(model, { accent }) {
  const g = new THREE.Group();
  const L = model.length, D = model.diameter, R = D / 2;
  const X = x => L / 2 - x;
  const accentCss = `#${new THREE.Color(accent).getHexString()}`;
  const paint = { roughness: 0.38, metalness: 0.0, clearcoat: 0.8, clearcoatRoughness: 0.18 };
  const css = rgb => `#${new THREE.Color().setRGB(rgb[0], rgb[1], rgb[2], THREE.SRGBColorSpace).getHexString()}`;
  const shiny = shine => (Number.isFinite(shine) ? { roughness: 0.7 - 0.55 * shine, clearcoat: shine } : {});
  const matFor = (part, fallback) => (part.color
    ? new THREE.MeshPhysicalMaterial({ ...paint, ...shiny(part.shine), color: css(part.color) })
    : fallback);
  const accentMat = new THREE.MeshPhysicalMaterial({ ...paint, color: accent });
  const darkMat = new THREE.MeshStandardMaterial({ color: 0x222428, roughness: 0.55, metalness: 0.6, side: THREE.DoubleSide });
  const sootMat = new THREE.MeshStandardMaterial({ color: 0x0c0c0d, roughness: 0.9, metalness: 0.0 });
  const add = (geo, mat) => { const m = new THREE.Mesh(geo, mat); m.castShadow = true; m.receiveShadow = true; g.add(m); return m; };

  // Paint for uncoloured tubes, laid along the whole airframe so the bands
  // sit below the nose and above the fins wherever the tube joints fall.
  const nose = model.profile[0];
  const noseAft = nose.part === 'nosecone' ? nose.points[nose.points.length - 1][0] : L * 0.2;
  const finLE = model.fins.length ? Math.max(...model.fins.map(f => f.x)) : L - 2.5 * D;
  const fore = [L - noseAft - 4.2 * D, L - noseAft - 2.4 * D];
  const aft = [L - finLE + 0.35 * D, L - finLE + 1.85 * D];
  const bands = fore[0] > aft[1] + D ? [fore, aft] : [aft];
  const bodyMat = new THREE.MeshPhysicalMaterial({ ...paint, map: bodyTexture(accentCss, L, D, { bands }) });
  const tubeMat = part => {
    if (!part.color) return bodyMat;
    const c = new THREE.Color(css(part.color));
    const hsl = c.getHSL({});
    const map = bodyTexture(hsl.l > 0.55 ? '#1d1f22' : '#f1f2ee', L, D, { bands: [], base: css(part.color) });
    return new THREE.MeshPhysicalMaterial({ ...paint, ...shiny(part.shine), map });
  };
  // A lathe's v runs along its own points; repaint it along the airframe so
  // one texture spans every tube.
  const alongAirframe = geo => {
    const pos = geo.attributes.position, uv = geo.attributes.uv;
    for (let i = 0; i < pos.count; i++) uv.setY(i, (pos.getX(i) + L / 2) / L);
    uv.needsUpdate = true;
    return geo;
  };

  let prevAft = null;
  for (const part of model.profile) {
    const pts = part.points.map(([x, r]) => new THREE.Vector2(Math.max(r, 0), X(x))).reverse();
    if (pts.length < 2) continue;
    const geo = new THREE.LatheGeometry(pts, 64);
    geo.rotateZ(-Math.PI / 2);
    alongAirframe(geo);
    add(geo, part.part === 'nosecone' ? matFor(part, accentMat) : tubeMat(part));
    // A step in radius between parts (a shoulder, a coupler band) gets a face.
    const [fx, fr] = part.points[0];
    if (prevAft && Math.abs(prevAft[1] - fr) > 0.0005) {
      const ring = new THREE.RingGeometry(Math.min(prevAft[1], fr), Math.max(prevAft[1], fr), 64);
      ring.rotateY(Math.PI / 2);
      ring.translate(X(fx), 0, 0);
      add(ring, darkMat);
    }
    prevAft = part.points[part.points.length - 1];
  }
  const tailR = prevAft ? prevAft[1] : R;
  const tailX0 = X(prevAft ? prevAft[0] : L);
  if (tailR > 0.001) {
    const cap = new THREE.CircleGeometry(tailR, 64);
    cap.rotateY(-Math.PI / 2);
    cap.translate(tailX0, 0, 0);
    add(cap, darkMat);
  }

  // The rail sits on body +y (see buildPad): turn the design so its first lug
  // or button is there, or, with none, so the rail runs between two fins.
  const lugs = model.lugs || [];
  const fins = model.fins || [];
  const railAng = lugs.length ? lugs[0].angle
    : fins.length ? (fins[0].angle || 0) + 180 / Math.max(1, fins[0].count || 3) : 0;
  const turn = deg => (deg - railAng) * DEG;

  let span = 0;
  for (const f of fins) {
    if (!f.points || f.points.length < 3) continue;
    const shape = new THREE.Shape(f.points.map(([px, py]) => new THREE.Vector2(-px, py)));
    const th = Math.max(0.002, f.thickness || D * 0.05);
    const bev = th * 0.45;
    const geo = new THREE.ExtrudeGeometry(shape, {
      depth: th - 2 * bev, bevelEnabled: true, bevelThickness: bev, bevelSize: bev, bevelSegments: 2,
    });
    geo.translate(X(f.x), (f.radius || R) * 0.98, -(th - 2 * bev) / 2);
    const mat = matFor(f, accentMat);
    const n = Math.max(1, f.count || 3);
    for (let k = 0; k < n; k++) {
      const m = add(geo, mat);
      m.rotation.x = turn(f.angle || 0) + (k * 2 * Math.PI) / n;
    }
    span = Math.max(span, ...f.points.map(p => p[1]));
  }
  if (!span) span = 1.3 * D;

  const lugMat = new THREE.MeshStandardMaterial({ color: 0x222428, roughness: 0.55, metalness: 0.6 });
  const drawn = lugs.length ? lugs : [   // none in the design: buttons to ride the rail
    { kind: 'button', x: L - 1.2 * D, radius: D * 0.1, height: D * 0.12, angle: railAng, bodyRadius: R },
    { kind: 'button', x: L - (L - noseAft) * 0.62, radius: D * 0.1, height: D * 0.12, angle: railAng, bodyRadius: R },
  ];
  for (const l of drawn) {
    const br = l.bodyRadius || R;
    let geo;
    if (l.kind === 'button') {
      const r = l.radius || D * 0.1, h = l.height || D * 0.12;
      geo = new THREE.CylinderGeometry(r * 0.8, r, h, 12).translate(X(l.x + r), br + h / 2, 0);
    } else {
      const r = l.radius || D * 0.06, len = l.length || D;
      geo = new THREE.CylinderGeometry(r, r, len, 16, 1, true);
      geo.rotateZ(-Math.PI / 2);
      geo.translate(X(l.x + len / 2), br + r, 0);
    }
    const m = add(geo, l.kind === 'button' ? lugMat : darkMat);
    m.rotation.x = turn(l.angle || 0);
    m.castShadow = false;
  }

  // Motor: retainer ring on the mount, nozzle, sooty throat.
  const mr = Math.min(R * 0.9, model.motor?.radius || R * 0.45);
  const aftX = X(Math.max(model.motor?.aftX ?? L, 0));
  const ringLen = Math.max(0.01, mr * 0.5);
  const ring = new THREE.CylinderGeometry(mr * 1.3, mr * 1.3, ringLen, 32);
  ring.rotateZ(-Math.PI / 2);
  ring.translate(aftX - ringLen / 2, 0, 0);
  add(ring, darkMat);
  const nozLen = mr * 1.3;
  const nozzle = new THREE.CylinderGeometry(mr * 0.62, mr * 0.85, nozLen, 24, 1, true);
  nozzle.rotateZ(-Math.PI / 2);
  nozzle.translate(aftX - ringLen - nozLen / 2 + mr * 0.2, 0, 0);
  add(nozzle, darkMat);
  const throat = new THREE.CircleGeometry(mr * 0.62, 24);
  throat.rotateY(-Math.PI / 2);
  const tailX = aftX - ringLen - nozLen + mr * 0.2;
  throat.translate(tailX, 0, 0);
  add(throat, sootMat);

  g.userData = { L, D, R, span, tailX, ork: model.file };
  return g;
}

function stripeTexture(a, b, n = 12) {
  const c = document.createElement('canvas');
  c.width = 512; c.height = 16;
  const x = c.getContext('2d');
  for (let i = 0; i < n; i++) {
    x.fillStyle = i % 2 ? b : a;
    x.fillRect((i * c.width) / n, 0, c.width / n + 1, c.height);
  }
  const t = new THREE.CanvasTexture(c);
  t.colorSpace = THREE.SRGBColorSpace;
  return t;
}

/** A canopy whose group origin is the riser confluence; the dome sits up +y. */
function buildChute(diam, colA, colB) {
  const g = new THREE.Group();
  const r = diam / 2;
  const lineLen = diam * 0.95;
  const canopy = new THREE.Group();
  const dome = new THREE.SphereGeometry(r, 36, 10, 0, Math.PI * 2, 0, Math.PI * 0.46);
  dome.scale(1, 0.72, 1);
  const mat = new THREE.MeshStandardMaterial({
    map: stripeTexture(colA, colB), side: THREE.DoubleSide, roughness: 0.85,
  });
  const mesh = new THREE.Mesh(dome, mat);
  mesh.castShadow = true;
  canopy.add(mesh);
  const rimY = r * Math.cos(Math.PI * 0.46) * 0.72, rimR = r * Math.sin(Math.PI * 0.46);
  canopy.position.y = lineLen - rimY;
  g.add(canopy);

  const lp = [];
  const nl = 12;
  for (let k = 0; k < nl; k++) {
    const a = (k / nl) * Math.PI * 2;
    lp.push(0, 0, 0, Math.cos(a) * rimR, lineLen, Math.sin(a) * rimR);
  }
  const lg = new THREE.BufferGeometry();
  lg.setAttribute('position', new THREE.Float32BufferAttribute(lp, 3));
  const lines = new THREE.LineSegments(lg, new THREE.LineBasicMaterial({ color: 0x333333, transparent: true, opacity: 0.7 }));
  g.add(lines);
  g.userData = { diam, lineLen, canopy, lines, extent: lineLen + r * 0.72 };
  g.visible = false;
  return g;
}

function flameMaterial(core) {
  // The core is drawn opaque-ish and over-bright so it reads as white-hot
  // against a daylight sky, where an additive glow alone washes out. The
  // plume around it is additive.
  return new THREE.ShaderMaterial({
    uniforms: { uTime: { value: 0 }, uPower: { value: 1 } },
    vertexShader: /* glsl */`
      varying float vAx; varying vec2 vUv;
      void main() {
        vAx = clamp(-position.x, 0.0, 1.0);
        vUv = uv;
        gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0);
      }`,
    fragmentShader: /* glsl */`
      uniform float uTime; uniform float uPower;
      varying float vAx; varying vec2 vUv;
      float h(vec2 p) { return fract(sin(dot(p, vec2(12.9898, 78.233))) * 43758.5453); }
      float n(vec2 p) {
        vec2 i = floor(p), f = fract(p); f = f * f * (3.0 - 2.0 * f);
        return mix(mix(h(i), h(i + vec2(1, 0)), f.x), mix(h(i + vec2(0, 1)), h(i + vec2(1, 1)), f.x), f.y);
      }
      void main() {
        float turb = n(vec2(vUv.x * 9.0, vAx * 7.0 - uTime * 38.0));
        float flick = 0.75 + 0.5 * turb;
        ${core ? `
        vec3 col = mix(vec3(2.4, 2.25, 2.0), vec3(2.2, 1.5, 0.6), smoothstep(0.1, 1.0, vAx));
        float a = (1.0 - smoothstep(0.55, 1.0, vAx)) * (0.85 + 0.15 * turb) * uPower;
        gl_FragColor = vec4(col, a);` : `
        vec3 col = mix(vec3(1.6, 1.0, 0.35), vec3(1.0, 0.28, 0.06), smoothstep(0.15, 0.9, vAx));
        float edge = 1.0 - abs(vUv.x - 0.5) * 0.0;
        float a = pow(1.0 - vAx, 1.6) * flick * uPower * edge;
        gl_FragColor = vec4(col * a, a);`}
      }`,
    transparent: true, depthWrite: false, side: THREE.DoubleSide,
    blending: core ? THREE.NormalBlending : THREE.AdditiveBlending,
  });
}

function buildFlame(R) {
  const g = new THREE.Group();
  const mk = (radius, core) => {
    const geo = new THREE.ConeGeometry(radius, 1, 28, 8, true);
    geo.translate(0, 0.5, 0);
    geo.rotateZ(Math.PI / 2);         // base at x = 0, tip at x = -1
    const m = new THREE.Mesh(geo, flameMaterial(core));
    m.renderOrder = 3;
    g.add(m);
    return m;
  };
  g.userData.outer = mk(R * 0.78, false);
  g.userData.inner = mk(R * 0.4, true);
  const c = document.createElement('canvas');
  c.width = c.height = 128;
  const x = c.getContext('2d');
  const grd = x.createRadialGradient(64, 64, 0, 64, 64, 64);
  grd.addColorStop(0, 'rgba(255,245,215,1)');
  grd.addColorStop(0.18, 'rgba(255,200,110,0.75)');
  grd.addColorStop(0.5, 'rgba(255,130,40,0.22)');
  grd.addColorStop(1, 'rgba(255,100,20,0)');
  x.fillStyle = grd; x.fillRect(0, 0, 128, 128);
  const glow = new THREE.Sprite(new THREE.SpriteMaterial({
    map: new THREE.CanvasTexture(c), blending: THREE.AdditiveBlending, depthWrite: false, transparent: true,
  }));
  glow.renderOrder = 4;
  g.add(glow);
  g.userData.glow = glow;
  g.visible = false;
  return g;
}

// ---------------------------------------------------------------------------
// smoke: emission points fixed at load, every particle a function of uTime

function buildSmoke(d, dims, S) {
  const P = [], DIR = [], TAU = [], SEED = [], KIND = [];
  const tailOff = new THREE.Vector3();
  const push = (tau, kind) => {
    sampleInto(d, tau, S);
    const nose = tailOff.set(1, 0, 0).applyQuaternion(S.quat);
    const p = S.pos.clone().addScaledVector(nose, -(dims.L / 2 + dims.D * 0.35));
    P.push(p.x, p.y, p.z);
    DIR.push(-nose.x, -nose.y, -nose.z);
    TAU.push(tau); SEED.push(Math.random() * 1000); KIND.push(kind);
  };
  const burn = d.burnout ?? d.launch + 1.5;
  for (let i = 0; i < 180; i++) push(d.launch + i * 0.0018, 2);           // pad cloud
  // Emit by distance flown, not by time, so the trail stays continuous at
  // 100 m/s and does not pile up while the rocket is still slow.
  const emit = (a, b, spacingM, minDt, maxDt, kind) => {
    for (let tau = a; tau < b;) {
      push(tau, kind);
      const v = Math.max(1, S.speed);
      tau += Math.min(maxDt, Math.max(minDt, spacingM / v));
    }
  };
  emit(d.launch, burn, 0.3, 1 / 1500, 1 / 200, 0);                          // exhaust
  const coastEnd = Math.min(d.firstChute ?? d.apogee ?? burn + 6, burn + 14);
  emit(burn, coastEnd, 0.45, 1 / 600, 1 / 25, 1);                          // delay grain

  // Camera-facing quads, not GL points: points vanish whole once their
  // centre leaves the frame and are capped in size, which is what hid the
  // plume close behind the rocket in the chase view.
  const geo = new THREE.InstancedBufferGeometry();
  geo.setAttribute('position', new THREE.Float32BufferAttribute([-1, -1, 0, 1, -1, 0, 1, 1, 0, -1, 1, 0], 3));
  geo.setIndex([0, 1, 2, 0, 2, 3]);
  geo.setAttribute('aPos', new THREE.InstancedBufferAttribute(new Float32Array(P), 3));
  geo.setAttribute('aDir', new THREE.InstancedBufferAttribute(new Float32Array(DIR), 3));
  geo.setAttribute('aTau', new THREE.InstancedBufferAttribute(new Float32Array(TAU), 1));
  geo.setAttribute('aSeed', new THREE.InstancedBufferAttribute(new Float32Array(SEED), 1));
  geo.setAttribute('aKind', new THREE.InstancedBufferAttribute(new Float32Array(KIND), 1));
  geo.instanceCount = TAU.length;
  const mat = new THREE.ShaderMaterial({
    uniforms: {
      uTime: { value: 0 }, uWind: { value: d.wind.clone() },
      uSun: { value: new THREE.Vector3(0, 1, 0) }, uGrow: { value: 1 },
    },
    vertexShader: /* glsl */`
      attribute vec3 aPos; attribute vec3 aDir; attribute float aTau; attribute float aSeed; attribute float aKind;
      uniform float uTime; uniform vec3 uWind; uniform float uGrow; uniform vec3 uSun;
      varying float vAlpha; varying float vSeed; varying float vAge; varying vec3 vSunV; varying float vKind;
      varying vec2 vC; varying float vWorldY; varying float vRad;
      float h(float s) { return fract(sin(s) * 43758.5453); }
      void main() {
        float age = uTime - aTau;
        float life = aKind < 0.5 ? 12.0 : (aKind < 1.5 ? 7.0 : 9.0);
        if (age < 0.0 || age > life) { gl_Position = vec4(2.0, 2.0, 2.0, 1.0); return; }
        vec3 rnd = vec3(h(aSeed * 12.9898), h(aSeed * 78.233), h(aSeed * 39.425)) - 0.5;
        float var = 0.7 + 0.6 * h(aSeed * 3.17);
        vec3 p = aPos;
        // Exhaust leaves the nozzle fast and stalls; it then billows and drifts.
        float k = 1.0 - exp(-age * 3.0);
        if (aKind < 0.5) p += aDir * 3.5 * k;
        else if (aKind < 1.5) p += aDir * 0.8 * k;
        float g = aKind > 1.5 ? 1.0 : uGrow;
        float spread = aKind < 0.5 ? 0.15 + 1.0 * sqrt(age) : (aKind < 1.5 ? 0.06 + 0.4 * sqrt(age) : 0.8 + 3.2 * sqrt(age));
        vec3 off = rnd * 2.0 * spread * g;
        if (aKind > 1.5) { off.y = abs(off.y) * 0.35; off.xz *= 1.6; }
        p += off + uWind * age + vec3(0.0, 0.25 * age, 0.0);
        p.y = max(p.y, 0.15);
        vec4 mv = modelViewMatrix * vec4(p, 1.0);
        float size = aKind < 0.5 ? 0.9 + 2.2 * sqrt(age) : (aKind < 1.5 ? 0.6 + 1.4 * sqrt(age) : 1.6 + 3.0 * sqrt(age));
        float rad = 0.5 * size * var * g;
        // Spin each puff so neighbours do not repeat.
        float ang = aSeed * 6.2831;
        vec2 corner = mat2(cos(ang), sin(ang), -sin(ang), cos(ang)) * position.xy;
        mv.xy += corner * rad;
        gl_Position = projectionMatrix * mv;
        vC = position.xy;
        // World height of this corner, to soften where puffs meet the ground.
        vWorldY = p.y + rad * (corner.x * viewMatrix[1][0] + corner.y * viewMatrix[1][1]);
        vRad = rad;
        float fade = 1.0 - age / life;
        float base = aKind < 0.5 ? 0.62 : (aKind < 1.5 ? 0.42 : 0.42);
        // Fade puffs that fill the lens rather than pop through them.
        float nearFade = smoothstep(0.4, 2.0, -mv.z / rad);
        vAlpha = base * fade * fade * smoothstep(0.0, 0.02, age) * nearFade;
        vSeed = aSeed; vAge = age; vKind = aKind;
        vSunV = normalize(mat3(viewMatrix) * uSun);
      }`,
    fragmentShader: /* glsl */`
      varying float vAlpha; varying float vSeed; varying float vAge; varying vec3 vSunV; varying float vKind;
      varying vec2 vC; varying float vWorldY; varying float vRad;
      void main() {
        vec2 c = vC;
        float r2 = dot(c, c);
        if (r2 > 1.0) discard;
        // Each puff is shaded as a soft sphere lit by the sun, with a cool
        // sky-lit shadow side, so the column reads as volume, not a stroke.
        vec3 n = vec3(c, sqrt(1.0 - r2));
        float lam = clamp(dot(n, vSunV) * 0.6 + 0.5, 0.0, 1.0);
        vec3 lit = vec3(1.0, 0.985, 0.96), shade = vec3(0.56, 0.6, 0.68);
        vec3 col = mix(shade, lit, lam);
        float lump = 0.8 + 0.2 * sin(c.x * 5.5 + vSeed) * sin(c.y * 6.5 - vSeed * 1.3);
        float a = (1.0 - smoothstep(0.1, 1.0, sqrt(r2))) * vAlpha * lump;
        a *= smoothstep(0.0, 0.6 * vRad, vWorldY);
        // Fresh exhaust glows from the flame.
        col = mix(vec3(1.2, 1.0, 0.8), col, clamp(smoothstep(0.0, 0.12, vAge) + step(0.5, vKind), 0.0, 1.0));
        gl_FragColor = vec4(col, a);
      }`,
    transparent: true, depthWrite: false,
  });
  const pts = new THREE.Mesh(geo, mat);
  pts.frustumCulled = false;
  pts.renderOrder = 2;          // over the trail, which it partly veils
  return pts;
}

// ---------------------------------------------------------------------------
// trail

function buildTrail(d, S) {
  // Visual positions at every nav row from launch on, with each segment's
  // colour by phase and whether either end was bridged.
  const segs = { solid: { p: [], c: [], t: [] }, dash: { p: [], c: [], t: [] } };
  const col = new THREE.Color();
  let prev = null, prevT = 0, prevB = 0;
  const start = locate(d.t, d.launch)[0];
  for (let i = start; i < d.N; i++) {
    const T = d.t[i];
    sampleInto(d, T, S);
    const p = [S.pos.x, Math.max(0.05, S.pos.y), S.pos.z];
    const b = d.bridged ? d.bridged[i] : 0;
    if (prev) {
      const ph = phaseAt(d, (T + prevT) / 2).key;
      const which = b || prevB ? segs.dash : segs.solid;
      col.setHex(b || prevB ? COLORS.bridged
        : ph === 'boost' ? COLORS.boost : ph === 'coast' ? COLORS.coast : COLORS.descent);
      which.p.push(...prev, ...p);
      which.c.push(col.r, col.g, col.b, col.r, col.g, col.b);
      which.t.push(T);
    }
    prev = p; prevT = T; prevB = b;
  }
  const make = (s, dashed) => {
    const geo = new LineSegmentsGeometry();
    if (!s.p.length) return null;
    geo.setPositions(s.p);
    geo.setColors(s.c);
    const mat = new LineMaterial({
      linewidth: 2.2, vertexColors: true, transparent: true, opacity: 0.85,
      dashed, dashSize: 6, gapSize: 5, worldUnits: false,
    });
    const line = new LineSegments2(geo, mat);
    if (dashed) line.computeLineDistances();
    line.frustumCulled = false;
    line.renderOrder = 1;
    line.userData.tEnd = Float64Array.from(s.t);
    geo.instanceCount = 0;
    return line;
  };
  const ghostGeo = new LineSegmentsGeometry();
  const all = [...segs.solid.p, ...segs.dash.p];
  ghostGeo.setPositions(all.length ? all : [0, 0, 0, 0, 0, 0]);
  const ghost = new LineSegments2(ghostGeo, new LineMaterial({
    color: COLORS.ghost, linewidth: 1.2, transparent: true, opacity: 0.22, worldUnits: false, depthWrite: false,
  }));
  ghost.frustumCulled = false;
  return { solid: make(segs.solid, false), dash: make(segs.dash, true), ghost };
}

function countUpTo(arr, T) {
  let lo = 0, hi = arr.length;
  while (lo < hi) { const m = (lo + hi) >> 1; if (arr[m] <= T) lo = m + 1; else hi = m; }
  return lo;
}

// ---------------------------------------------------------------------------
// world: sky, ground, imagery, pad, rings

function sunDirection(spec) {
  // Log filenames carry the launch time in UTC.
  const iso = spec.flight?.date;
  const lat = spec.pad?.lat, lon = spec.pad?.lon;
  let alt = 50 * DEG, az = 200 * DEG, real = false;
  if (iso && Number.isFinite(lat) && Number.isFinite(lon)) {
    const date = new Date(/[zZ]|[+-]\d\d:?\d\d$/.test(iso) ? iso : `${iso}Z`);
    if (!Number.isNaN(date.getTime())) {
      const dd = date.getTime() / 86400000 + 2440587.5 - 2451545.0;
      const g = (357.529 + 0.98560028 * dd) * DEG;
      const q = 280.459 + 0.98564736 * dd;
      const L = (q + 1.915 * Math.sin(g) + 0.02 * Math.sin(2 * g)) * DEG;
      const ecl = (23.439 - 0.00000036 * dd) * DEG;
      const ra = Math.atan2(Math.cos(ecl) * Math.sin(L), Math.cos(L));
      const dec = Math.asin(Math.sin(ecl) * Math.sin(L));
      const gmst = ((18.697374558 + 24.06570982441908 * dd) % 24 + 24) % 24;
      const H = gmst * 15 * DEG + lon * DEG - ra;
      const phi = lat * DEG;
      alt = Math.asin(Math.sin(phi) * Math.sin(dec) + Math.cos(phi) * Math.cos(dec) * Math.cos(H));
      az = Math.atan2(-Math.sin(H), Math.tan(dec) * Math.cos(phi) - Math.sin(phi) * Math.cos(H));
      real = true;
    }
  }
  const shownAlt = Math.max(alt, 12 * DEG);  // dusk launches still get a readable scene
  const v = new THREE.Vector3(Math.sin(az) * Math.cos(shownAlt), Math.sin(shownAlt), -Math.cos(az) * Math.cos(shownAlt));
  return { dir: v.normalize(), altDeg: alt / DEG, azDeg: ((az / DEG) + 360) % 360, real };
}

function buildSky(sunDir, horizon) {
  const geo = new THREE.SphereGeometry(45000, 32, 16);
  const mat = new THREE.ShaderMaterial({
    uniforms: { uSun: { value: sunDir.clone() }, uHorizon: { value: new THREE.Color(horizon) } },
    vertexShader: /* glsl */`
      varying vec3 vDir;
      void main() { vDir = normalize(position); gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0); gl_Position.z = gl_Position.w; }`,
    fragmentShader: /* glsl */`
      uniform vec3 uSun; uniform vec3 uHorizon; varying vec3 vDir;
      void main() {
        float h = max(vDir.y, 0.0);
        vec3 zenith = vec3(0.16, 0.38, 0.74);
        vec3 col = mix(uHorizon, zenith, pow(h, 0.55));
        float s = max(dot(normalize(vDir), normalize(uSun)), 0.0);
        col += vec3(1.0, 0.92, 0.75) * (pow(s, 900.0) * 6.0 + pow(s, 12.0) * 0.18);
        gl_FragColor = vec4(col, 1.0);
      }`,
    side: THREE.BackSide, depthWrite: false, fog: false,
  });
  const m = new THREE.Mesh(geo, mat);
  m.renderOrder = -10;
  m.frustumCulled = false;
  return m;
}

function grassTexture() {
  const c = document.createElement('canvas');
  c.width = c.height = 256;
  const x = c.getContext('2d');
  // Neutral speckle; the ground material's colour supplies the hue, matched
  // to the satellite imagery once it loads so the two meet without a seam.
  x.fillStyle = '#e8e8e8';
  x.fillRect(0, 0, 256, 256);
  for (let i = 0; i < 5000; i++) {
    const v = Math.random();
    x.fillStyle = v < 0.5 ? `rgba(90,90,90,${0.12 + Math.random() * 0.18})` : `rgba(255,255,255,${0.1 + Math.random() * 0.15})`;
    const s = 1 + Math.random() * 3;
    x.fillRect(Math.random() * 256, Math.random() * 256, s, s);
  }
  const t = new THREE.CanvasTexture(c);
  t.wrapS = t.wrapT = THREE.RepeatWrapping;
  t.colorSpace = THREE.SRGBColorSpace;
  return t;
}

function lonLatToPixel(lon, lat, z) {
  const s = 256 * 2 ** z;
  const sl = Math.sin(lat * DEG);
  return [((lon + 180) / 360) * s, (0.5 - Math.log((1 + sl) / (1 - sl)) / (4 * Math.PI)) * s];
}

/** A square of Esri imagery centred on the pad, as a plane in scene metres. */
function imageryLayer(pad, z, tiles, order, maxAniso, onTile) {
  const size = tiles * 256;
  const canvas = document.createElement('canvas');
  canvas.width = canvas.height = size;
  const ctx = canvas.getContext('2d');
  const tex = new THREE.CanvasTexture(canvas);
  tex.colorSpace = THREE.SRGBColorSpace;
  tex.anisotropy = maxAniso;
  const mpp = (156543.03392 * Math.cos(pad.lat * DEG)) / 2 ** z;
  const metres = size * mpp;
  const geo = new THREE.PlaneGeometry(metres, metres);
  geo.rotateX(-Math.PI / 2);
  const mat = new THREE.MeshLambertMaterial({ map: tex, transparent: true, opacity: 0, depthWrite: false });
  const mesh = new THREE.Mesh(geo, mat);
  mesh.renderOrder = order;
  mesh.receiveShadow = true;

  const [px, py] = lonLatToPixel(pad.lon, pad.lat, z);
  const ox = px - size / 2, oy = py - size / 2;
  const tx0 = Math.floor(ox / 256), ty0 = Math.floor(oy / 256);
  const tx1 = Math.floor((ox + size - 1) / 256), ty1 = Math.floor((oy + size - 1) / 256);
  const jobs = [];
  for (let ty = ty0; ty <= ty1; ty++) for (let tx = tx0; tx <= tx1; tx++) jobs.push([tx, ty]);
  let ok = 0, bad = 0, dirty = false;
  const feather = () => {
    // Fade the square's edge so layers blend instead of showing a seam.
    ctx.save();
    ctx.globalCompositeOperation = 'destination-in';
    const f = size * 0.08;
    const gx = ctx.createLinearGradient(0, 0, size, 0);
    gx.addColorStop(0, 'rgba(0,0,0,0)'); gx.addColorStop(f / size, 'rgba(0,0,0,1)');
    gx.addColorStop(1 - f / size, 'rgba(0,0,0,1)'); gx.addColorStop(1, 'rgba(0,0,0,0)');
    ctx.fillStyle = gx; ctx.fillRect(0, 0, size, size);
    const gy = ctx.createLinearGradient(0, 0, 0, size);
    gy.addColorStop(0, 'rgba(0,0,0,0)'); gy.addColorStop(f / size, 'rgba(0,0,0,1)');
    gy.addColorStop(1 - f / size, 'rgba(0,0,0,1)'); gy.addColorStop(1, 'rgba(0,0,0,0)');
    ctx.fillStyle = gy; ctx.fillRect(0, 0, size, size);
    ctx.restore();
  };
  const done = new Promise(resolve => {
    let pending = jobs.length;
    const finish = () => {
      if (--pending === 0) {
        if (ok) { feather(); tex.needsUpdate = true; }
        resolve({ ok, bad });
      }
    };
    for (const [tx, ty] of jobs) {
      const img = new Image();
      img.crossOrigin = 'anonymous';
      img.onload = () => {
        ctx.drawImage(img, tx * 256 - ox, ty * 256 - oy);
        ok++; dirty = true;
        mat.opacity = 1;
        onTile?.();
        finish();
      };
      img.onerror = () => { bad++; finish(); };
      img.src = `${ESRI}/${z}/${ty}/${tx}`;
    }
  });
  const tick = () => { if (dirty) { tex.needsUpdate = true; dirty = false; } };
  /** Average colour of the loaded tiles, away from the feathered edge. */
  const meanColor = () => {
    const n = 24, c = document.createElement('canvas');
    c.width = c.height = n;
    const x = c.getContext('2d');
    x.drawImage(canvas, size * 0.15, size * 0.15, size * 0.7, size * 0.7, 0, 0, n, n);
    const px = x.getImageData(0, 0, n, n).data;
    let r = 0, g = 0, b = 0, k = 0;
    for (let i = 0; i < px.length; i += 4) {
      if (px[i + 3] < 250) continue;
      r += px[i]; g += px[i + 1]; b += px[i + 2]; k++;
    }
    return k ? new THREE.Color().setRGB(r / k / 255, g / k / 255, b / k / 255, THREE.SRGBColorSpace) : null;
  };
  return { mesh, done, tick, metres, meanColor };
}

function textSprite(text, { size = 28, color = '#fff', bg = 'rgba(0,0,0,0.35)' } = {}) {
  const c = document.createElement('canvas');
  const x = c.getContext('2d');
  x.font = `600 ${size}px -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, sans-serif`;
  const w = Math.ceil(x.measureText(text).width) + size * 0.8;
  c.width = w; c.height = Math.ceil(size * 1.5);
  x.font = `600 ${size}px -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, sans-serif`;
  x.fillStyle = bg;
  const r = c.height / 2;
  x.beginPath(); x.roundRect(0, 0, w, c.height, r); x.fill();
  x.fillStyle = color; x.textBaseline = 'middle'; x.textAlign = 'center';
  x.fillText(text, w / 2, c.height / 2 + 1);
  const t = new THREE.CanvasTexture(c);
  t.colorSpace = THREE.SRGBColorSpace;
  const s = new THREE.Sprite(new THREE.SpriteMaterial({ map: t, depthTest: false, transparent: true, sizeAttenuation: false }));
  s.scale.set((0.045 * w) / c.height, 0.045, 1);
  s.userData.base = s.scale.clone();
  s.renderOrder = 5;
  return s;
}

function buildRings(d, units, labelDir) {
  const g = new THREE.Group();
  const U = UNITS[units];
  const reach = Math.max(80, d.maxRange * 1.3);
  const mat = new THREE.LineBasicMaterial({ color: 0xffffff, transparent: true, opacity: 0.42, depthWrite: false });
  for (const step of U.ringStep) {
    const r = step * U.ringUnit;
    if (r > reach && g.children.length >= 4) break;
    const pts = [];
    for (let k = 0; k <= 160; k++) {
      const a = (k / 160) * Math.PI * 2;
      pts.push(new THREE.Vector3(d.launchE + Math.cos(a) * r, 0.08, -d.launchN + Math.sin(a) * r));
    }
    const ring = new THREE.Line(new THREE.BufferGeometry().setFromPoints(pts), mat);
    ring.renderOrder = 1;
    g.add(ring);
    const lbl = textSprite(`${step.toLocaleString('en-US')} ${U.ringLabel}`, { size: 22 });
    lbl.position.set(d.launchE + r * labelDir.x, 0.5, -d.launchN + r * labelDir.z);
    lbl.userData.ringR = r;
    g.add(lbl);
  }
  const north = textSprite('N', { size: 26, bg: 'rgba(200,40,40,0.75)' });
  const rn = (g.children.length ? U.ringStep[Math.max(0, g.children.length / 2 - 1)] * U.ringUnit : 100);
  north.position.set(d.launchE, 0.5, -d.launchN - rn);
  g.add(north);
  return g;
}

function buildPad(d, dims, S) {
  const g = new THREE.Group();
  sampleInto(d, d.launch - 0.05, S);
  g.position.set(S.pos.x, 0, S.pos.z);      // scaled about the launch point
  const base = new THREE.Mesh(new THREE.CylinderGeometry(0.45, 0.5, 0.06, 24),
    new THREE.MeshStandardMaterial({ color: 0x8d8f91, roughness: 0.8 }));
  base.position.set(0, 0.03, 0);
  base.receiveShadow = true; base.castShadow = true;
  g.add(base);
  // Rail along the launch attitude, offset to the rocket's side.
  const railLen = Math.max(1.5, dims.L * 1.6);
  const nose = new THREE.Vector3(1, 0, 0).applyQuaternion(S.quat);
  const side = new THREE.Vector3(0, 1, 0).applyQuaternion(S.quat);
  const rail = new THREE.Mesh(new THREE.BoxGeometry(railLen, 0.02, 0.02),
    new THREE.MeshStandardMaterial({ color: 0xb8bcc2, roughness: 0.35, metalness: 0.8 }));
  rail.quaternion.copy(S.quat);
  rail.position.set(0, 0.06, 0)
    .addScaledVector(nose, railLen / 2)
    .addScaledVector(side, dims.R + 0.012);
  rail.castShadow = true;
  g.add(rail);
  return g;
}

// ---------------------------------------------------------------------------
// HUD

const HUD_ROWS = [
  ['alt', 'Altitude'], ['vz', 'Vertical speed'], ['spd', 'Speed'],
  ['acc', 'Acceleration'], ['tilt', 'Tilt from vertical'], ['roll', 'Roll rate'], ['range', 'Downrange'],
];

const CAMERAS = [
  ['chase', 'Chase', 'Follow the rocket; drag to orbit, scroll to zoom'],
  ['ground', 'Ground', 'From the flight line, tracking like a camera operator'],
  ['onboard', 'Onboard', 'Camera on the airframe, looking aft'],
  ['overview', 'Overview', 'The whole flight; drag, scroll, right-drag to pan'],
];

const SPEED_STOPS = [0.1, 0.25, 0.5, 1, 2, 4, 8];
const STEP_SIZES = [0.01, 0.1, 1];
const ICONS = {
  back: '<svg viewBox="0 0 16 16"><path d="M12 2.8v10.4c0 .6-.7 1-1.2.6L4.4 8.6a.7.7 0 0 1 0-1.2l6.4-5.2c.5-.4 1.2 0 1.2.6z"/></svg>',
  fwd: '<svg viewBox="0 0 16 16"><path d="M4 2.8v10.4c0 .6.7 1 1.2.6l6.4-5.2a.7.7 0 0 0 0-1.2L5.2 2.2C4.7 1.8 4 2.2 4 2.8z"/></svg>',
  prevEv: '<svg viewBox="0 0 16 16"><rect x="2" y="2.5" width="2" height="11" rx="1"/><path d="M14 2.8v10.4c0 .6-.7 1-1.2.6L6.4 8.6a.7.7 0 0 1 0-1.2l6.4-5.2c.5-.4 1.2 0 1.2.6z"/></svg>',
  nextEv: '<svg viewBox="0 0 16 16"><rect x="12" y="2.5" width="2" height="11" rx="1"/><path d="M2 2.8v10.4c0 .6.7 1 1.2.6l6.4-5.2a.7.7 0 0 0 0-1.2L3.2 2.2C2.7 1.8 2 2.2 2 2.8z"/></svg>',
};

function el(tag, cls, html) {
  const e = document.createElement(tag);
  if (cls) e.className = cls;
  if (html !== undefined) e.innerHTML = html;
  return e;
}

function buildHud(root, d) {
  const h = {};
  const top = el('div', 'fr-top');
  const title = el('div', 'fr-title');
  h.name = el('div', 'fr-name');
  h.sub = el('div', 'fr-sub');
  title.append(h.name, h.sub);
  const clock = el('div', 'fr-clock');
  h.clock = el('div', 'fr-t');
  h.phase = el('div', 'fr-phase');
  clock.append(h.clock, h.phase);
  top.append(title, clock);

  const tel = el('div', 'fr-tel');
  h.rows = {};
  for (const [k, label] of HUD_ROWS) {
    const r = el('div', 'fr-row');
    const v = el('span', 'fr-v');
    r.append(el('span', 'fr-k', label), v);
    tel.append(r);
    h.rows[k] = v;
  }
  h.badges = el('div', 'fr-badges');
  tel.append(h.badges);

  const cams = el('div', 'fr-cams');
  h.camBtns = {};
  for (const [k, label, tip] of CAMERAS) {
    const b = el('button', 'fr-cam', label);
    b.type = 'button'; b.title = `${tip} (${CAMERAS.findIndex(c => c[0] === k) + 1})`;
    b.dataset.cam = k;
    cams.append(b);
    h.camBtns[k] = b;
  }

  const btn = (cls, html, title) => {
    const b = el('button', cls, html);
    b.type = 'button';
    if (title) { b.title = title; b.setAttribute('aria-label', title.replace(/ \(.*\)$/, '')); }
    return b;
  };

  const bar = el('div', 'fr-bar');
  const main = el('div', 'fr-bar-main');
  h.play = el('button', 'fr-play');
  h.play.type = 'button'; h.play.title = 'Play / pause (space)';
  h.timeline = el('div', 'fr-timeline');
  h.tl = el('canvas');
  h.timeline.append(h.tl);
  h.tip = el('div', 'fr-tltip');
  h.timeline.append(h.tip);

  // Stepping, under the timeline: jump between events, or nudge by a step.
  const steps = el('div', 'fr-steps');
  h.prevEv = btn('fr-step fr-ev', '', 'Previous event (shift ←)');
  h.back = btn('fr-step', ICONS.back, 'Step back (←); hold to repeat');
  h.stepSeg = el('div', 'fr-seg');
  h.stepSeg.setAttribute('role', 'group');
  h.stepSeg.setAttribute('aria-label', 'Step size');
  h.stepBtns = STEP_SIZES.map(v => {
    const b = btn('', `${v} s`, `Step ${v} s`);
    b.dataset.step = v;
    h.stepSeg.append(b);
    return b;
  });
  h.fwd = btn('fr-step', ICONS.fwd, 'Step forward (→); hold to repeat');
  h.nextEv = btn('fr-step fr-ev', '', 'Next event (shift →)');
  steps.append(h.prevEv, h.back, h.stepSeg, h.fwd, h.nextEv);

  // Playback speed, as a vertical slider on the right.
  h.speedPanel = el('div', 'fr-speedctl');
  h.speedVal = el('div', 'fr-speed-v');
  h.speedTrack = el('div', 'fr-speed-track');
  Object.entries({
    role: 'slider', tabindex: '0', 'aria-orientation': 'vertical', 'aria-label': 'Playback speed',
    'aria-valuemin': '0.1', 'aria-valuemax': '8',
  }).forEach(([k, v]) => h.speedTrack.setAttribute(k, v));
  h.speedTrack.title = 'Playback speed: drag, or click a mark (, . keys)';
  const rail = el('div', 'fr-speed-rail');
  h.speedFill = el('div', 'fr-speed-fill');
  rail.append(h.speedFill);
  for (const v of SPEED_STOPS) {
    const t = el('div', 'fr-speed-tick', `${v}×`);
    t.dataset.v = v;
    rail.append(t);
  }
  h.speedThumb = el('div', 'fr-speed-thumb');
  rail.append(h.speedThumb);
  h.speedTrack.append(rail);
  h.auto = btn('fr-auto', 'Auto', 'Auto speed: slow for liftoff and deployments, fast through the descent (a)');
  h.speedPanel.append(el('div', 'fr-speed-k', 'Speed'), h.speedVal, h.speedTrack, h.auto);

  h.units = el('button', 'fr-btn');
  h.units.type = 'button'; h.units.title = 'Metric / imperial (u)';
  h.layersBtn = el('button', 'fr-btn', 'Layers');
  h.layersBtn.type = 'button';
  h.fs = el('button', 'fr-btn fr-fs', '⤢');
  h.fs.type = 'button'; h.fs.title = 'Full screen (f)';
  main.append(h.play, h.timeline, h.units, h.layersBtn, h.fs);
  bar.append(main, steps);

  h.layers = el('div', 'fr-layers');
  h.warn = el('div', 'fr-warn');
  h.credit = el('div', 'fr-credit');
  h.status = el('div', 'fr-status');
  root.append(top, tel, cams, h.speedPanel, bar, h.layers, h.warn, h.credit, h.status);
  return h;
}

// ---------------------------------------------------------------------------

function mount(container, spec, opts = {}) {
  if (!spec || !spec.nav || !spec.nav.t || spec.nav.t.length < 2) {
    container.textContent = (spec?.warnings || ['Nothing to replay.']).join(' ');
    return { destroy() {} };
  }
  const d = prepare(spec);
  const S = newState();
  // Drawn on demand: while paused, a frame is drawn only after something
  // changes, so a report scrolled to the replay does not keep the GPU busy.
  let invalid = 2;
  const invalidate = () => { invalid = Math.max(invalid, 2); };
  let units = opts.units || 'metric';
  let dims = rocketDims(spec, opts);
  // The rocket's own OpenRocket design when one came with the flight; the
  // generic model otherwise, or when the viewer asks for it.
  const orkModel = orkModelOf(spec);
  let useOrk = !!orkModel && opts.rocketModel !== 'generic';

  const root = el('div', 'fr-root');
  container.append(root);
  const renderer = new THREE.WebGLRenderer({ antialias: true, powerPreference: 'high-performance' });
  renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
  renderer.outputColorSpace = THREE.SRGBColorSpace;
  renderer.toneMapping = THREE.ACESFilmicToneMapping;
  renderer.toneMappingExposure = 1.0;
  renderer.shadowMap.enabled = true;
  renderer.shadowMap.type = THREE.PCFSoftShadowMap;
  root.append(renderer.domElement);
  renderer.domElement.className = 'fr-canvas';
  renderer.domElement.tabIndex = 0;

  const scene = new THREE.Scene();
  const HORIZON = 0xc8d8e8;
  // Haze thickens with distance, so the far ground melts into the sky.
  scene.fog = new THREE.FogExp2(HORIZON, 0.00009);
  const sun = sunDirection(spec);
  scene.add(buildSky(sun.dir, HORIZON));
  scene.add(new THREE.HemisphereLight(0xcfe2ff, 0x5d6a45, 1.1));
  const sunLight = new THREE.DirectionalLight(0xfff3e0, 2.6);
  sunLight.castShadow = true;
  sunLight.shadow.mapSize.set(2048, 2048);
  sunLight.shadow.bias = -0.0004;
  sunLight.shadow.normalBias = 0.02;
  scene.add(sunLight, sunLight.target);
  // Always in the scene, dark when the motor is out: adding and removing a
  // light recompiles every lit material, a visible hitch at liftoff.
  const motorLight = new THREE.PointLight(0xffa04a, 0, 60, 2);
  scene.add(motorLight);

  const grass = grassTexture();
  grass.repeat.set(60000 / 18, 60000 / 18);
  grass.anisotropy = renderer.capabilities.getMaxAnisotropy();
  const groundGeo = new THREE.PlaneGeometry(60000, 60000);
  groundGeo.rotateX(-Math.PI / 2);
  const ground = new THREE.Mesh(groundGeo, new THREE.MeshLambertMaterial({
    map: grass, depthWrite: false, color: new THREE.Color().setRGB(0.47, 0.57, 0.33, THREE.SRGBColorSpace),
  }));
  ground.renderOrder = -5;
  ground.receiveShadow = true;
  scene.add(ground);

  const layers = {
    trail: true, ghost: true, gnss: false, imagery: true, rings: true, smoke: true, trueScale: false,
  };

  // Imagery: a wide square at z14 and a detailed one at z17 over the field.
  const imagery = [];
  const status = msg => {
    hud.status.textContent = msg || ''; hud.status.style.display = msg ? '' : 'none';
    hud.status.dataset.sticky = msg ? '1' : '';
  };
  const startImagery = () => {
    if (!spec.pad || imagery.length) return;
    const aniso = renderer.capabilities.getMaxAnisotropy();
    const far = imageryLayer(spec.pad, 14, 8, -4, aniso, invalidate);
    const near = imageryLayer(spec.pad, 17, 8, -3, aniso, invalidate);
    imagery.push(far, near);
    for (const l of imagery) { l.mesh.visible = layers.imagery; scene.add(l.mesh); }
    far.done.then(r => {
      const c = r.ok && far.meanColor();
      if (c) { ground.material.color.copy(c).multiplyScalar(1.08); invalidate(); }
    });
    status('Loading imagery…');
    Promise.all(imagery.map(l => l.done)).then(r => {
      const ok = r.reduce((a, x) => a + x.ok, 0), bad = r.reduce((a, x) => a + x.bad, 0);
      if (!ok) { status('Satellite imagery unavailable (offline?) — plain ground shown.'); setTimeout(() => status(''), 6000); }
      else status(bad ? `Imagery partly loaded (${bad} tiles missing).` : '');
      hud.credit.textContent = ok ? ESRI_CREDIT : '';
      if (bad && ok) setTimeout(() => status(''), 5000);
    });
  };

  let rings = null;
  const rebuildRings = () => {
    if (rings) { scene.remove(rings); rings.traverse(o => { o.geometry?.dispose(); o.material?.map?.dispose(); o.material?.dispose(); }); }
    // Labels uprange and away from the flight line, clear of the pad.
    rings = buildRings(d, units, down.clone().negate().addScaledVector(perp, -0.6).normalize());
    rings.visible = layers.rings;
    scene.add(rings);
  };

  // Vehicle
  let rocket, flame, pad, smoke;
  const chutes = [];
  const cord = new THREE.Line(new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(), new THREE.Vector3()]),
    new THREE.LineBasicMaterial({ color: 0xf2f2f2 }));
  cord.frustumCulled = false;
  scene.add(cord);
  const buildVehicle = () => {
    setRestHeight(d, dims, S);
    for (const o of [rocket, pad]) if (o) scene.remove(o);
    for (const c of chutes) scene.remove(c.group);
    chutes.length = 0;
    rocket = useOrk ? buildOrkRocket(orkModel, dims) : buildRocket(dims);
    flame = buildFlame(dims.R ?? dims.D / 2);
    flame.position.x = rocket.userData.tailX;
    rocket.add(flame);
    scene.add(rocket);
    pad = buildPad(d, { ...dims, R: dims.D / 2 }, S);
    scene.add(pad);
    const many = d.chutes.length > 1;
    d.chutes.forEach((c, i) => {
      const isDrogue = c.chute === 'drogue';
      // Canopy sizes from the design when it lists parachutes: the largest is
      // the main, the smallest the drogue (one parachute: it is the main).
      const ps = (orkModel?.parachutes || []).map(p => p.diameter).filter(x => x > 0.1).sort((a, b) => a - b);
      const diam = isDrogue
        ? (ps.length > 1 ? ps[0] : Math.min(0.9, Math.max(0.3, dims.L * 0.4)))
        : (ps.length ? ps[ps.length - 1] : Math.min(3.0, Math.max(0.6, dims.L * 1.25)));
      const g = isDrogue ? buildChute(diam, '#ff8c1a', '#202226') : buildChute(diam, '#e23b2e', '#f3efe6');
      scene.add(g);
      chutes.push({ group: g, t: c.t, drogue: isDrogue, idx: i, many });
    });
  };
  buildVehicle();

  const trail = buildTrail(d, S);
  for (const k of ['solid', 'dash', 'ghost']) if (trail[k]) scene.add(trail[k]);

  smoke = buildSmoke(d, dims, S);
  smoke.material.uniforms.uSun.value.copy(sun.dir);
  scene.add(smoke);

  let gnssPts = null;
  if (d.gT) {
    const p = [];
    for (let i = 0; i < d.gT.length; i++) p.push(d.gE[i], Math.max(0.1, visualU(d, d.gT[i], d.gU[i])), -d.gN[i]);
    const geo = new THREE.BufferGeometry();
    geo.setAttribute('position', new THREE.Float32BufferAttribute(p, 3));
    gnssPts = new THREE.Points(geo, new THREE.PointsMaterial({ color: COLORS.gnss, size: 5, sizeAttenuation: false }));
    gnssPts.frustumCulled = false;
    gnssPts.visible = layers.gnss;
    scene.add(gnssPts);
  }

  // ---- cameras -----------------------------------------------------------
  const camera = new THREE.PerspectiveCamera(50, 1, 0.1, 50000);
  const controls = new OrbitControls(camera, renderer.domElement);
  controls.enableDamping = true;
  controls.enabled = false;
  controls.enableZoom = false;   // until the viewer is engaged (see below)
  controls.addEventListener('change', invalidate);

  // The flight's main horizontal direction, and the side of it with the sun
  // at the viewer's back.
  sampleInto(d, d.apogee ?? d.launch + 5, S);
  const down = new THREE.Vector3(S.e - d.launchE, 0, -(S.n - d.launchN));
  if (d.landed !== null && down.length() < 5) {
    sampleInto(d, d.landed, S);
    down.set(S.e - d.launchE, 0, -(S.n - d.launchN));
  }
  if (down.length() < 1) down.set(1, 0, 0);
  down.normalize();
  const perp = new THREE.Vector3(-down.z, 0, down.x);
  if (perp.dot(new THREE.Vector3(sun.dir.x, 0, sun.dir.z)) < 0) perp.negate();
  const padPos = new THREE.Vector3(d.launchE, 0, -d.launchN);
  const spectator = padPos.clone()
    .addScaledVector(perp, Math.min(320, Math.max(70, d.maxU * 0.45)))
    .addScaledVector(down, -Math.min(80, Math.max(15, d.maxU * 0.08)));
  spectator.y = 1.7;

  const chase = { az: Math.atan2(perp.x, perp.z), el: 10 * DEG, zoom: 1, target: new THREE.Vector3() };
  let camMode = opts.camera || 'chase';
  let groundFov = 30;
  let autoZoom = true;

  const overviewFit = () => {
    const box = new THREE.Box3();
    for (let i = 0; i < d.N; i += 4) {
      box.expandByPoint(new THREE.Vector3(d.e[i], Math.max(0, visualU(d, d.t[i], d.u[i])), -d.n[i]));
    }
    box.expandByPoint(padPos);
    const c = box.getCenter(new THREE.Vector3());
    const r = Math.max(40, box.getSize(new THREE.Vector3()).length() * 0.5);
    controls.target.copy(c);
    camera.position.copy(c).addScaledVector(perp, r * 2.35).addScaledVector(down, -r * 0.55);
    camera.position.y = c.y + r * 0.6;
    camera.fov = 45;
  };

  const setCamera = mode => {
    camMode = mode;
    controls.enabled = mode === 'overview';
    camera.near = mode === 'onboard' ? 0.02 : mode === 'chase' ? 0.05 : 0.5;
    if (mode === 'overview') overviewFit();
    if (mode !== 'ground') camera.fov = mode === 'onboard' ? 100 : mode === 'overview' ? 45 : 50;
    camera.updateProjectionMatrix();
    for (const [k, b] of Object.entries(hud.camBtns)) b.classList.toggle('on', k === mode);
    root.dataset.cam = mode;
    trail.ghost.visible = layers.ghost && mode === 'overview';
    dirtyHud = true;
    invalidate();
  };

  // Pointer drag / wheel for the chase camera.
  let drag = null;
  const onDown = ev => {
    if (camMode !== 'chase') return;
    drag = { x: ev.clientX, y: ev.clientY };
    renderer.domElement.setPointerCapture(ev.pointerId);
  };
  const onMove = ev => {
    if (!drag) return;
    chase.az -= (ev.clientX - drag.x) * 0.006;
    chase.el = Math.max(-80 * DEG, Math.min(85 * DEG, chase.el + (ev.clientY - drag.y) * 0.005));
    drag = { x: ev.clientX, y: ev.clientY };
    invalidate();
  };
  const onUp = () => { drag = null; };
  let wheelHintAt = 0;
  const onWheel = ev => {
    if (camMode !== 'chase' && camMode !== 'overview') return;
    // On a report page the wheel scrolls the page until the viewer has been
    // clicked; zooming every replay the pointer passes over would trap it.
    if (!engaged && !document.fullscreenElement) {
      const now = performance.now();
      if (now - wheelHintAt > 4000) { wheelHintAt = now; flashStatus('Click the replay first to zoom with the scroll wheel'); }
      return;
    }
    if (camMode !== 'chase') return;
    ev.preventDefault();
    chase.zoom = Math.max(0.25, Math.min(60, chase.zoom * Math.exp(ev.deltaY * 0.0012)));
    invalidate();
  };
  renderer.domElement.addEventListener('pointerdown', onDown);
  renderer.domElement.addEventListener('pointermove', onMove);
  renderer.domElement.addEventListener('pointerup', onUp);
  renderer.domElement.addEventListener('wheel', onWheel, { passive: false });

  // ---- HUD ---------------------------------------------------------------
  const hud = buildHud(root, d);

  // Keys and the scroll wheel belong to the viewer only once the user has
  // clicked into it (or tabbed to it), and go back to the page when they click
  // or tab anywhere else. Space and the arrows otherwise scroll the report.
  let engaged = false;
  const setEngaged = on => {
    if (on === engaged) return;
    engaged = on;
    root.classList.toggle('fr-engaged', on);
    controls.enableZoom = on;
  };
  const onDocDown = ev => { if (!root.contains(ev.target)) setEngaged(false); };
  document.addEventListener('pointerdown', onDocDown, true);
  root.addEventListener('pointerdown', () => setEngaged(true), true);
  root.addEventListener('focusin', () => setEngaged(true));
  root.addEventListener('focusout', ev => { if (ev.relatedTarget && !root.contains(ev.relatedTarget)) setEngaged(false); });
  let statusTimer = 0;
  const flashStatus = msg => {
    if (hud.status.dataset.sticky) return;
    hud.status.textContent = msg; hud.status.style.display = '';
    clearTimeout(statusTimer);
    statusTimer = setTimeout(() => { if (!hud.status.dataset.sticky) hud.status.style.display = 'none'; }, 2200);
  };
  hud.name.textContent = spec.flight?.label || spec.flight?.rocket || spec.flight?.file || 'Flight';
  const dt = spec.flight?.date ? new Date(`${spec.flight.date}Z`) : null;
  hud.sub.textContent = [
    dt && !Number.isNaN(dt.getTime()) ? dt.toLocaleString(undefined, { dateStyle: 'medium', timeStyle: 'short' }) : null,
    spec.flight?.file,
  ].filter(Boolean).join(' · ');
  if (spec.warnings?.length && opts.showWarnings !== false) {
    hud.warn.innerHTML = '';
    const b = el('button', 'fr-x', '×');
    b.type = 'button'; b.title = 'Dismiss';
    b.onclick = () => { hud.warn.style.display = 'none'; };
    hud.warn.append(b);
    for (const w of spec.warnings) hud.warn.append(el('p', null, w));
  } else hud.warn.style.display = 'none';
  status('');

  // Layers popover
  const layerDefs = [
    ['trail', 'Flight trail'], ['ghost', 'Full path in overview'], ['gnss', 'Raw GNSS fixes', !d.gT],
    ['imagery', 'Satellite imagery', !spec.pad], ['rings', 'Range rings'], ['smoke', 'Smoke'],
    ['trueScale', 'True-scale rocket (no enlarging)'],
  ];
  for (const [k, label, disabled] of layerDefs) {
    const lab = el('label', 'fr-chk');
    const cb = el('input');
    cb.type = 'checkbox'; cb.checked = layers[k]; cb.disabled = !!disabled;
    cb.onchange = () => { layers[k] = cb.checked; applyLayers(); };
    lab.append(cb, document.createTextNode(` ${label}`));
    hud.layers.append(lab);
  }
  const dimRow = el('div', 'fr-dims');
  const mkNum = (label, val, step, on) => {
    const l = el('label', null, `${label} `);
    const i = el('input');
    i.type = 'number'; i.step = step; i.value = val; i.min = step;
    i.onchange = () => { const v = Number(i.value); if (v > 0) on(v); };
    l.append(i);
    return l;
  };
  const sizeInputs = [
    mkNum('Length m', dims.L.toFixed(2), '0.05', v => { dims = { ...dims, L: v }; rebuildVehicle(); }),
    mkNum('Dia mm', Math.round(dims.D * 1000), '1', v => { dims = { ...dims, D: v / 1000 }; rebuildVehicle(); }),
  ];
  dimRow.append(...sizeInputs);
  const colorSel = el('select');
  for (const [name, c] of Object.entries(ACCENTS)) {
    const o = el('option', null, name);
    o.value = String(c);
    if (c === dims.accent) o.selected = true;
    colorSel.append(o);
  }
  colorSel.onchange = () => { dims = { ...dims, accent: Number(colorSel.value) }; rebuildVehicle(); };
  const cl = el('label', null, 'Colour ');
  cl.append(colorSel);
  dimRow.append(cl);
  const modelSep = el('div', 'fr-sep');
  hud.layers.append(modelSep);
  const showModelChoice = () => {
    modelSep.textContent = useOrk
      ? `Rocket from ${orkModel.file} · ${fmt(orkModel.length, 2)} m × ${Math.round(orkModel.diameter * 1000)} mm`
      : orkModel ? 'Generic rocket' : 'Rocket (the log does not know its size)';
    if (useOrk && orkModel.warnings?.length) modelSep.title = orkModel.warnings.join('\n');
    else modelSep.removeAttribute('title');
    for (const l of sizeInputs) l.style.display = useOrk ? 'none' : '';
  };
  if (orkModel) {
    const lab = el('label', 'fr-chk');
    const cb = el('input');
    cb.type = 'checkbox'; cb.checked = !useOrk;
    cb.onchange = () => { useOrk = !cb.checked; showModelChoice(); rebuildVehicle(); };
    lab.append(cb, document.createTextNode(' Generic model instead'));
    hud.layers.append(lab);
  }
  hud.layers.append(dimRow);
  showModelChoice();

  const rebuildVehicle = () => {
    scene.remove(smoke);
    smoke.geometry.dispose();
    buildVehicle();
    smoke = buildSmoke(d, dims, S);
    smoke.material.uniforms.uSun.value.copy(sun.dir);
    scene.add(smoke);
    applyLayers();
  };

  const applyLayers = () => {
    for (const k of ['solid', 'dash']) if (trail[k]) trail[k].visible = layers.trail;
    trail.ghost.visible = layers.ghost && camMode === 'overview';
    if (gnssPts) gnssPts.visible = layers.gnss;
    if (layers.imagery) startImagery();
    for (const l of imagery) l.mesh.visible = layers.imagery;
    hud.credit.style.display = layers.imagery ? '' : 'none';
    if (rings) rings.visible = layers.rings;
    smoke.visible = layers.smoke;
    dirtyHud = true;
    invalidate();
  };

  hud.layersBtn.onclick = () => hud.layers.classList.toggle('open');

  // ---- timeline ----------------------------------------------------------
  const [w0, w1] = d.window;
  const tl = { w: 0, h: 0, base: null, labels: [] };
  const tToX = T => ((T - w0) / (w1 - w0)) * tl.w;
  const xToT = x => w0 + (x / tl.w) * (w1 - w0);
  const drawTimelineBase = () => {
    const c = hud.tl, r = hud.timeline.getBoundingClientRect();
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    tl.w = r.width; tl.h = r.height;
    if (!tl.w || !tl.h) return;
    c.width = Math.round(tl.w * dpr); c.height = Math.round(tl.h * dpr);
    const base = document.createElement('canvas');
    base.width = c.width; base.height = c.height;
    const x = base.getContext('2d');
    x.scale(dpr, dpr);
    const H = tl.h, top = 16, bot = H - 3;
    const yOf = u => bot - (Math.max(0, u) / Math.max(1, d.maxU)) * (bot - top - 2);
    // phase bands
    const band = (a, b, col) => {
      if (a === null || b === null) return;
      x.fillStyle = col;
      x.fillRect(tToX(a), top, Math.max(1, tToX(b) - tToX(a)), bot - top);
    };
    band(d.launch, d.burnout ?? d.launch + 1.5, 'rgba(255,107,26,0.35)');
    if (d.firstChute !== null) band(d.firstChute, d.landed ?? w1, 'rgba(120,190,255,0.12)');
    for (const b of spec.bridged || []) {
      x.fillStyle = 'rgba(200,200,200,0.12)';
      x.fillRect(tToX(b.from), top, tToX(b.to) - tToX(b.from), bot - top);
    }
    // altitude profile
    x.beginPath();
    x.moveTo(0, bot);
    for (let i = 0; i < d.N; i++) x.lineTo(tToX(d.t[i]), yOf(visualU(d, d.t[i], d.u[i])));
    x.lineTo(tl.w, bot);
    x.closePath();
    const grd = x.createLinearGradient(0, top, 0, bot);
    grd.addColorStop(0, 'rgba(255,255,255,0.32)'); grd.addColorStop(1, 'rgba(255,255,255,0.06)');
    x.fillStyle = grd; x.fill();
    x.beginPath();
    for (let i = 0; i < d.N; i++) {
      const X = tToX(d.t[i]), Y = yOf(visualU(d, d.t[i], d.u[i]));
      if (i) x.lineTo(X, Y); else x.moveTo(X, Y);
    }
    x.strokeStyle = 'rgba(255,255,255,0.75)'; x.lineWidth = 1.2; x.stroke();
    // events, labels staggered when they crowd
    x.font = '600 10px -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, sans-serif';
    x.textBaseline = 'top';
    tl.labels = [];
    // Row 0 above the plot; a crowded label drops to row 1, inside it.
    const lastRight = [-1e9, -1e9];
    for (const e of d.events) {
      const X = tToX(e.t);
      x.strokeStyle = 'rgba(255,255,255,0.55)'; x.lineWidth = 1;
      x.beginPath(); x.moveTo(X + 0.5, top); x.lineTo(X + 0.5, bot); x.stroke();
      const text = e.label.replace(/ \(pyro \d\)/, '');
      const tw = x.measureText(text).width;
      const want = Math.min(Math.max(1, X - tw / 2), tl.w - tw - 1);
      // Centred on its tick if a row has room there; else nudged right of the
      // row's last label while it still sits near its tick; else left off
      // (the tick stays, and the step buttons still name it).
      let row = -1, lx = want;
      for (const r of [0, 1]) if (want > lastRight[r] + 4) { row = r; break; }
      if (row < 0) {
        for (const r of [0, 1]) {
          const nx = lastRight[r] + 6;
          if (nx <= X + 6 && nx + tw <= tl.w - 1) { row = r; lx = nx; break; }
        }
      }
      if (row < 0) continue;
      const yy = row === 0 ? 1 : top + 3;
      x.fillStyle = row === 0 ? 'rgba(255,255,255,0.92)' : 'rgba(255,255,255,0.78)';
      x.fillText(text, lx, yy);
      lastRight[row] = lx + tw;
      tl.labels.push({ x0: lx - 3, x1: lx + tw + 3, y0: yy - 2, y1: yy + 13, t: e.t, label: e.label });
    }
    tl.base = base;
  };
  const drawTimeline = T => {
    if (!tl.base) return;
    const c = hud.tl, x = c.getContext('2d');
    const dpr = c.width / tl.w;
    x.setTransform(1, 0, 0, 1, 0, 0);
    x.clearRect(0, 0, c.width, c.height);
    x.drawImage(tl.base, 0, 0);
    x.setTransform(dpr, 0, 0, dpr, 0, 0);
    const X = tToX(T);
    x.fillStyle = 'rgba(255,255,255,0.08)';
    x.fillRect(0, 14, X, tl.h - 14);
    x.fillStyle = '#fff';
    x.fillRect(X - 1, 12, 2, tl.h - 12);
    x.beginPath(); x.arc(X, 12, 4, 0, Math.PI * 2); x.fill();
  };

  let scrub = null;
  const tlPointer = ev => {
    const r = hud.timeline.getBoundingClientRect();
    return { x: ev.clientX - r.left, y: ev.clientY - r.top };
  };
  hud.timeline.addEventListener('pointerdown', ev => {
    const p = tlPointer(ev);
    const hit = tl.labels.find(l => p.x >= l.x0 && p.x <= l.x1 && p.y >= l.y0 && p.y <= l.y1);
    if (hit) { seek(Math.max(w0, hit.t - (hit.t === d.launch ? 1.5 : 1.0))); return; }
    scrub = { wasPlaying: playing };
    playing = false;
    hud.timeline.setPointerCapture(ev.pointerId);
    seek(xToT(p.x));
  });
  hud.timeline.addEventListener('pointermove', ev => {
    const p = tlPointer(ev);
    if (scrub) seek(xToT(p.x));
    const hit = tl.labels.find(l => p.x >= l.x0 && p.x <= l.x1 && p.y >= l.y0 && p.y <= l.y1);
    const T = xToT(p.x);
    hud.tip.textContent = hit ? `${hit.label} · T+${(hit.t - d.launch).toFixed(2)} s — click to jump`
      : `T${T >= d.launch ? '+' : '−'}${Math.abs(T - d.launch).toFixed(1)} s`;
    hud.tip.style.left = `${Math.min(Math.max(p.x, 60), tl.w - 60)}px`;
    hud.tip.style.display = 'block';
    hud.timeline.style.cursor = hit ? 'pointer' : 'ew-resize';
  });
  hud.timeline.addEventListener('pointerleave', () => { hud.tip.style.display = 'none'; });
  const endScrub = () => { if (scrub) { playing = scrub.wasPlaying; scrub = null; updatePlay(); } };
  hud.timeline.addEventListener('pointerup', endScrub);
  hud.timeline.addEventListener('pointercancel', endScrub);

  // ---- playback ----------------------------------------------------------
  let simT = opts.start ?? Math.max(w0, d.launch - 3);
  let playing = false;
  let speed = 'auto';
  let dirtyHud = true;
  let jump = true;          // snap smoothed things (camera fov) on seeks

  const rateNow = () => (speed === 'auto' ? autoRate(d, simT) : Number(speed));
  const updatePlay = () => {
    hud.play.innerHTML = playing
      ? '<svg viewBox="0 0 16 16"><rect x="3" y="2" width="3.5" height="12" rx="1"/><rect x="9.5" y="2" width="3.5" height="12" rx="1"/></svg>'
      : '<svg viewBox="0 0 16 16"><path d="M4 2.2v11.6c0 .6.7 1 1.2.6l9-5.8a.7.7 0 0 0 0-1.2l-9-5.8C4.7 1.2 4 1.6 4 2.2z"/></svg>';
  };
  const play = () => { if (simT >= w1 - 0.01) seek(Math.max(w0, d.launch - 3)); playing = true; updatePlay(); };
  const pause = () => { playing = false; updatePlay(); invalidate(); };
  const seek = T => {
    simT = Math.min(w1, Math.max(w0, T)); jump = true; dirtyHud = true; invalidate();
    // Draw now rather than at the next animation frame, which a hidden or
    // throttled page may not get for a while.
    if (rocket) renderNow();
  };
  hud.play.onclick = () => (playing ? pause() : play());

  // Speed slider: log scale from 0.1× (bottom) to 8× (top), snapping to the
  // marked stops. In Auto the thumb rides along with the automatic rate.
  const L0 = Math.log(SPEED_STOPS[0]), L1 = Math.log(SPEED_STOPS[SPEED_STOPS.length - 1]);
  const rateToPos = r => (Math.log(Math.min(8, Math.max(0.1, r))) - L0) / (L1 - L0);
  const posToRate = p => {
    const snap = SPEED_STOPS.find(v => Math.abs(rateToPos(v) - p) < 0.04);
    return snap ?? Number(Math.exp(L0 + Math.min(1, Math.max(0, p)) * (L1 - L0)).toPrecision(2));
  };
  for (const t of hud.speedTrack.querySelectorAll('.fr-speed-tick')) t.style.bottom = `${rateToPos(Number(t.dataset.v)) * 100}%`;
  let shownRate = NaN, shownAuto = null;
  const drawSpeed = () => {
    const r = rateNow(), isAuto = speed === 'auto';
    if (r === shownRate && isAuto === shownAuto) return;
    shownRate = r; shownAuto = isAuto;
    const p = `${rateToPos(r) * 100}%`;
    hud.speedThumb.style.bottom = p;
    hud.speedFill.style.height = p;
    hud.speedVal.textContent = fmtRate(r);
    hud.speedPanel.classList.toggle('auto', isAuto);
    hud.auto.classList.toggle('on', isAuto);
    hud.auto.setAttribute('aria-pressed', String(isAuto));
    hud.speedTrack.setAttribute('aria-valuenow', String(r));
    hud.speedTrack.setAttribute('aria-valuetext', isAuto ? `Auto, now ${fmtRate(r)}` : fmtRate(r));
  };
  const setSpeed = v => { speed = v; drawSpeed(); };
  const nudgeSpeed = dir => {
    const r = rateNow();
    const next = dir > 0 ? SPEED_STOPS.find(v => v > r * 1.001) : [...SPEED_STOPS].reverse().find(v => v < r * 0.999);
    setSpeed(String(next ?? (dir > 0 ? 8 : 0.1)));
  };
  let speedDrag = false;
  const speedFromY = y => {
    const r = hud.speedTrack.querySelector('.fr-speed-rail').getBoundingClientRect();
    setSpeed(String(posToRate(1 - (y - r.top) / r.height)));
  };
  hud.speedTrack.addEventListener('pointerdown', ev => {
    speedDrag = true;
    hud.speedTrack.setPointerCapture(ev.pointerId);
    speedFromY(ev.clientY);
  });
  hud.speedTrack.addEventListener('pointermove', ev => { if (speedDrag) speedFromY(ev.clientY); });
  for (const e of ['pointerup', 'pointercancel']) hud.speedTrack.addEventListener(e, () => { speedDrag = false; });
  hud.speedTrack.addEventListener('keydown', ev => {
    const k = ev.key;
    if (k === 'ArrowUp' || k === 'ArrowRight') nudgeSpeed(1);
    else if (k === 'ArrowDown' || k === 'ArrowLeft') nudgeSpeed(-1);
    else if (k === 'Home') setSpeed('0.1');
    else if (k === 'End') setSpeed('8');
    else return;
    ev.preventDefault(); ev.stopPropagation();
  });
  hud.auto.onclick = () => setSpeed(speed === 'auto' ? String(SPEED_STOPS.reduce((a, v) => (Math.abs(Math.log(v / rateNow())) < Math.abs(Math.log(a / rateNow())) ? v : a))) : 'auto');

  // Stepping. Any step pauses: it is for looking closely.
  let stepSize = 0.1;
  const drawStepSize = () => {
    for (const b of hud.stepBtns) {
      const on = Number(b.dataset.step) === stepSize;
      b.classList.toggle('on', on);
      b.setAttribute('aria-pressed', String(on));
    }
  };
  for (const b of hud.stepBtns) b.onclick = () => { stepSize = Number(b.dataset.step); drawStepSize(); };
  drawStepSize();
  const stepBy = dir => { pause(); seek(simT + dir * stepSize); };
  const events = d.events.filter(e => Number.isFinite(e.t)).sort((a, b) => a.t - b.t);
  const shortLabel = e => e.label.replace(/ \(pyro \d\)/, '');
  const prevEvent = () => [...events].reverse().find(e => e.t < simT - 0.005);
  const nextEvent = () => events.find(e => e.t > simT + 0.005);
  const goEvent = e => { if (e) { pause(); seek(e.t); } };
  let shownEv = '';
  const drawEventBtns = () => {
    const p = prevEvent(), n = nextEvent();
    const key = `${p?.t}|${n?.t}`;
    if (key === shownEv) return;
    shownEv = key;
    hud.prevEv.innerHTML = `${ICONS.prevEv}<span>${p ? shortLabel(p) : 'Start'}</span>`;
    hud.nextEv.innerHTML = `<span>${n ? shortLabel(n) : 'End'}</span>${ICONS.nextEv}`;
    hud.prevEv.disabled = !p; hud.nextEv.disabled = !n;
    hud.prevEv.title = p ? `Back to ${shortLabel(p)} (shift ←)` : 'No earlier event';
    hud.nextEv.title = n ? `On to ${shortLabel(n)} (shift →)` : 'No later event';
  };
  hud.prevEv.onclick = () => goEvent(prevEvent());
  hud.nextEv.onclick = () => goEvent(nextEvent());
  // Hold a step button to keep stepping.
  const holdTimers = [];
  const hold = (b, fn) => {
    let t1 = 0, t2 = 0;
    const stop = () => { clearTimeout(t1); clearInterval(t2); };
    b.addEventListener('pointerdown', ev => {
      if (ev.button) return;
      fn();
      t1 = setTimeout(() => { t2 = setInterval(fn, 70); holdTimers.push(t2); }, 380);
      holdTimers.push(t1);
    });
    for (const e of ['pointerup', 'pointerleave', 'pointercancel']) b.addEventListener(e, stop);
    // Keyboard activation (pointer presses are handled above).
    b.addEventListener('click', ev => { if (ev.detail === 0) fn(); });
  };
  hold(hud.back, () => stepBy(-1));
  hold(hud.fwd, () => stepBy(1));
  // Clicking a control should not take keyboard focus from the viewer, so
  // space still plays and pauses afterwards.
  root.addEventListener('mousedown', ev => { if (ev.target.closest('button, .fr-speed-track')) ev.preventDefault(); });
  const setUnits = u => {
    units = u;
    hud.units.textContent = units === 'metric' ? 'm' : 'ft';
    rebuildRings();
    dirtyHud = true;
    invalidate();
  };
  hud.units.onclick = () => setUnits(units === 'metric' ? 'imperial' : 'metric');
  if (opts.unitsToggle === false) hud.units.style.display = 'none';
  hud.fs.onclick = () => {
    if (document.fullscreenElement) { document.exitFullscreen(); return; }
    // The browser can say no: a frame that was not given allowfullscreen
    // refuses the request, and an iPhone has no full screen for anything but
    // video. Say so, because a button that does nothing reads as a broken replay.
    const refused = () => flashStatus('Full screen is not available here');
    if (root.requestFullscreen) root.requestFullscreen()?.catch(refused);
    else refused();
  };
  for (const [k, b] of Object.entries(hud.camBtns)) b.onclick = () => setCamera(k);

  const onKey = ev => {
    if (!engaged && !root.contains(document.activeElement) && !document.fullscreenElement) return;
    if (ev.metaKey || ev.ctrlKey || ev.altKey) return;
    if (ev.target.closest && ev.target.closest('input, select, textarea')) return;
    const k = ev.key;
    // A focused button (reached with Tab) keeps space and Enter for itself.
    if ((k === ' ' || k === 'Enter') && ev.target.closest?.('button')) return;
    if (k === ' ') { ev.preventDefault(); playing ? pause() : play(); }
    else if (k === 'ArrowRight') { ev.preventDefault(); if (ev.shiftKey) goEvent(nextEvent()); else stepBy(1); }
    else if (k === 'ArrowLeft') { ev.preventDefault(); if (ev.shiftKey) goEvent(prevEvent()); else stepBy(-1); }
    else if (k === 'Home') seek(w0);
    else if (k === 'End') seek(w1);
    else if (k >= '1' && k <= '4') setCamera(CAMERAS[Number(k) - 1][0]);
    else if (k === 'u' && opts.unitsToggle !== false) hud.units.onclick();
    else if (k === 'f') hud.fs.onclick();
    else if (k === ',' || k === '.') nudgeSpeed(k === '.' ? 1 : -1);
    else if (k === 'a') setSpeed('auto');
  };
  window.addEventListener('keydown', onKey);

  // ---- per-frame update --------------------------------------------------
  const tmp = new THREE.Vector3(), tmp2 = new THREE.Vector3(), tmp3 = new THREE.Vector3();
  const nose = new THREE.Vector3();
  const nozzleWorld = new THREE.Vector3();
  let visScale = 1;
  const camQuatMount = new THREE.Quaternion().setFromRotationMatrix(
    new THREE.Matrix4().makeBasis(new THREE.Vector3(0, 0, -1), new THREE.Vector3(0, 1, 0), new THREE.Vector3(1, 0, 0)))
    .multiply(new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(1, 0, 0), 4 * DEG));
  const chuteTop = new THREE.Vector3();
  let chuteExtent = 0;

  function updateChutes(T) {
    const vAir = tmp.copy(S.vel).sub(d.wind);
    const dir = tmp2.copy(vAir).multiplyScalar(-1);
    if (dir.length() < 1.5) dir.copy(UP); else dir.normalize();
    dir.y = Math.max(dir.y, -0.3);
    dir.normalize();
    const L = dims.L * visScale;
    const cordLen = Math.max(1.2, dims.L * 1.6) * visScale;
    const attach = tmp3.copy(S.pos);
    chuteExtent = 0;
    chuteTop.copy(S.pos);
    let anyVisible = false;
    const mainOpen = chutes.some(c => !c.drogue && T >= c.t);
    for (const c of chutes) {
      const g = c.group;
      const age = T - c.t;
      if (age < 0) { g.visible = false; continue; }
      g.visible = true; anyVisible = true;
      const ext = smoothstep(0, 0.35, age);
      const inflate = age < 0.3 ? 0.12 : Math.min(1.08, 0.12 + 0.96 * (1 - Math.pow(1 - Math.min(1, (age - 0.3) / 0.55), 3)));
      let cdir = dir;
      let dist = cordLen;
      if (c.drogue && mainOpen) {
        // Once the main is out the drogue rides off to one side.
        cdir = new THREE.Vector3().copy(dir).applyAxisAngle(perp, 0.55).normalize();
        dist = cordLen * 0.7;
      }
      g.position.copy(attach).addScaledVector(cdir, dist * (0.25 + 0.75 * ext));
      g.quaternion.setFromUnitVectors(UP, cdir);
      const s = visScale;
      const canopy = g.userData.canopy;
      canopy.scale.set(inflate, Math.pow(inflate, 0.7), inflate);
      g.scale.setScalar(s);
      // After touchdown the canopy settles onto the grass downwind.
      if (d.landed !== null && T > d.landed) {
        const k = smoothstep(d.landed + 0.2, d.landed + 2.2, T);
        const wd = d.wind.lengthSq() > 0.01 ? tmp.copy(d.wind).setY(0).normalize() : tmp.set(1, 0, 0);
        const rest = new THREE.Vector3().copy(S.pos).addScaledVector(wd, dist + g.userData.lineLen * s * 0.6);
        rest.y = 0.05;
        g.position.lerp(rest, k);
        g.quaternion.slerp(new THREE.Quaternion().setFromUnitVectors(UP, wd), k);
        canopy.scale.y *= 1 - 0.9 * k;
      }
      const top = new THREE.Vector3(0, g.userData.extent, 0).applyQuaternion(g.quaternion).multiplyScalar(s).add(g.position);
      if (!c.drogue || !mainOpen) chuteTop.copy(top);
      chuteExtent = Math.max(chuteExtent, top.distanceTo(S.pos));
    }
    cord.visible = anyVisible;
    if (anyVisible) {
      const pts = cord.geometry.attributes.position;
      const g = (chutes.find(c => !c.drogue && c.group.visible) || chutes.find(c => c.group.visible)).group;
      pts.setXYZ(0, attach.x, attach.y, attach.z);
      pts.setXYZ(1, g.position.x, g.position.y, g.position.z);
      pts.needsUpdate = true;
    }
    return L;
  }

  function updateCamera(T, dtReal) {
    const H = renderer.domElement.clientHeight || 1;
    const chuteOut = chutes.some(c => T >= c.t);
    if (camMode === 'chase') {
      // Far enough back that an open canopy above the rocket stays in frame
      // with the rocket itself centred.
      const base = Math.max(4, dims.L * 5.5) + (chuteOut ? Math.max(0, chuteExtent / Math.max(visScale, 1)) * 2.4 : 0);
      const dist = base * chase.zoom;
      // Locked to the rocket, with no smoothing: any lag at 100 m/s carries
      // it out of a frame only a few metres across.
      chase.target.copy(S.pos);
      chase.target.y = Math.max(chase.target.y, reachDown(dims, S.noseUp) * visScale + 0.04);
      // Near the ground, keep the camera above the grass.
      const el = Math.max(chase.el, Math.asin(Math.max(-1, Math.min(1, (0.6 - chase.target.y) / dist))));
      camera.position.set(
        chase.target.x + dist * Math.cos(el) * Math.sin(chase.az),
        chase.target.y + dist * Math.sin(el),
        chase.target.z + dist * Math.cos(el) * Math.cos(chase.az));
      camera.up.copy(UP);
      camera.lookAt(chase.target);
    } else if (camMode === 'ground') {
      camera.position.copy(spectator);
      camera.up.copy(UP);
      const look = tmp.copy(S.pos);
      if (chuteOut) look.lerp(chuteTop, 0.4);
      camera.lookAt(look);
      const dist = camera.position.distanceTo(look);
      let fov = 50;
      if (autoZoom) {
        // Tight on the pad, opening out as the rocket climbs away.
        const open = smoothstep(d.launch, d.launch + 1.2, T);
        // On the pad, the rocket fills about a third of the frame.
        const frame = Math.max(Math.max(3, dims.L * 3.2) + (10 + 0.2 * dist) * open, chuteExtent * 3.2);
        fov = Math.min(55, Math.max(0.9, (2 * Math.atan(frame / 2 / dist)) / DEG));
      }
      groundFov = jump ? fov : groundFov + (fov - groundFov) * (1 - Math.exp(-dtReal * 2.5));
      if (Math.abs(fov - groundFov) > 0.02) invalidate();   // still easing
      if (Math.abs(camera.fov - groundFov) > 0.01) { camera.fov = groundFov; camera.updateProjectionMatrix(); }
    } else if (camMode === 'onboard') {
      const m = new THREE.Vector3(dims.L * 0.18, dims.D / 2 + 0.03, 0).applyQuaternion(S.quat);
      camera.position.copy(S.pos).add(m);
      camera.quaternion.copy(S.quat).multiply(camQuatMount);
    } else {
      controls.update();
    }
    camera.updateMatrixWorld();
    // Enlarge the rocket (and the pad, by its own distance) when either
    // would be a speck, unless true scale is on.
    const enlarge = p => {
      if (camMode === 'onboard' || layers.trueScale) return 1;
      const dist = camera.position.distanceTo(p);
      const px = (dims.L / (2 * dist * Math.tan((camera.fov * DEG) / 2))) * H;
      return Math.min(400, Math.max(1, 30 / Math.max(px, 1e-6)));
    };
    visScale = enlarge(S.pos);
    pad.scale.setScalar(enlarge(pad.position));
    // Screen-sized labels still grow with a telephoto lens; undo that.
    const k = Math.tan((camera.fov * DEG) / 2) / Math.tan(25 * DEG);
    if (rings) {
      const pxPerM = H / (2 * Math.tan((camera.fov * DEG) / 2));
      for (const o of rings.children) {
        if (!o.isSprite) continue;
        o.scale.copy(o.userData.base).multiplyScalar(k);
        // A ring too small on screen to label legibly goes unlabelled.
        if (o.userData.ringR) o.visible = (o.userData.ringR * pxPerM) / camera.position.distanceTo(padPos) > 70;
      }
    }
  }

  function update(T, dtReal) {
    sampleInto(d, T, S);
    // Canopies first (at last frame's scale) so the camera frames where they
    // are now, then the camera, which sets this frame's scale, then the
    // canopies again at that scale.
    const lift = () => { S.pos.y = Math.max(S.pos.y, reachDown(dims, S.noseUp) * visScale + 0.04); };
    lift();
    updateChutes(T);
    updateCamera(T, dtReal);
    lift();   // rest on the ground rather than sink into it

    rocket.position.copy(S.pos);
    rocket.quaternion.copy(S.quat);
    rocket.scale.setScalar(visScale);

    // Motor. Power follows the axial accelerometer, so a regressive or
    // progressive burn shows in the plume.
    const burnEnd = d.burnout ?? d.launch + 1.5;
    const burning = T >= d.launch && T < burnEnd;
    flame.visible = burning;
    nose.set(1, 0, 0).applyQuaternion(S.quat);
    nozzleWorld.copy(S.pos).addScaledVector(nose, (rocket.userData.tailX - dims.D * 0.6) * visScale);
    let power = 0;
    if (burning) {
      const ax = Number.isFinite(S.axial) ? S.axial : d.axialPeak;
      power = Math.max(0.35, Math.min(1.2, ax / d.axialPeak)) * smoothstep(d.launch, d.launch + 0.04, T)
        * (1 - smoothstep(burnEnd - 0.1, burnEnd, T) * 0.75);
      const now = performance.now() / 1000;
      const jitter = 1 + 0.07 * Math.sin(now * 97) + 0.05 * Math.sin(now * 151 + 1.3);
      const len = dims.D * (8 + 11 * power) * jitter;
      flame.userData.outer.scale.set(len, 1 + 0.15 * power, 1 + 0.15 * power);
      flame.userData.inner.scale.set(dims.D * (2.2 + 2.8 * power), 1, 1);
      for (const m of [flame.userData.outer, flame.userData.inner]) {
        m.material.uniforms.uTime.value = now;
        m.material.uniforms.uPower.value = Math.min(1, power + 0.25);
      }
      // A flash at ignition, then a steady glow.
      const flash = 1 + 1.2 * (1 - smoothstep(d.launch, d.launch + 0.25, T));
      flame.userData.glow.scale.setScalar(dims.D * (6 + 6 * power) * flash);
    }
    motorLight.position.copy(nozzleWorld);
    motorLight.intensity = 40 * power * (1 + 1.5 * (1 - smoothstep(d.launch, d.launch + 0.3, T))) * visScale * visScale;
    motorLight.distance = 60 * visScale;

    updateChutes(T);
    // Smoke and trail are functions of T.
    const H = renderer.domElement.clientHeight || 1;
    smoke.material.uniforms.uTime.value = T;
    // Puffs grow with an enlarged rocket so the plume keeps its proportions.
    smoke.material.uniforms.uGrow.value = Math.pow(Math.min(4, Math.max(1, visScale)), 0.8);
    for (const k of ['solid', 'dash']) {
      const line = trail[k];
      if (line) line.geometry.instanceCount = countUpTo(line.userData.tEnd, T);
    }
    if (gnssPts) gnssPts.geometry.setDrawRange(0, countUpTo(d.gT, T));

    // Shadow camera rides with the rocket so its shadow lands on the field.
    const span = Math.max(3, (dims.L * 1.5 + chuteExtent) * visScale);
    const sc = sunLight.shadow.camera;
    sunLight.position.copy(S.pos).addScaledVector(sun.dir, 60);
    sunLight.target.position.copy(S.pos);
    sunLight.target.updateMatrixWorld();
    sc.left = sc.bottom = -span; sc.right = sc.top = span;
    sc.near = 1; sc.far = 80 + S.pos.y / Math.max(0.15, sun.dir.y);
    sc.updateProjectionMatrix();

    for (const l of imagery) l.tick();
    jump = false;
  }

  let hudLast = 0;
  function updateHud(T, now) {
    if (!dirtyHud && now - hudLast < 80) return;
    hudLast = now; dirtyHud = false;
    const U = UNITS[units];
    const rel = T - d.launch;
    hud.clock.textContent = `T${rel >= 0 ? '+' : '−'}${Math.abs(rel).toFixed(2)} s`;
    const ph = phaseAt(d, T);
    hud.phase.textContent = ph.label;
    hud.phase.dataset.phase = ph.key;
    // The report's altitude: barometric above the pad, charge pulses removed;
    // the flown track where the barometer has nothing.
    let alt = S.u - d.launchU, altFromTrack = !d.altT;
    if (d.altT) {
      const [i, f] = locate(d.altT, T);
      alt = d.altM[i] + (d.altM[i + 1] - d.altM[i]) * f;
      altFromTrack = !!(d.altSrc && d.altSrc[f < 0.5 ? i : i + 1]);
    }
    hud.rows.alt.textContent = U.len(alt);
    hud.rows.alt.title = altFromTrack ? 'From the flight track: no barometer reading here'
      : 'Barometric, above the pad, as in the flight report';
    hud.rows.vz.textContent = U.vz(S.vu);
    hud.rows.spd.textContent = U.spd(S.speed);
    hud.rows.acc.textContent = Number.isFinite(S.accel) ? `${fmt(S.accel, 1)} G` : '—';
    hud.rows.tilt.textContent = `${fmt(S.tilt, 0)}°`;
    hud.rows.roll.textContent = `${fmt(S.roll, 0)}°/s`;
    hud.rows.range.textContent = U.len(S.range);
    const badges = [];
    if (d.altT && altFromTrack && T > d.launch) badges.push('<span class="fr-badge" title="The barometer logged nothing here, so altitude is the flight track\'s">altitude: track</span>');
    if (S.bridged) badges.push('<span class="fr-badge warn" title="The nav filter drifted here; position follows GNSS and the barometer, or a straight line where neither logged">position bridged</span>');
    if (visScale > 1.5) badges.push(`<span class="fr-badge" title="Drawn larger so it stays visible; turn on true scale in Layers">rocket ×${visScale < 10 ? visScale.toFixed(1) : Math.round(visScale)}</span>`);
    hud.badges.innerHTML = badges.join('');
    drawSpeed();
    drawEventBtns();
    hud.units.textContent = units === 'metric' ? 'm' : 'ft';
  }
  const fmtRate = r => (r >= 1 ? `${r.toFixed(r < 10 && r % 1 ? 1 : 0)}×` : `${r.toFixed(2).replace(/0$/, '')}×`);

  // ---- loop --------------------------------------------------------------
  let raf = 0, last = performance.now(), visible = true, frames = 0;
  const resize = () => {
    const w = root.clientWidth, h = root.clientHeight;
    if (!w || !h) return;
    renderer.setSize(w, h, false);
    camera.aspect = w / h;
    camera.updateProjectionMatrix();
    const res = new THREE.Vector2(w * renderer.getPixelRatio(), h * renderer.getPixelRatio());
    for (const k of ['solid', 'dash', 'ghost']) if (trail[k]) trail[k].material.resolution.copy(res);
    drawTimelineBase();
    dirtyHud = true;
    invalidate();
  };
  const ro = new ResizeObserver(resize);
  ro.observe(root);
  ro.observe(hud.timeline);
  const io = new IntersectionObserver(es => { visible = es.some(e => e.isIntersecting); if (visible) invalidate(); });
  io.observe(root);

  function renderNow() {
    update(simT, 0);
    renderer.render(scene, camera);
    updateHud(simT, performance.now());
    drawTimeline(simT);
  }

  const frame = now => {
    raf = requestAnimationFrame(frame);
    const dtReal = Math.min(0.1, (now - last) / 1000);
    last = now;
    if (!visible || document.hidden) return;
    if (playing) {
      simT += dtReal * rateNow();
      if (simT >= w1) { simT = w1; playing = false; updatePlay(); }
    } else if (invalid <= 0) {
      return;
    }
    if (invalid > 0) invalid--;
    frames++;
    update(simT, dtReal);
    renderer.render(scene, camera);
    updateHud(simT, now);
    drawTimeline(simT);
  };

  rebuildRings();
  applyLayers();
  setCamera(camMode);
  updatePlay();
  setUnits(units);
  resize();
  raf = requestAnimationFrame(frame);
  if (opts.autoplay) play();

  return {
    play, pause, seek,
    get time() { return simT; },
    setCamera, setUnits,
    get _debug() { return { THREE, scene, camera, renderer, smoke, trail, d, S, chutes, rocket, chase, frames, engaged, useOrk, dims }; },
    destroy() {
      cancelAnimationFrame(raf);
      for (const t of holdTimers) { clearTimeout(t); clearInterval(t); }
      ro.disconnect(); io.disconnect();
      window.removeEventListener('keydown', onKey);
      document.removeEventListener('pointerdown', onDocDown, true);
      clearTimeout(statusTimer);
      controls.dispose();
      renderer.dispose();
      scene.traverse(o => { o.geometry?.dispose?.(); if (o.material) { o.material.map?.dispose?.(); o.material.dispose?.(); } });
      root.remove();
    },
  };
}

globalThis.FlightReplay = { mount };
})();
