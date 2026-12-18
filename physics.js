// TEKNOFEST 6-DOF Şerit Teorisi Uçuş Fiziği Motoru v2.0 PRO
// Desteklenenler: 11 mimari (QuadPlane VTOL dahil), 3 kademeli Flap, canlı LiPo güç/voltaj,
// termik yükseliciler, tam manuel CG/batarya kaydırma, L1/TECS Tam Otonom AUTO & RTL otopilot,
// ve aerodinamik polar eğri hesaplayıcı.
// Eksenler (gövde): +X ileri, +Y yukarı, +Z sağ kanat. Dünya: +Y yukarı.

import { AIRCRAFT_CATALOG } from './catalog.js';

export const RHO = 1.225, G = 9.81, DEG = Math.PI / 180;

/* ---------------- KANAT İSTASYONU (t ∈ [0..1] kök -> uç) ---------------- */
export function wingStation(t, spec) {
  const w = spec.wing;
  const z = w.halfSpan * t;
  const type = spec.wingType;
  let sLE, chord, y, twist;

  if (type === 'blended') {
    if (t < 0.16) {
      const u = t / 0.16;
      const e = u * u * (3 - 2 * u);
      sLE = w.rootS + 0.08 * e;
      chord = w.rootC + (w.midC - w.rootC) * e;
      y = w.rootY + 0.008 * e;
      twist = w.incRoot;
    } else {
      const u = (t - 0.16) / 0.84;
      sLE = w.rootS + 0.08 + 0.035 * u + (w.sweepTip - 0.035) * Math.pow(u, 2.35);
      chord = w.midC + (w.tipC - w.midC) * Math.pow(u, 1.35);
      y = w.rootY + 0.008 + Math.tan(w.dihedral) * (w.halfSpan * 0.84) * Math.pow(u, 1.12);
      twist = w.incRoot + w.washout * Math.pow(u, 1.4);
    }
  } else if (type === 'polyhedral') {
    const breakT = 0.48;
    const yBreak = w.rootY + Math.tan(w.dihedral) * (w.halfSpan * breakT);
    if (t <= breakT) {
      const u = t / breakT;
      sLE = w.rootS + 0.015 * u;
      chord = w.rootC + (w.midC - w.rootC) * u;
      y = w.rootY + Math.tan(w.dihedral) * z;
      twist = w.incRoot;
    } else {
      const u = (t - breakT) / (1 - breakT);
      sLE = w.rootS + 0.015 + w.sweepTip * u;
      chord = w.midC + (w.tipC - w.midC) * u;
      y = yBreak + Math.tan(w.outerDihedral) * (z - w.halfSpan * breakT);
      twist = w.incRoot + w.washout * u;
    }
  } else if (type === 'gull') {
    const breakT = 0.28;
    const zBreak = w.halfSpan * breakT;
    const yBreak = w.rootY + Math.tan(w.dihedral) * zBreak;
    if (t <= breakT) {
      const u = t / breakT;
      sLE = w.rootS + 0.01 * u;
      chord = w.rootC + (w.midC - w.rootC) * u;
      y = w.rootY + Math.tan(w.dihedral) * z;
      twist = w.incRoot;
    } else {
      const u = (t - breakT) / (1 - breakT);
      sLE = w.rootS + 0.01 + w.sweepTip * u;
      chord = w.midC + (w.tipC - w.midC) * u;
      y = yBreak + Math.tan(w.outerDihedral) * (z - zBreak);
      twist = w.incRoot + w.washout * u;
    }
  } else if (type === 'flying-wing') {
    if (t < 0.22) {
      const u = t / 0.22;
      const e = u * u * (3 - 2 * u);
      sLE = w.rootS + 0.08 * e;
      chord = w.rootC + (w.midC - w.rootC) * e;
      y = w.rootY;
      twist = w.incRoot;
    } else {
      const u = (t - 0.22) / 0.78;
      sLE = w.rootS + 0.08 + (w.sweepTip - 0.08) * u;
      chord = w.midC + (w.tipC - w.midC) * u;
      y = w.rootY + Math.tan(w.dihedral) * (z - w.halfSpan * 0.22);
      twist = w.incRoot + w.washout * Math.pow(u, 1.15);
    }
  } else {
    sLE = w.rootS + w.sweepTip * t;
    chord = t < 0.4
      ? w.rootC + (w.midC - w.rootC) * (t / 0.4)
      : w.midC + (w.tipC - w.midC) * ((t - 0.4) / 0.6);
    y = w.rootY + Math.tan(w.dihedral) * z;
    twist = w.incRoot + w.washout * Math.pow(t, 1.3);
  }
  return { sLE, chord, y, z, twist };
}

/* ---------------- VEKTÖR & QUATERNION ---------------- */
const add = (a, b) => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
const mul = (a, k) => [a[0] * k, a[1] * k, a[2] * k];
const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
const len = (a) => Math.hypot(a[0], a[1], a[2]);
const norm = (a) => { const l = len(a) || 1; return [a[0] / l, a[1] / l, a[2] / l]; };
const clamp = (x, lo, hi) => Math.max(lo, Math.min(hi, x));
const wrap = (a) => Math.atan2(Math.sin(a), Math.cos(a));
export const V3 = { add, sub, mul, dot, cross, len, norm };

export function qRot(q, v) {
  const [w, x, y, z] = q;
  const ix = w * v[0] + y * v[2] - z * v[1], iy = w * v[1] + z * v[0] - x * v[2];
  const iz = w * v[2] + x * v[1] - y * v[0], iw = -x * v[0] - y * v[1] - z * v[2];
  return [
    ix * w + iw * -x + iy * -z - iz * -y,
    iy * w + iw * -y + iz * -x - ix * -z,
    iz * w + iw * -z + ix * -y - iy * -x,
  ];
}
export const qInvRot = (q, v) => qRot([q[0], -q[1], -q[2], -q[3]], v);
function qMul(a, b) {
  return [
    a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
    a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
    a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
    a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0],
  ];
}
export function qFromEuler(yaw, pitch, roll) {
  const qy = [Math.cos(yaw / 2), 0, Math.sin(yaw / 2), 0];
  const qp = [Math.cos(pitch / 2), 0, 0, Math.sin(pitch / 2)];
  const qr = [Math.cos(roll / 2), Math.sin(roll / 2), 0, 0];
  return qMul(qMul(qy, qp), qr);
}
export function euler(q) {
  const f = qRot(q, [1, 0, 0]), up = qRot(q, [0, 1, 0]), rt = qRot(q, [0, 0, 1]);
  return {
    pitch: Math.asin(clamp(f[1], -1, 1)),
    roll: Math.atan2(-rt[1], up[1]),
    heading: Math.atan2(-f[2], f[0]),
  };
}

/* ---------------- ŞERİT OLUŞTURUCU (TÜM 11 TİP + FLAP) ---------------- */
export function buildStrips(spec) {
  const out = [];
  const w = spec.wing;
  const isBWB = spec.tailType === 'tailless';
  const hasFlaps = spec.hasFlaps !== false && !isBWB;

  // Profil parametrelerinden (NACA m,p,t) gerçekçi a0, clmax, cd0 güncellemesi
  const foil = w.foil || [0.022, 0.40, 0.11];
  const camber = foil[0];
  const thick = foil[2];
  const a0Eff = isBWB ? w.a0 : -camber * 92 * DEG;
  const clmaxEff = clamp((isBWB ? 1.08 : 1.16) + camber * 10.5 + (thick - 0.10) * 1.1, 0.95, 1.68);
  const cd0Eff = clamp(0.0062 + thick * 0.024 + camber * 0.04, 0.007, 0.016);

  // Önce toplam alan ve gerçek AR hesapla (parametrik editörde doğru güncelleme için)
  let rawArea = 0;
  for (let i = 0; i < w.n; i++) {
    const p0 = wingStation(i / w.n, spec), p1 = wingStation((i + 1) / w.n, spec), pm = wingStation((i + 0.5) / w.n, spec);
    rawArea += 2 * pm.chord * Math.hypot(p1.y - p0.y, p1.z - p0.z);
  }
  const arEff = Math.max(4.5, (w.halfSpan * 2) ** 2 / Math.max(0.08, rawArea));
  // Sonlu kanat taşıma eğimi (Helmbold düzeltmesi)
  const aEff = (2 * Math.PI * arEff) / (2 + Math.sqrt(4 + arEff * arEff));

  // 1) Ana kanat şeritleri
  for (const side of [1, -1]) {
    for (let i = 0; i < w.n; i++) {
      const t0 = i / w.n, t1 = (i + 1) / w.n, tm = (i + 0.5) / w.n;
      const p0 = wingStation(t0, spec), p1 = wingStation(t1, spec), pm = wingStation(tm, spec);
      const dy = p1.y - p0.y, dz = p1.z - p0.z;
      const dL = Math.hypot(dy, dz);
      const n = side > 0 ? [0, dz / dL, -dy / dL] : [0, dz / dL, dy / dL];
      const c = pm.chord;
      out.push({
        kind: 'wing', side, tm, s: pm.sLE + 0.25 * c, sLE: pm.sLE, y: pm.y, z: side * pm.z,
        c, A: c * dL, n, t: [1, 0, 0],
        a: aEff, inc: pm.twist, a0: a0Eff, cd0: cd0Eff, ar: arEff, e: w.e ?? 0.92, as: clmaxEff / aEff,
        kp: isBWB && tm > 0.34 ? -1.0 : 0,
        kr: tm > (isBWB ? 0.34 : 0.44) ? -side : 0,
        kf: hasFlaps && tm >= 0.12 && tm <= 0.44 ? 1 : 0,
        ky: 0, down: false,
      });
    }
  }

  // 2) Winglet / Uç dikey kuyruk şeritleri
  const wl = spec.winglet;
  if (wl && wl.h > 0.01) {
    const tip = wingStation(1.0, spec);
    for (const side of [1, -1]) {
      out.push({
        kind: 'winglet', side,
        s: tip.sLE + 0.30 * wl.c, y: tip.y + wl.h * 0.48, z: side * tip.z,
        c: wl.c, A: wl.c * wl.h, n: [0, 0, 1], t: [1, 0, 0],
        a: wl.a, inc: 0, a0: 0, cd0: wl.cd0, ar: 2.5, e: 0.85, as: 0.28,
        kp: 0, kr: 0, kf: 0, ky: wl.hasRudder ? -1 : 0, down: false,
      });
    }
  }

  // 3) Kuyruk / Kanard şeritleri
  const tl = spec.tail;
  if (tl) {
    const tt = spec.tailType;
    if (tt === 'vtail' || tt === 'inv-vtail') {
      const cd = Math.cos(tl.dihedral), sd = Math.sin(tl.dihedral);
      const sgn = Math.sign(tl.dihedral) || 1;
      for (const side of [1, -1]) {
        const n = side > 0 ? [0, cd, -sd] : [0, cd, sd];
        const dL = tl.halfSpan / tl.n;
        for (let i = 0; i < tl.n; i++) {
          const tm = (i + 0.5) / tl.n;
          const c = tl.rootC + (tl.tipC - tl.rootC) * tm;
          const sLE = tl.rootS + (tl.tipS - tl.rootS) * tm;
          const y = tl.rootY + tl.halfSpan * sd * tm;
          const z = side * tl.halfSpan * cd * tm;
          out.push({
            kind: 'tail', side, tm, s: sLE + 0.25 * c, sLE, y, z, c, A: c * dL, n, t: [1, 0, 0],
            a: tl.a, inc: tl.inc, a0: 0, cd0: 0.0085, ar: tl.ar, e: 0.88, as: 0.24,
            kp: -1, kr: 0, kf: 0, ky: side * sgn, down: true,
          });
        }
      }
    } else if (tt === 'canard') {
      for (const side of [1, -1]) {
        const dL = tl.halfSpan / tl.n;
        for (let i = 0; i < tl.n; i++) {
          const tm = (i + 0.5) / tl.n;
          const c = tl.rootC + (tl.tipC - tl.rootC) * tm;
          const sLE = tl.rootS + (tl.tipS - tl.rootS) * tm;
          out.push({
            kind: 'tail', side, tm, s: sLE + 0.25 * c, sLE, y: tl.rootY, z: side * tl.halfSpan * tm,
            c, A: c * dL, n: [0, 1, 0], t: [1, 0, 0],
            a: tl.a, inc: tl.inc, a0: -0.02, cd0: 0.0085, ar: tl.ar, e: 0.90, as: 0.21,
            kp: 1.0, kr: 0, kf: 0, ky: 0, down: false,
          });
        }
      }
    } else {
      for (const side of [1, -1]) {
        const dL = tl.halfSpan / tl.n;
        for (let i = 0; i < tl.n; i++) {
          const tm = (i + 0.5) / tl.n;
          const c = tl.rootC + (tl.tipC - tl.rootC) * tm;
          const sLE = tl.rootS + (tl.tipS - tl.rootS) * tm;
          out.push({
            kind: 'tail', side, tm, s: sLE + 0.25 * c, sLE, y: tl.rootY, z: side * tl.halfSpan * tm,
            c, A: c * dL, n: [0, 1, 0], t: [1, 0, 0],
            a: tl.a, inc: tl.inc, a0: 0, cd0: 0.0085, ar: tl.ar, e: 0.88, as: 0.25,
            kp: -1, kr: 0, kf: 0, ky: 0, down: tt !== 'ttail' && tt !== 'utail',
          });
        }
      }
      const twinFin = (tt === 'htail' || tt === 'utail');
      const finZList = twinFin ? [tl.halfSpan, -tl.halfSpan] : [0];
      const finAreaScale = twinFin ? 0.68 : 1.0;
      for (const fz of finZList) {
        const finYBase = tt === 'htail' ? tl.rootY - tl.finH * 0.42 : (spec.fus.yTail || 0.02);
        out.push({
          kind: 'fin', side: Math.sign(fz) || 1,
          s: tl.finS + 0.28 * tl.finC, y: finYBase + tl.finH * 0.5, z: fz,
          c: tl.finC, A: tl.finC * tl.finH * finAreaScale, n: [0, 0, 1], t: [1, 0, 0],
          a: 3.4, inc: 0, a0: 0, cd0: 0.009, ar: 2.3, e: 0.85, as: 0.28,
          kp: 0, kr: 0, kf: 0, ky: -1, down: false,
        });
      }
    }
  }
  return { strips: out, arEff };
}

/* ---------------- KÜTLE / CG / ATALET ---------------- */
export function massProps(battS, spec, strips, hasPayload = true) {
  const pts = [];
  for (const p of spec.parts) {
    if (p.payload && !hasPayload) continue;
    const mass = p.payload ? (spec.payload?.m ?? p.m) : p.m;
    if (mass <= 0) continue;
    if (p.dist) {
      const matchKind = p.dist === 'tail' ? ['tail', 'fin'] : [p.dist];
      const ss = strips.filter(x => matchKind.includes(x.kind));
      const At = ss.reduce((a, x) => a + x.A, 0) || 1;
      if (ss.length > 0) {
        ss.forEach(x => pts.push({
          m: mass * x.A / At,
          s: x.sLE !== undefined ? x.sLE + 0.40 * x.c : x.s + 0.12 * x.c,
          y: x.y, z: x.z,
        }));
      } else {
        pts.push({ m: mass, s: spec.wing.rootS + 0.1, y: 0, z: 0 });
      }
    } else {
      pts.push({ m: mass, s: p.batt ? battS : p.s, y: p.y ?? 0, z: 0 });
    }
  }
  const M = pts.reduce((a, p) => a + p.m, 0);
  const cgS = pts.reduce((a, p) => a + p.m * p.s, 0) / M;
  const cgY = pts.reduce((a, p) => a + p.m * p.y, 0) / M;
  let Ixx = 0, Iyy = 0, Izz = 0;
  for (const p of pts) {
    const x = cgS - p.s, y = p.y - cgY, z = p.z;
    Ixx += p.m * (y * y + z * z);
    Iyy += p.m * (x * x + z * z);
    Izz += p.m * (x * x + y * y);
  }
  return { M, cgS, cgY, I: [Ixx * 1.12 + 0.003, Iyy * 1.12 + 0.005, Izz * 1.12 + 0.003] };
}

/* ---------------- AERODİNAMİK (FLAP + YER ETKİSİ + TERS SAPMA) ---------------- */
export function aeroForces(model, vb, wb, ctrl, alt = 50) {
  const { strips, spec } = model;
  let F = [0, 0, 0], T = [0, 0, 0];
  let clW = 0, aW = 0, maxStall = 0;
  let totalLift = 0, totalDrag = 0;
  const stripLoads = [];

  const bSpan = spec.wing.halfSpan * 2;
  const hOverB = Math.max(0.08, alt / bSpan);
  const geFactor = alt < bSpan ? (16 * hOverB) ** 2 / (1 + (16 * hOverB) ** 2) : 1.0;

  const maxDefl = 22 * DEG;
  const tau = spec.tailType === 'tailless' ? 0.45 : 0.52;
  const flapAmt = clamp(ctrl.flap || 0, 0, 1);
  const order = model.order;
  let eps = 0;

  for (let k = 0; k < order.length; k++) {
    const st = strips[order[k]];
    if (k === model.nWing) eps = 0.62 * 2 * (aW > 0 ? clW / aW : 0) / (Math.PI * model.arEff);
    const r = st.r;
    const v = add(vb, cross(wb, r));
    const vt = dot(v, st.t), vn = dot(v, st.n);
    const V2 = vt * vt + vn * vn;
    if (V2 < 1e-4) { stripLoads.push({ st, L: 0, D: 0, sig: 0 }); continue; }
    const V = Math.sqrt(V2);
    const mix = clamp(ctrl.pitch * st.kp + ctrl.roll * st.kr + ctrl.yaw * st.ky, -1.15, 1.15);
    const delta = maxDefl * mix;
    const flp = st.kf ? flapAmt : 0;
    const asEff = Math.max(0.14, st.as - flp * 0.022);
    const ae = wrap(Math.atan2(-vn, vt) + st.inc - (st.down ? eps : 0) - st.a0 + tau * delta);
    const sig = 1 / (1 + Math.exp(-(Math.abs(ae) - asEff) / 0.032));
    const CL = (1 - sig) * (st.a * ae + flp * 0.82) + sig * (1.08 + flp * 0.34) * Math.sin(2 * ae);
    const kInd = (st.kind === 'wing' ? geFactor : 1.0) / (Math.PI * (st.e ?? 0.9) * st.ar);
    const aileronDrag = st.kr !== 0 ? Math.max(0, delta * 0.038) : 0;
    const flapDrag = flp > 0 ? (0.016 * flp + 0.052 * flp * flp) : 0;
    const CD = st.cd0 + (1 - sig) * CL * CL * kInd + sig * 1.35 * Math.sin(ae) ** 2 + 0.015 * delta * delta + aileronDrag + flapDrag;
    const u = [-(vt * st.t[0] + vn * st.n[0]) / V, -(vt * st.t[1] + vn * st.n[1]) / V, -(vt * st.t[2] + vn * st.n[2]) / V];
    const nu = dot(st.n, u);
    const Lh = norm(sub(st.n, mul(u, nu)));
    const q = 0.5 * RHO * V2 * st.A;
    const Lmag = q * CL, Dmag = q * CD;
    const f = add(mul(Lh, Lmag), mul(u, Dmag));
    F = add(F, f);
    T = add(T, cross(r, f));
    if (st.kind === 'wing') {
      clW += CL * st.A; aW += st.A;
      maxStall = Math.max(maxStall, sig);
      totalLift += Lmag;
      totalDrag += Dmag;
    } else {
      totalDrag += Dmag;
    }
    stripLoads.push({ st, L: Lmag, D: Dmag, sig });
  }

  const V = len(vb);
  const fd = [
    -0.5 * RHO * V * vb[0] * spec.fusCdA,
    -0.5 * RHO * V * vb[1] * spec.fusCdAside,
    -0.5 * RHO * V * vb[2] * spec.fusCdAside,
  ];
  F = add(F, fd);
  T = add(T, cross(model.rFus, fd));
  totalDrag += Math.abs(fd[0]);
  return { F, T, stall: maxStall, eps, totalLift, totalDrag, stripLoads };
}

export function thrust(model, vb, thr) {
  const p = model.spec.prop;
  return Math.max(0, p.Tstatic * thr * (1 - Math.max(0, vb[0]) / p.Vpitch));
}

/* ---------------- MODEL KURULUMU (CANLI PARAMETRİK + CG KAYDIRMA) ---------------- */
export function makeModel(specOrId = AIRCRAFT_CATALOG[0], opts = {}) {
  const spec = typeof specOrId === 'string'
    ? (AIRCRAFT_CATALOG.find(a => a.id === specOrId) || AIRCRAFT_CATALOG[0])
    : specOrId;

  const { strips, arEff } = buildStrips(spec);
  const targetSM = spec.targetSM ?? 0.14;
  const wings = strips.filter(s => s.kind === 'wing');
  const Sref = wings.reduce((a, s) => a + s.A, 0);
  const mac = wings.reduce((a, s) => a + s.c * s.c * s.A, 0) / Math.max(1e-4, wings.reduce((a, s) => a + s.c * s.A, 0));

  const build = (battS, hasPayload = true) => {
    const mp = massProps(battS, spec, strips, hasPayload);
    strips.forEach(s => { s.r = [mp.cgS - s.s, s.y - mp.cgY, s.z]; });
    const order = [...strips.keys()].sort((a, b) => (strips[a].kind === 'wing' ? 0 : 1) - (strips[b].kind === 'wing' ? 0 : 1));
    return {
      spec, g: spec, strips, mp, mac, Sref, span: spec.wing.halfSpan * 2, arEff,
      order, nWing: wings.length, battS, hasPayload,
      rFus: [mp.cgS - spec.fus.len * 0.45, -mp.cgY, 0],
      rProp: [mp.cgS - spec.prop.s, spec.prop.y - mp.cgY, 0],
    };
  };

  let lo = 0.06, hi = Math.max(0.50, spec.fus.len - 0.08), m;
  for (let i = 0; i < 42; i++) {
    const mid = (lo + hi) / 2;
    m = build(mid, true);
    const sm = stability(m, spec.Vcruise).sm;
    if (sm > targetSM) lo = mid; else hi = mid;
  }
  const autoBattS = (lo + hi) / 2;
  const battOffset = opts.battOffset ?? (spec._battOffset || 0);
  const finalBattS = clamp(autoBattS + battOffset, 0.05, Math.max(0.52, spec.fus.len - 0.06));
  m = build(finalBattS, true);
  m.autoBattS = autoBattS;
  m.battOffset = battOffset;
  m.stab = stability(m, spec.Vcruise);
  m.trim = trim(m, spec.Vcruise);
  m.stall = stallSpeed(m, 0);
  m.stallFlap = spec.hasFlaps !== false && spec.tailType !== 'tailless' ? stallSpeed(m, 1) : m.stall;
  m.vMax = maxSpeed(m);
  m.enduranceMin = (spec.battWh * 0.80 / m.trim.Pelec) * 60;

  m.setPayload = (hasPayload) => {
    const mp = massProps(finalBattS, spec, strips, hasPayload);
    m.mp = mp; m.hasPayload = hasPayload;
    strips.forEach(s => { s.r = [mp.cgS - s.s, s.y - mp.cgY, s.z]; });
    m.rFus = [mp.cgS - spec.fus.len * 0.45, -mp.cgY, 0];
    m.rProp = [mp.cgS - spec.prop.s, spec.prop.y - mp.cgY, 0];
  };
  return m;
}

export function stability(m, V) {
  const f = (a) => aeroForces(m, [V * Math.cos(a), -V * Math.sin(a), 0], [0, 0, 0], { pitch: 0, roll: 0, yaw: 0, flap: 0 });
  const a1 = 1 * DEG, a2 = 4 * DEG;
  const r1 = f(a1), r2 = f(a2);
  const L = (r) => r.F[1] * Math.cos(2.5 * DEG) + r.F[0] * Math.sin(2.5 * DEG);
  const dL = L(r2) - L(r1), dM = r2.T[2] - r1.T[2];
  const sNP = m.mp.cgS - dM / (dL || 1e-6);
  return { sNP, sm: (sNP - m.mp.cgS) / m.mac, CmA: dM / (dL || 1) };
}

export function trim(m, V) {
  const W = m.mp.M * G;
  let x = [1.5 * DEG, 0, 1.5];
  const res = (x) => {
    const [a, e, T] = x;
    const r = aeroForces(m, [V * Math.cos(a), -V * Math.sin(a), 0], [0, 0, 0], { pitch: e, roll: 0, yaw: 0, flap: 0 });
    const Tm = cross(m.rProp, [T, 0, 0]);
    return [r.F[0] + T - W * Math.sin(a), r.F[1] - W * Math.cos(a), r.T[2] + Tm[2]];
  };
  for (let it = 0; it < 36; it++) {
    const r0 = res(x); const J = [];
    const h = [1e-4, 1e-4, 1e-3];
    for (let j = 0; j < 3; j++) {
      const xp = x.slice(); xp[j] += h[j];
      const rp = res(xp);
      J.push(rp.map((v, i) => (v - r0[i]) / h[j]));
    }
    const A = [[J[0][0], J[1][0], J[2][0]], [J[0][1], J[1][1], J[2][1]], [J[0][2], J[1][2], J[2][2]]];
    const dx = solve3(A, r0.map(v => -v));
    if (!Number.isFinite(dx[0])) break;
    x = x.map((v, i) => v + dx[i]);
    if (Math.hypot(...dx) < 1e-9) break;
  }
  const [a, e, T] = x;
  const r = aeroForces(m, [V * Math.cos(a), -V * Math.sin(a), 0], [0, 0, 0], { pitch: e, roll: 0, yaw: 0, flap: 0 });
  const D = -(r.F[0] * Math.cos(a) - r.F[1] * Math.sin(a));
  const Lf = r.F[1] * Math.cos(a) + r.F[0] * Math.sin(a);
  const p = m.spec.prop;
  const thr = T / Math.max(0.2, p.Tstatic * (1 - V / p.Vpitch));
  return { V, alpha: a, elev: e, T, thr, LD: Lf / Math.max(0.05, D), D, Pelec: Math.max(8, D * V / 0.56 + 4.5) };
}

function maxSpeed(m) {
  let lo = m.spec.Vcruise, hi = m.spec.prop.Vpitch - 1.5;
  for (let i = 0; i < 18; i++) {
    const mid = (lo + hi) / 2;
    const tr = trim(m, mid);
    if (tr.thr < 0.98) lo = mid; else hi = mid;
  }
  return (lo + hi) / 2;
}

function solve3(A, b) {
  const d = (m) =>
    m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) -
    m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0]) +
    m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
  const D = d(A) || 1e-12;
  return [0, 1, 2].map(k => d(A.map((row, i) => row.map((v, j) => (j === k ? b[i] : v)))) / D);
}

export function stallSpeed(m, flap = 0) {
  const W = m.mp.M * G;
  let best = 0;
  for (let a = 0; a < 22 * DEG; a += 0.25 * DEG) {
    const r = aeroForces(m, [10 * Math.cos(a), -10 * Math.sin(a), 0], [0, 0, 0], { pitch: 0, roll: 0, yaw: 0, flap });
    const L = r.F[1] * Math.cos(a) + r.F[0] * Math.sin(a);
    best = Math.max(best, L / (0.5 * RHO * 100));
  }
  return { CLA: best, Vs: Math.sqrt(W / (0.5 * RHO * Math.max(0.05, best))) };
}

/* ---------------- AERODİNAMİK POLAR EĞRİLERİ (GRAFİK MODÜLÜ İÇİN) ---------------- */
export function computePolars(m) {
  const Vtest = m.spec.Vcruise;
  const qS = 0.5 * RHO * Vtest * Vtest * m.Sref;
  const alphaCurve = [];
  for (let deg = -6; deg <= 20; deg += 1) {
    const a = deg * DEG;
    const r = aeroForces(m, [Vtest * Math.cos(a), -Vtest * Math.sin(a), 0], [0, 0, 0], { pitch: 0, roll: 0, yaw: 0, flap: 0 });
    const L = r.F[1] * Math.cos(a) + r.F[0] * Math.sin(a);
    const D = -(r.F[0] * Math.cos(a) - r.F[1] * Math.sin(a));
    const CL = L / qS;
    const CD = Math.max(0.005, D / qS);
    alphaCurve.push({ deg, CL, CD, LD: CL / CD });
  }

  const speedCurve = [];
  const vStart = Math.max(6.5, m.stall.Vs * 1.04);
  const vEnd = Math.max(vStart + 4, m.vMax);
  const steps = 18;
  for (let i = 0; i <= steps; i++) {
    const V = vStart + ((vEnd - vStart) * i) / steps;
    const tr = trim(m, V);
    speedCurve.push({
      V, kmh: V * 3.6,
      LD: clamp(tr.LD, 0, 35),
      Pelec: clamp(tr.Pelec, 5, 450),
      thr: clamp(tr.thr, 0, 1.2),
    });
  }
  return { alphaCurve, speedCurve };
}

/* ---------------- SİMÜLASYON ---------------- */
export function createSim(m) {
  const gg = m.spec.gear;
  const gear = [
    { r: [m.mp.cgS - gg.noseS, -(gg.h + 0.004) - m.mp.cgY, 0],        wheel: true, k: 700, c: 19, name: 'burun' },
    { r: [-gg.mainOffset,      -gg.h - m.mp.cgY,            gg.mainZ], wheel: true, k: 880, c: 23, name: 'ana-sağ' },
    { r: [-gg.mainOffset,      -gg.h - m.mp.cgY,           -gg.mainZ], wheel: true, k: 880, c: 23, name: 'ana-sol' },
  ];
  const tip = wingStation(1.0, m.spec);
  const hard = [
    [m.mp.cgS - m.spec.fus.boomEnd, m.spec.fus.yTail || 0, 0],
    [m.mp.cgS - tip.sLE, tip.y,  tip.z],
    [m.mp.cgS - tip.sLE, tip.y, -tip.z],
  ];

  const cells = m.spec.battCells || 4;
  const mahCap = m.spec.battMah || Math.round((m.spec.battWh / (cells * 3.7)) * 1000);

  const S = {
    p: [0, 0, 0], v: [0, 0, 0], q: [1, 0, 0, 0], w: [0, 0, 0],
    t: 0, crashed: false, onGround: false, wasOnGround: false,
    touchdownEvent: null,
    thr: 0, flap: 0,
    vtolMode: m.spec.vtol ? 'hover' : 'cruise', // 'hover' | 'transition' | 'cruise'
    vtolBlend: m.spec.vtol ? 1 : 0, // 1 = tam dikey, 0 = tam sabit kanat
    vtolThr: 0,
    payloadDropped: false, payload: null,
    autoPhase: 'IDLE',
    batt: { cells, mahCap, mahUsed: 0, pct: 100, volts: cells * 4.2, currentA: 0.4, powerW: 6.5, lowWarn: false, dead: false },
    info: { V: 0, Vgnd: 0, alt: 0, msl: 0, aoa: 0, beta: 0, stall: 0, T: 0, Gload: 1, L: 0, D: 0, thermal: 0, ctrl: { pitch: 0, roll: 0, yaw: 0, thr: 0, flap: 0 } },
  };

  function resetBattery() {
    S.batt = { cells, mahCap, mahUsed: 0, pct: 100, volts: cells * 4.2, currentA: 0.4, powerW: 6.5, lowWarn: false, dead: false };
  }

  function reset(mode = 'pist') {
    m.setPayload(true);
    S.crashed = false; S.t = 0; S.w = [0, 0, 0];
    S.payloadDropped = false; S.payload = null;
    S.touchdownEvent = null;
    S.flap = 0; S.autoPhase = 'IDLE';
    resetBattery();

    if (mode === 'hava') {
      const tr = m.trim;
      S.p = [-160, 42, 0];
      S.q = qFromEuler(0, tr.alpha, 0);
      S.v = [tr.V, 0, 0];
      S.thr = clamp(tr.thr, 0.1, 0.95);
      S.onGround = S.wasOnGround = false;
      S.vtolMode = 'cruise'; S.vtolBlend = 0; S.vtolThr = 0;
    } else if (mode === 'vtolpad') {
      const h = gg.h + 0.002 + m.mp.cgY;
      S.p = [-116, h + 0.08, -16];
      S.q = qFromEuler(0, 0, 0);
      S.v = [0, 0, 0];
      S.thr = 0;
      S.onGround = S.wasOnGround = true;
      S.vtolMode = m.spec.vtol ? 'hover' : 'cruise';
      S.vtolBlend = m.spec.vtol ? 1 : 0;
      S.vtolThr = 0;
    } else if (mode === 'platform') {
      S.p = [-139.5, 2.9, -15];
      S.q = qFromEuler(0, 12 * DEG, 0);
      S.v = [16.5 * Math.cos(12 * DEG), 16.5 * Math.sin(12 * DEG), 0];
      S.thr = 0.85;
      S.onGround = S.wasOnGround = false;
      S.vtolMode = 'cruise'; S.vtolBlend = 0; S.vtolThr = 0;
    } else {
      const h = gg.h + 0.002 + m.mp.cgY;
      S.p = [-140, h, 0];
      S.q = qFromEuler(0, 0.5 * DEG, 0);
      S.v = [0, 0, 0];
      S.thr = 0;
      S.onGround = S.wasOnGround = true;
      S.vtolMode = 'cruise'; S.vtolBlend = 0; S.vtolThr = 0;
    }
    S.info = {
      V: len(S.v), Vgnd: len(S.v), alt: S.p[1], msl: S.p[1], aoa: 0, beta: 0, stall: 0,
      T: 0, Gload: 1, L: 0, D: 0, thermal: 0, ctrl: { pitch: 0, roll: 0, yaw: 0, thr: S.thr, flap: 0 },
    };
  }

  function setVtolMode(targetMode) {
    if (!m.spec.vtol) return;
    S.vtolMode = targetMode;
  }

  function dropPayload() {
    if (S.payloadDropped || S.onGround) return false;
    S.payloadDropped = true;
    const dropPos = add(S.p, qRot(S.q, [m.mp.cgS - m.spec.payload.s, -0.055 - m.mp.cgY, 0]));
    S.payload = { p: dropPos, v: S.v.slice(), landed: false, impactPos: null };
    m.setPayload(false);
    return true;
  }

  function sampleWind(t, p, windCfg) {
    if (!windCfg || windCfg.speed <= 0.01) return [0, 0, 0];
    const spd = windCfg.speed;
    const dir = windCfg.dir ?? 0.42;
    const turb = windCfg.turb ?? (spd * 0.24);
    const altFactor = Math.min(1.0, 0.35 + Math.max(0, p[1]) / 25);
    const gx = turb * (0.6 * Math.sin(t * 0.9 + p[0] * 0.02) + 0.4 * Math.cos(t * 2.1 + p[2] * 0.03));
    const gy = turb * 0.45 * (0.55 * Math.sin(t * 1.4 + p[0] * 0.025) + 0.45 * Math.sin(t * 2.9 - p[2] * 0.02));
    const gz = turb * (0.6 * Math.cos(t * 1.1 - p[0] * 0.018) + 0.4 * Math.sin(t * 2.4 + p[2] * 0.028));
    return [
      (Math.cos(dir) * spd + gx) * altFactor,
      gy * altFactor,
      (Math.sin(dir) * spd + gz) * altFactor,
    ];
  }

  function step(dt, ctrl, getGroundY = () => 0, windCfg = null, getThermal = null) {
    S.touchdownEvent = null;
    const wVec = sampleWind(S.t, S.p, windCfg);
    const thermalVy = getThermal ? getThermal(S.p[0], S.p[1], S.p[2]) : 0;
    const totalAirVel = [wVec[0], wVec[1] + thermalVy, wVec[2]];

    // Düşen yük balistiği
    if (S.payload && !S.payload.landed) {
      const vp = sub(S.payload.v, wVec);
      const spd = len(vp);
      const dragK = 0.5 * RHO * 0.004 * 0.7 / Math.max(0.08, m.spec.payload.m);
      S.payload.v = [
        S.payload.v[0] - dragK * spd * vp[0] * dt,
        S.payload.v[1] - (G + dragK * spd * vp[1]) * dt,
        S.payload.v[2] - dragK * spd * vp[2] * dt,
      ];
      S.payload.p = add(S.payload.p, mul(S.payload.v, dt));
      const gyP = getGroundY(S.payload.p[0], S.payload.p[2]);
      if (S.payload.p[1] <= gyP + 0.08) {
        S.payload.p[1] = gyP + 0.08;
        S.payload.v = [0, 0, 0];
        S.payload.landed = true;
        S.payload.impactPos = S.payload.p.slice();
      }
    }

    if (S.crashed) return;

    // Pil bitince motor gücü kesilir (aviyonik kalır -> süzülerek acil iniş!)
    const effThr = S.batt.dead ? 0 : clamp(ctrl.thr, 0, 1);
    const flapVal = m.spec.hasFlaps !== false && m.spec.tailType !== 'tailless' ? clamp(ctrl.flap ?? S.flap ?? 0, 0, 1) : 0;
    const gyNow = getGroundY(S.p[0], S.p[2]);
    const agl = Math.max(0, S.p[1] - gyNow);
    const vAirWorld = sub(S.v, totalAirVel);
    const vb = qInvRot(S.q, vAirWorld);
    const aero = aeroForces(m, vb, S.w, { ...ctrl, flap: flapVal }, agl);

    // VTOL QuadPlane geçiş ve 4-rotor dikey itki fiziği
    let Fvtol = [0, 0, 0], Tvtol = [0, 0, 0];
    let fwdThrEff = effThr;
    S.vtolThr = 0;

    if (m.spec.vtol) {
      const vt = m.spec.vtol;
      const Vair = len(vAirWorld);
      if (S.vtolMode === 'hover') {
        S.vtolBlend = clamp(S.vtolBlend + dt * 2.2, 0, 1);
      } else if (S.vtolMode === 'transition') {
        // İtici ileri hızlanır; hız 1.18*Vs'ye ulaşınca otomatik sabit kanada geçer
        const frac = clamp(1 - (Vair - m.stall.Vs * 0.55) / (m.stall.Vs * 0.72), 0, 1);
        S.vtolBlend = frac;
        if (Vair > m.stall.Vs * 1.22 && agl > 5) {
          S.vtolMode = 'cruise';
          S.vtolBlend = 0;
        }
      } else {
        S.vtolBlend = clamp(S.vtolBlend - dt * 2.5, 0, 1);
      }

      if (S.vtolBlend > 0.01 && !S.batt.dead) {
        const W = m.mp.M * G;
        const e = euler(S.q);
        let vertForce = 0;
        if (S.vtolMode === 'hover') {
          fwdThrEff = 0; // Hover'da arka itici kapalı
          // Pilot gazı: 0..0.12 rölanti/yerde; 0.50 sabit irtifa; >0.50 tırman; <0.50 alçal
          if (S.onGround && effThr < 0.16) {
            vertForce = effThr * 4 * W;
          } else {
            const targetVy = ctrl.vtolVy !== undefined ? ctrl.vtolVy : (effThr - 0.50) * 9.5;
            const hoverComp = W / Math.max(0.55, Math.cos(e.roll) * Math.cos(e.pitch));
            vertForce = clamp(hoverComp + (targetVy - S.v[1]) * m.mp.M * 2.4, 0, vt.totalHoverThrust);
          }
          // Hover yönlendirme: pitch/roll ile 26° eğilip her yöne uçar, bırakınca kendini düzler (Q-Stabilize)
          const desRoll = clamp(ctrl.rawRoll ?? ctrl.roll, -1, 1) * 26 * DEG;
          const desPitch = -clamp(ctrl.rawPitch ?? ctrl.pitch, -1, 1) * 26 * DEG;
          const desYawRate = -clamp(ctrl.rawYaw ?? ctrl.yaw, -1, 1) * 1.6;
          Tvtol = [
            (3.2 * (desRoll - e.roll) - 0.85 * S.w[0]) * S.vtolBlend,
            (1.6 * (desYawRate - S.w[1])) * S.vtolBlend,
            (3.4 * (desPitch - e.pitch) - 0.90 * S.w[2]) * S.vtolBlend,
          ];
          // Hover yatay hava freni (dengeli asılı kalma)
          const horizDrag = [-S.v[0] * 0.42 * m.mp.M * S.vtolBlend, 0, -S.v[2] * 0.42 * m.mp.M * S.vtolBlend];
          Fvtol = add(Fvtol, qInvRot(S.q, horizDrag));
        } else {
          // Transition: kanat taşıması arttıkça rotorlar sadece kalan ağırlığı tamamlar
          const needed = Math.max(0, W - Math.max(0, aero.totalLift) * 0.92);
          vertForce = clamp(needed * 1.08 + (-S.v[1]) * m.mp.M * 1.4, 0, vt.totalHoverThrust) * S.vtolBlend;
          Tvtol = [
            (-1.6 * e.roll - 0.5 * S.w[0]) * S.vtolBlend,
            (-0.7 * S.w[1]) * S.vtolBlend,
            (2.0 * (4 * DEG - e.pitch) - 0.55 * S.w[2]) * S.vtolBlend,
          ];
        }
        Fvtol = add(Fvtol, [0, vertForce, 0]);
        S.vtolThr = clamp(vertForce / vt.totalHoverThrust, 0, 1);
      }
    }

    const T = thrust(m, vb, fwdThrEff);
    let Fb = add(add(aero.F, [T, 0, 0]), Fvtol);
    let Tb = add(add(aero.T, cross(m.rProp, [T, 0, 0])), Tvtol);

    // Tek pervane tepki torku & P-faktörü (çift ters dönen veya hover'da sıfır)
    if (m.spec.propLayout !== 'twin' && T > 0.05 && S.vtolBlend < 0.5) {
      const propDir = m.spec.propLayout === 'pusher' ? -1 : 1;
      const rollTorque = -0.016 * T * propDir;
      const pFactorYaw = 0.009 * T * (m.spec.propLayout === 'front' ? 1 : 0.25);
      Tb = add(Tb, [rollTorque, pFactorYaw, 0]);
    }
    // Gerçekçi stall kanat düşmesi (hover modunda değilken)
    if (aero.stall > 0.65 && !S.onGround && S.vtolBlend < 0.35) {
      const asym = Math.sin(S.t * 3.7 + m.mp.M * 9) * 0.28 + Math.sign(vb[2] || 1) * 0.18;
      Tb = add(Tb, [asym * (aero.stall - 0.65) * 0.85, 0, 0]);
    }

    let Fw = [0, -m.mp.M * G, 0];
    let onG = false;
    let impactVy = 0;
    for (const gp of gear) {
      const pw = add(S.p, qRot(S.q, gp.r));
      const gy = getGroundY(pw[0], pw[2]);
      if (pw[1] < gy) {
        onG = true;
        const pen = gy - pw[1];
        const vp = add(S.v, qRot(S.q, cross(S.w, gp.r)));
        impactVy = Math.max(impactVy, -vp[1]);
        const N = Math.max(0, gp.k * pen - gp.c * vp[1]);
        const fDir = qRot(S.q, [1, 0, 0]);
        const fwd = norm([fDir[0], 0, fDir[2]]);
        const lat = [-fwd[2], 0, fwd[0]];
        const vf = vp[0] * fwd[0] + vp[2] * fwd[2];
        const vl = vp[0] * lat[0] + vp[2] * lat[2];
        const brake = ctrl.brake ? 0.62 : (S.vtolBlend > 0.5 ? 0.45 : 0.025);
        const Ff = -Math.sign(vf) * Math.min(brake * N, 6.5 * Math.abs(vf));
        const Fl = -Math.sign(vl) * Math.min(0.95 * N, 14 * Math.abs(vl));
        let steer = [0, 0, 0];
        if (gp.name === 'burun' && S.vtolBlend < 0.5) {
          const sv = -ctrl.yaw * 0.44 * Math.min(1, Math.abs(vf) / 2.2) * N;
          steer = mul(lat, -sv);
        }
        const f = add(add([0, N, 0], add(mul(fwd, Ff), mul(lat, Fl))), steer);
        Fw = add(Fw, f);
        Tb = add(Tb, cross(gp.r, qInvRot(S.q, f)));
        if (-vp[1] > 4.8) S.crashed = 'Sert iniş (' + (-vp[1]).toFixed(1) + ' m/s)';
      }
    }
    for (const hr of hard) {
      const r = [hr[0], hr[1] - m.mp.cgY, hr[2]];
      const pw = add(S.p, qRot(S.q, r));
      const gy = getGroundY(pw[0], pw[2]);
      if (pw[1] < gy - 0.015) {
        const vp = add(S.v, qRot(S.q, cross(S.w, r)));
        if (len(vp) > 3.2) {
          S.crashed = 'Arazi / gövde teması';
        } else {
          const N = 600 * (gy - pw[1]) - 18 * vp[1];
          const f = [-vp[0] * 2, Math.max(0, N), -vp[2] * 2];
          Fw = add(Fw, f);
          Tb = add(Tb, cross(r, qInvRot(S.q, f)));
        }
      }
    }

    // Teker yere ilk değdiğinde lastik dumanı olayı!
    if (onG && !S.wasOnGround && len(S.v) > 4.0) {
      S.touchdownEvent = { pos: S.p.slice(), speed: len(S.v), vy: impactVy };
    }
    S.wasOnGround = S.onGround;
    S.onGround = onG;

    const Fworld = add(qRot(S.q, Fb), Fw);
    S.v = add(S.v, mul(Fworld, dt / m.mp.M));
    S.p = add(S.p, mul(S.v, dt));
    const I = m.mp.I;
    const Iw = [I[0] * S.w[0], I[1] * S.w[1], I[2] * S.w[2]];
    const gyro = cross(S.w, Iw);
    const wd = [(Tb[0] - gyro[0]) / I[0], (Tb[1] - gyro[1]) / I[1], (Tb[2] - gyro[2]) / I[2]];
    S.w = add(S.w, mul(wd, dt));
    const dq = qMul(S.q, [0, S.w[0], S.w[1], S.w[2]]);
    S.q = S.q.map((v, i) => v + 0.5 * dq[i] * dt);
    const ql = Math.hypot(...S.q);
    S.q = S.q.map(v => v / ql);
    S.t += dt;

    // Canlı LiPo batarya tüketimi & voltaj düşüşü (sag)
    const pFwd = T > 0 ? (T * Math.max(len(vAirWorld), 9.0)) / 0.58 + 14 * fwdThrEff * fwdThrEff : 0;
    const pVtol = (m.spec.vtol && S.vtolThr > 0.01) ? (m.spec.vtol.hoverPowerW * Math.pow(S.vtolThr, 1.45)) : 0;
    const powerW = 6.5 + pFwd + pVtol;
    const voc = cells * (3.50 + 0.70 * Math.pow(S.batt.pct / 100, 0.72));
    const currentA = powerW / Math.max(cells * 3.1, voc);
    const rInt = cells * 0.011; // ~11 mOhm / hücre
    const volts = Math.max(cells * 3.0, voc - currentA * rInt);
    S.batt.mahUsed = Math.min(mahCap, S.batt.mahUsed + (currentA * 1000) * (dt / 3600));
    S.batt.pct = Math.max(0, (1 - S.batt.mahUsed / mahCap) * 100);
    S.batt.volts = volts;
    S.batt.currentA = currentA;
    S.batt.powerW = powerW;
    S.batt.lowWarn = S.batt.pct < 18 || volts < cells * 3.55;
    S.batt.dead = S.batt.pct <= 0.1;

    const a = Math.atan2(-vb[1], vb[0]);
    const Gload = Fb[1] / (m.mp.M * G);
    S.info = {
      V: len(vAirWorld), Vgnd: len(S.v), alt: Math.max(0, S.p[1] - getGroundY(S.p[0], S.p[2])), msl: S.p[1],
      aoa: a, beta: Math.atan2(vb[2], vb[0]),
      stall: S.vtolBlend > 0.45 ? 0 : aero.stall, T, Gload, L: aero.totalLift, D: aero.totalDrag,
      thermal: thermalVy,
      ctrl: { ...ctrl, thr: effThr, flap: flapVal },
      stripLoads: aero.stripLoads, wind: totalAirVel,
    };
  }

  /* ---------------- FBWA YARDIMLI MOD ---------------- */
  function fbwa(inp) {
    const e = euler(S.q);
    const tr = m.trim;
    const V = Math.max(10, len(S.v));
    const qScale = clamp((m.spec.Vcruise / V) ** 1.3, 0.35, 1.25);
    const phiC = inp.roll * 56 * DEG;
    const thC = tr.alpha + inp.pitch * 28 * DEG;
    const roll = clamp((2.2 * (phiC - e.roll) - 0.36 * S.w[0]) * qScale, -1, 1);
    const turnLift = 0.24 * (1 / Math.max(0.42, Math.cos(e.roll)) - 1);
    const pitch = clamp(tr.elev + (2.5 * (thC - e.pitch) - 0.42 * S.w[2] + turnLift) * qScale, -1, 1);
    const yawCoord = S.onGround ? 0 : Math.sin(e.roll) * 0.14;
    const yaw = clamp(inp.yaw + yawCoord + 0.38 * S.w[1], -1, 1);
    return { pitch, roll, yaw };
  }

  /* ---------------- TAM OTONOM TEKNOFEST OTOPİLOTU (AUTO / RTL) ---------------- */
  function flyToPoint(tx, ty, tz, targetSpd, maxBankDeg = 38, flapCmd = 0) {
    const e = euler(S.q);
    const tr = m.trim;
    const dx = tx - S.p[0], dz = tz - S.p[2];
    const distH = Math.hypot(dx, dz);
    const desiredHdg = Math.atan2(-dz, dx); // physics.js: heading = atan2(-f[2], f[0])
    const hdgErr = wrap(desiredHdg - e.heading);

    // L1 tarzı yatay yönlendirme -> hedef yatış açısı (sağ dönüş = -hdgErr? Kontrol: f=[cos(h), 0, -sin(h)], sağ=+Z => hdg azalır -> hdgErr < 0 ise SAĞA yat (+roll)!)
    const phiC = clamp(-hdgErr * 1.45, -maxBankDeg * DEG, maxBankDeg * DEG);
    const altErr = ty - S.p[1];
    const desiredPitch = clamp(tr.alpha + altErr * 0.016 - S.v[1] * 0.045, -14 * DEG, 18 * DEG);

    const V = Math.max(8, S.info.V || len(S.v));
    const qScale = clamp((m.spec.Vcruise / V) ** 1.25, 0.38, 1.35);
    const roll = clamp((2.4 * (phiC - e.roll) - 0.42 * S.w[0]) * qScale, -1, 1);
    const turnLift = 0.26 * (1 / Math.max(0.42, Math.cos(e.roll)) - 1);
    const pitch = clamp(tr.elev + (2.8 * (desiredPitch - e.pitch) - 0.45 * S.w[2] + turnLift) * qScale, -1, 1);
    const yaw = clamp(Math.sin(e.roll) * 0.16 + 0.42 * S.w[1], -1, 1);

    const spdErr = targetSpd - V;
    const thr = clamp(tr.thr + spdErr * 0.085 + altErr * 0.012, 0.08, 1.0);
    return { pitch, roll, yaw, thr, flap: flapCmd, brake: false, distH, hdgErr };
  }

  function computeAutoPilot(mode, ctx) {
    // mode: 'auto' | 'rtl'
    // ctx: { gates, nextGateIdx, targetPos, onAutoDrop }
    const e = euler(S.q);
    const V = S.info.V || len(S.v);

    // 1) VTOL Dikey Kalkış & Geçiş (AUTO modunda pad'de veya pistteyse)
    if (mode === 'auto' && m.spec.vtol && S.vtolMode !== 'cruise' && !ctx.wantLand) {
      if (S.info.alt < 18) {
        S.autoPhase = 'VTOL DİKEY KALKIŞ';
        S.vtolMode = 'hover';
        return { pitch: 0, roll: 0, yaw: 0, rawPitch: 0, rawRoll: 0, rawYaw: 0, thr: 0.72, vtolVy: 3.4, flap: 0, brake: false };
      } else {
        S.autoPhase = 'VTOL → SABİT KANAT GEÇİŞ';
        S.vtolMode = 'transition';
        return { pitch: 0, roll: 0, yaw: 0, thr: 0.92, flap: 0, brake: false };
      }
    }

    // 2) Sabit Kanat Pist Kalkışı
    if (mode === 'auto' && S.onGround && !ctx.wasAirborne) {
      S.autoPhase = 'OTONOM PİST KALKIŞI';
      const vr = m.stall.Vs * 1.18;
      const yawKeep = clamp((0 - S.p[2]) * 0.08 - e.heading * 1.5, -0.5, 0.5);
      const pitchRot = V > vr ? 0.34 : 0.02;
      return { pitch: pitchRot, roll: -e.roll * 1.5, yaw: yawKeep, thr: 1.0, flap: 0.5, brake: false };
    }

    // 3) AUTO: Pilon Parkuru (1..6)
    if (mode === 'auto' && ctx.nextGateIdx < ctx.gates.length) {
      const gt = ctx.gates[ctx.nextGateIdx];
      S.autoPhase = `OTONOM PİLON #${ctx.nextGateIdx + 1}/${ctx.gates.length}`;
      return flyToPoint(gt.pos.x, gt.pos.y, gt.pos.z, m.spec.Vcruise * 1.04, 40, 0);
    }

    // 4) AUTO: Hedef Hizalama & Otonom Yük Bırakma
    if (mode === 'auto' && !S.payloadDropped) {
      const tp = ctx.targetPos;
      // Hedefin batısında hizalanma noktasına değilsek önce (-95, 25, 0) noktasından yaklaş
      const dxT = tp.x - S.p[0], dzT = tp.z - S.p[2];
      const aligned = dxT > 15 && Math.abs(dzT) < 28 && Math.abs(wrap(e.heading)) < 35 * DEG;
      if (!aligned && (dxT < 25 || Math.abs(dzT) > 35)) {
        S.autoPhase = 'HEDEF YAKLAŞMA HİZASI';
        return flyToPoint(tp.x - 175, 26, tp.z, m.spec.Vcruise * 0.94, 36, 0);
      }
      S.autoPhase = 'OTONOM CCIP BOMBALAMA';
      // Balistik düşüş tahmini
      const vy = S.v[1], h0 = Math.max(1, S.info.alt);
      const tFall = (vy + Math.sqrt(Math.max(0, vy * vy + 2 * G * h0))) / G;
      const impX = S.p[0] + S.v[0] * tFall * 0.94;
      const impZ = S.p[2] + S.v[2] * tFall * 0.94;
      const err = Math.hypot(impX - tp.x, impZ - tp.z);
      if (err < 3.6 && S.info.alt > 8 && ctx.onAutoDrop) {
        ctx.onAutoDrop();
      }
      return flyToPoint(tp.x + 80, 24, tp.z, m.spec.Vcruise * 0.90, 26, 0);
    }

    // 5) RTL / OTONOM İNİŞ
    // VTOL ise helipad (-116, 0, -16) üzerine gelip dikey iner!
    if (m.spec.vtol) {
      const padX = -116, padZ = -16;
      const dPad = Math.hypot(padX - S.p[0], padZ - S.p[2]);
      if (dPad > 42 && S.vtolMode === 'cruise') {
        S.autoPhase = 'RTL · VTOL PADE DÖNÜŞ';
        return flyToPoint(padX, 24, padZ, m.spec.Vcruise * 0.88, 34, 0);
      }
      S.vtolMode = 'hover';
      if (S.onGround && S.info.alt < 0.6) {
        S.autoPhase = 'VTOL İNİŞ TAMAMLANDI';
        return { pitch: 0, roll: 0, yaw: 0, rawPitch: 0, rawRoll: 0, rawYaw: 0, thr: 0, vtolVy: 0, flap: 0, brake: true };
      }
      S.autoPhase = dPad > 4 ? 'VTOL HOVER HİZALAMA' : 'VTOL DİKEY İNİŞ';
      // Dünya -> gövde yatay pozisyon hatası
      const posErrW = [padX - S.p[0], 0, padZ - S.p[2]];
      const errB = qInvRot(S.q, posErrW);
      const velB = qInvRot(S.q, [S.v[0], 0, S.v[2]]);
      const cmdFwd = clamp(errB[0] * 0.085 - velB[0] * 0.14, -0.65, 0.65);
      const cmdLat = clamp(errB[2] * 0.085 - velB[2] * 0.14, -0.65, 0.65);
      const vtolVy = dPad > 6 ? clamp((16 - S.info.alt) * 0.4, -2.0, 2.5) : (S.info.alt > 4 ? -2.0 : -0.95);
      return {
        pitch: 0, roll: 0, yaw: 0,
        rawPitch: cmdFwd, rawRoll: cmdLat, rawYaw: 0,
        thr: 0.45, vtolVy, flap: 0, brake: true,
      };
    }

    // Sabit Kanat Pist 09 Otonom İniş
    if (S.onGround && ctx.wasAirborne) {
      S.autoPhase = 'PİSTTE FRENLEME';
      const yawKeep = clamp((0 - S.p[2]) * 0.1 - e.heading * 1.6, -0.6, 0.6);
      return { pitch: 0.08, roll: 0, yaw: yawKeep, thr: 0, flap: 1.0, brake: true };
    }
    const rwyEntryX = -155;
    const dxR = rwyEntryX - S.p[0], dzR = 0 - S.p[2];
    const onFinal = S.p[0] < -115 && S.p[0] > -460 && Math.abs(S.p[2]) < 36 && Math.abs(wrap(e.heading)) < 38 * DEG;
    if (!onFinal && S.p[0] > -240) {
      S.autoPhase = 'RTL · PİST 09 YAKLAŞMA DÖNÜŞÜ';
      // Güneyden veya kuzeyden temiz dönüş noktasına (-360, 28, 0) git
      const sideZ = S.p[2] >= 0 ? 110 : -110;
      const wpX = S.p[0] > -120 ? -240 : -380;
      const wpZ = S.p[0] > -200 ? sideZ : 0;
      return flyToPoint(wpX, 30, wpZ, m.spec.Vcruise * 0.90, 36, 0);
    }
    if (S.p[0] <= -360 || Math.abs(dzR) > 22) {
      S.autoPhase = 'RTL · SON YAKLAŞMA HİZASI';
      return flyToPoint(-230, 18, 0, m.stall.Vs * 1.38, 28, 0.5);
    }
    // Son süzülüş & Flare
    const distToTouch = Math.max(0, -110 - S.p[0]);
    const glideAlt = Math.max(0.8, distToTouch * 0.085);
    const cmd = flyToPoint(40, glideAlt, 0, m.stall.Vs * 1.24, 18, 1.0);
    if (S.info.alt < 3.2 && S.p[0] > -185) {
      S.autoPhase = 'OTONOM FLARE & İNİŞ';
      cmd.thr = 0.04;
      cmd.pitch = clamp(m.trim.elev + 0.16 - S.v[1] * 0.08, -0.3, 0.42);
      cmd.brake = true;
    } else {
      S.autoPhase = 'OTONOM SON YAKLAŞMA (FLAP 35°)';
    }
    return cmd;
  }

  reset();
  return { S, step, reset, resetBattery, setVtolMode, fbwa, computeAutoPilot, dropPayload, model: m, gear };
}
