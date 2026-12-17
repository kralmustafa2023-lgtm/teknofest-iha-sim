// 10-Uçaklı TEKNOFEST Parametrik 3B Uçak Üreteci
// Tüm kanat, kuyruk, gövde/boru ve motor tiplerini physics.js geometrisiyle birebir hizalı üretir.

import * as THREE from 'three';
import { wingStation } from './physics.js';

function nacaProfile(m, p, t, n = 20) {
  const up = [], lo = [];
  for (let i = 0; i <= n; i++) {
    const x = 0.5 * (1 - Math.cos((i / n) * Math.PI));
    const yt = 5 * t * (0.2969 * Math.sqrt(x) - 0.1260 * x - 0.3516 * x * x + 0.2843 * x ** 3 - 0.1036 * x ** 4);
    let yc = 0, dy = 0;
    if (m > 0 && p > 0) {
      if (x < p) { yc = (m / (p * p)) * (2 * p * x - x * x); dy = (2 * m / (p * p)) * (p - x); }
      else { yc = (m / ((1 - p) ** 2)) * ((1 - 2 * p) + 2 * p * x - x * x); dy = (2 * m / ((1 - p) ** 2)) * (p - x); }
    }
    const th = Math.atan(dy);
    up.push([x - yt * Math.sin(th), yc + yt * Math.cos(th)]);
    lo.push([x + yt * Math.sin(th), yc - yt * Math.cos(th)]);
  }
  return [...up, ...lo.reverse().slice(1)];
}

function loftRibbon(sections, mat, { capStart = true, capEnd = true } = {}) {
  const pos = [], uvs = [], idx = [];
  const M = sections[0].prof.length;
  const N = sections.length;

  for (let i = 0; i < N; i++) {
    const s = sections[i];
    const cosT = Math.cos(s.twist || 0), sinT = Math.sin(s.twist || 0);
    const n = s.normal;
    for (let j = 0; j < M; j++) {
      const [px, py] = s.prof[j];
      const lx = -(px - 0.25) * s.chord;
      const ly = py * s.chord;
      const rx = lx * cosT - ly * sinT - 0.25 * s.chord;
      const ry = lx * sinT + ly * cosT;
      pos.push(s.le.x + rx, s.le.y + n.y * ry, s.le.z + n.z * ry);
      uvs.push(i / Math.max(1, N - 1), j / (M - 1));
    }
  }

  let flip = false;
  if (N >= 2) {
    const jMid = Math.floor(M * 0.25);
    const getV = (i, j) => { const k = (i * M + j) * 3; return new THREE.Vector3(pos[k], pos[k + 1], pos[k + 2]); };
    const p0 = getV(0, jMid), p1 = getV(1, jMid), p2 = getV(0, jMid + 1);
    const triN = new THREE.Vector3().subVectors(p1, p0).cross(new THREE.Vector3().subVectors(p2, p0));
    if (triN.dot(sections[0].normal) < 0) flip = true;
  }

  for (let i = 0; i < N - 1; i++) {
    for (let j = 0; j < M - 1; j++) {
      const a = i * M + j, b = (i + 1) * M + j, c = (i + 1) * M + j + 1, d = i * M + j + 1;
      if (!flip) idx.push(a, b, d, b, c, d); else idx.push(a, d, b, b, d, c);
    }
  }
  if (capStart) for (let j = 1; j < M - 2; j++) flip ? idx.push(0, j, j + 1) : idx.push(0, j + 1, j);
  if (capEnd) {
    const base = (N - 1) * M;
    for (let j = 1; j < M - 2; j++) flip ? idx.push(base, base + j + 1, base + j) : idx.push(base, base + j, base + j + 1);
  }

  const geo = new THREE.BufferGeometry();
  geo.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3));
  geo.setAttribute('uv', new THREE.Float32BufferAttribute(uvs, 2));
  geo.setIndex(idx);
  geo.computeVertexNormals();
  const mesh = new THREE.Mesh(geo, mat);
  mesh.castShadow = mesh.receiveShadow = true;
  return mesh;
}

let cachedCarbonTex = null;
function getCarbonTexture() {
  if (cachedCarbonTex) return cachedCarbonTex;
  const c = document.createElement('canvas');
  c.width = 64; c.height = 64;
  const ctx = c.getContext('2d');
  ctx.fillStyle = '#171b20'; ctx.fillRect(0, 0, 64, 64);
  for (let y = 0; y < 64; y += 8) {
    for (let x = 0; x < 64; x += 8) {
      const alt = ((x + y) / 8) % 2 === 0;
      ctx.fillStyle = alt ? '#242b33' : '#111418'; ctx.fillRect(x, y, 7, 7);
      ctx.fillStyle = alt ? '#2f3842' : '#191e24'; ctx.fillRect(x + 1, y + 1, 3, 5);
    }
  }
  const tex = new THREE.CanvasTexture(c);
  tex.wrapS = tex.wrapT = THREE.RepeatWrapping; tex.repeat.set(12, 12);
  tex.colorSpace = THREE.SRGBColorSpace;
  cachedCarbonTex = tex;
  return tex;
}

export function buildAircraftMesh(model) {
  const spec = model.spec;
  const { cgS, cgY } = model.mp;
  const toB = (s, y, z = 0) => new THREE.Vector3(cgS - s, y - cgY, z);

  const root = new THREE.Group();
  root.name = spec.id;
  const airframe = new THREE.Group();
  airframe.name = 'Airframe';
  root.add(airframe);

  const col = spec.colors;
  const mats = {
    body:    new THREE.MeshStandardMaterial({ color: col.body, roughness: 0.28, metalness: 0.14 }),
    wing:    new THREE.MeshStandardMaterial({ color: col.wing, roughness: 0.33, metalness: 0.12 }),
    carbon:  new THREE.MeshStandardMaterial({ map: getCarbonTexture(), color: 0x323942, roughness: 0.36, metalness: 0.40 }),
    accent:  new THREE.MeshStandardMaterial({ color: col.accent, roughness: 0.30, metalness: 0.22 }),
    ctrl:    new THREE.MeshStandardMaterial({ color: col.ctrl, roughness: 0.34, metalness: 0.24 }),
    canopy:  new THREE.MeshStandardMaterial({ color: 0x0a1522, roughness: 0.06, metalness: 0.88 }),
    metal:   new THREE.MeshStandardMaterial({ color: 0xbac4ce, roughness: 0.22, metalness: 0.90 }),
    tire:    new THREE.MeshStandardMaterial({ color: 0x16181a, roughness: 0.85 }),
    prop:    new THREE.MeshStandardMaterial({ color: 0x161a1f, roughness: 0.26, metalness: 0.45, side: THREE.DoubleSide }),
    navRed:  new THREE.MeshStandardMaterial({ color: 0xff2233, emissive: 0xff1122, emissiveIntensity: 2.2 }),
    navGreen:new THREE.MeshStandardMaterial({ color: 0x10ff66, emissive: 0x10ee55, emissiveIntensity: 2.2 }),
    beacon:  new THREE.MeshStandardMaterial({ color: 0x22d3ee, emissive: 0x06b6d4, emissiveIntensity: 1.4 }),
    payload: new THREE.MeshStandardMaterial({ color: 0xef4444, roughness: 0.32, metalness: 0.15 }),
    propBlur:new THREE.MeshBasicMaterial({ color: 0x94a3b8, transparent: true, opacity: 0.0, side: THREE.DoubleSide, depthWrite: false }),
  };

  const ctrlHooks = []; // { hinge, fn(ctrl) }

  /* ================= 1) GÖVDE & KARBON KUYRUK BORULARI ================= */
  {
    const L = spec.fus.len;
    const hw = spec.fus.w * 0.52, hh = spec.fus.h * 0.52;
    const isFrontProp = spec.propLayout === 'front';
    const isPusher = spec.propLayout === 'pusher';
    const N = 32, M = 24;
    const pos = [], idx = [];

    const podSec = (u) => {
      let hyTop, hyBot, hz, yC = 0;
      if (u < 0.25) {
        const s = u / 0.25;
        const e = Math.pow(Math.sin(s * Math.PI * 0.5), 0.72);
        const noseR = isFrontProp ? 0.022 : 0.008;
        hyTop = noseR + (hh - noseR) * e;
        hyBot = noseR + (hh * 0.82 - noseR) * e;
        hz = noseR + (hw - noseR) * e;
        yC = isFrontProp ? spec.prop.y * (1 - s) : -0.008 * (1 - s);
      } else if (u < 0.58) {
        hyTop = hh; hyBot = hh * 0.84; hz = hw; yC = 0.003;
      } else {
        const s = (u - 0.58) / 0.42;
        const endR = isPusher ? 0.024 : (spec.boomType === 'single' ? 0.009 : 0.011);
        const k = 1 - Math.pow(s, 1.32);
        hyTop = endR + (hh - endR) * k;
        hyBot = endR + (hh * 0.84 - endR) * k;
        hz = endR + (hw - endR) * k;
        yC = 0.003 + ((spec.fus.yTail || 0.018) - 0.003) * Math.pow(s, 1.2);
      }
      return { hyTop, hyBot, hz, yC };
    };

    for (let i = 0; i <= N; i++) {
      const u = i / N, s = u * L, cs = podSec(u), x = cgS - s;
      for (let j = 0; j <= M; j++) {
        const a = (j / M) * Math.PI * 2;
        const ca = Math.cos(a), sa = Math.sin(a);
        const yL = sa >= 0 ? Math.pow(sa, 0.90) * cs.hyTop : -Math.pow(-sa, 0.82) * cs.hyBot;
        pos.push(x, cs.yC + yL - cgY, ca * cs.hz);
      }
    }
    for (let i = 0; i < N; i++) {
      for (let j = 0; j < M; j++) {
        const a = i * (M + 1) + j, b = (i + 1) * (M + 1) + j, c = (i + 1) * (M + 1) + j + 1, d = i * (M + 1) + j + 1;
        idx.push(a, d, b, b, d, c);
      }
    }
    const fGeo = new THREE.BufferGeometry();
    fGeo.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3));
    fGeo.setIndex(idx); fGeo.computeVertexNormals();
    const fusMesh = new THREE.Mesh(fGeo, mats.body);
    fusMesh.castShadow = fusMesh.receiveShadow = true;
    airframe.add(fusMesh);

    // Kanopi
    const canS = spec.tailType === 'canard' ? 0.34 : Math.min(L * 0.38, 0.28);
    const canGeo = new THREE.SphereGeometry(hw * 0.78, 20, 14, 0, Math.PI * 2, 0, Math.PI * 0.52);
    canGeo.scale(2.5, 0.62, 0.90);
    const canopy = new THREE.Mesh(canGeo, mats.canopy);
    canopy.position.copy(toB(canS, hh * 0.72, 0));
    airframe.add(canopy);

    // Yan yarış şeridi
    for (const side of [1, -1]) {
      const stripe = new THREE.Mesh(new THREE.BoxGeometry(L * 0.50, 0.006, 0.008), mats.accent);
      stripe.position.copy(toB(L * 0.42, 0.004, side * (hw + 0.001)));
      airframe.add(stripe);
    }

    // Kamera merceği (itici veya çift motorluda burunda, önden motorluda gövde altında!)
    const camPos = (isPusher || spec.propLayout === 'twin')
      ? toB(0.06, -0.028, 0)
      : toB(0.20, -(hh * 0.85), 0);
    const cam = new THREE.Mesh(new THREE.SphereGeometry(0.018, 16, 12), mats.canopy);
    cam.position.copy(camPos);
    const camRing = new THREE.Mesh(new THREE.TorusGeometry(0.012, 0.002, 8, 16), mats.accent);
    camRing.rotation.y = (isPusher || spec.propLayout === 'twin') ? Math.PI / 2 : 0;
    camRing.rotation.x = (isPusher || spec.propLayout === 'twin') ? 0 : Math.PI / 2;
    camRing.position.copy(camPos).add(new THREE.Vector3((isPusher || spec.propLayout === 'twin') ? 0.015 : 0, (isPusher || spec.propLayout === 'twin') ? 0 : -0.005, 0));
    airframe.add(cam, camRing);

    // GPS kubbesi
    const gps = new THREE.Mesh(new THREE.CylinderGeometry(0.017, 0.019, 0.006, 16), mats.carbon);
    gps.position.copy(toB(L * 0.58, hh * 0.96, 0));
    airframe.add(gps);

    // Kuyruk boruları (single veya twin)
    if (spec.boomType === 'single') {
      const p0 = toB(L * 0.86, spec.fus.yTail * 0.9, 0);
      const p1 = toB(spec.fus.boomEnd, spec.fus.yTail, 0);
      const dv = p1.clone().sub(p0);
      const boom = new THREE.Mesh(new THREE.CylinderGeometry(0.0065, 0.0085, dv.length(), 14), mats.carbon);
      boom.position.copy(p0).add(p1).multiplyScalar(0.5);
      boom.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), dv.clone().normalize());
      boom.castShadow = true;
      airframe.add(boom);
    } else if (spec.boomType === 'twin') {
      const bz = spec.fus.boomZ || 0.24;
      const tWing = Math.min(0.45, bz / spec.wing.halfSpan);
      const wPt = wingStation(tWing, spec);
      const tailY = spec.tailType === 'inv-vtail'
        ? (spec.tail.rootY + spec.tail.halfSpan * Math.sin(spec.tail.dihedral))
        : spec.fus.yTail;
      for (const side of [1, -1]) {
        const p0 = toB(wPt.sLE + wPt.chord * 0.35, wPt.y, side * bz);
        const p1 = toB(spec.fus.boomEnd, tailY, side * bz);
        const dv = p1.clone().sub(p0);
        const boom = new THREE.Mesh(new THREE.CylinderGeometry(0.006, 0.007, dv.length(), 12), mats.carbon);
        boom.position.copy(p0).add(p1).multiplyScalar(0.5);
        boom.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), dv.clone().normalize());
        boom.castShadow = true;
        airframe.add(boom);
      }
    }
  }

  /* ================= 2) KONTROL YÜZEYİ YARDIMCISI ================= */
  function addControlSurface({ pA, pB, chordA, chordB, thick, mat, normalRef, fn }) {
    const pivot = new THREE.Group();
    pivot.position.copy(pA).add(pB).multiplyScalar(0.5);
    const zAxis = pB.clone().sub(pA).normalize();
    const spanLen = pA.distanceTo(pB);
    const xAxis = new THREE.Vector3().crossVectors(normalRef, zAxis).normalize();
    const yAxis = new THREE.Vector3().crossVectors(zAxis, xAxis).normalize();
    pivot.quaternion.setFromRotationMatrix(new THREE.Matrix4().makeBasis(xAxis, yAxis, zAxis));

    const cAvg = (chordA + chordB) * 0.5;
    const shape = new THREE.Shape();
    shape.moveTo(0, thick * 0.5); shape.lineTo(-cAvg, 0); shape.lineTo(0, -thick * 0.5); shape.closePath();
    const geo = new THREE.ExtrudeGeometry(shape, { depth: spanLen, bevelEnabled: false });
    geo.translate(0, 0, -spanLen * 0.5);
    const mesh = new THREE.Mesh(geo, mat); mesh.castShadow = true;
    const hinge = new THREE.Group(); hinge.add(mesh);
    pivot.add(hinge); airframe.add(pivot);
    ctrlHooks.push({ hinge, fn });
    return hinge;
  }

  /* ================= 3) ANA KANAT + WİNGLET / UÇ DİKEY KUYRUK ================= */
  const foil = spec.wing.foil || [0.022, 0.40, 0.11];
  const wingProf = nacaProfile(foil[0], foil[1], foil[2], 20);
  const symProf  = nacaProfile(0, 0, 0.09, 16);
  const isBWB = spec.tailType === 'tailless';

  for (const side of [1, -1]) {
    const wSecs = [];
    const nW = 22;
    for (let i = 0; i <= nW; i++) {
      const t = i / nW;
      const p = wingStation(t, spec);
      const pN = wingStation(Math.min(1, t + 0.01), spec);
      const pP = wingStation(Math.max(0, t - 0.01), spec);
      const dy = pN.y - pP.y, dz = pN.z - pP.z;
      const L = Math.hypot(dy, dz) || 1;
      const normal = new THREE.Vector3(0, dz / L, -side * dy / L);
      wSecs.push({ le: toB(p.sLE, p.y, side * p.z), chord: p.chord, normal, prof: wingProf, twist: p.twist });
    }
    airframe.add(loftRibbon(wSecs, mats.wing, { capStart: true, capEnd: spec.wingletType === 'none' }));

    // Hücum kenarı karbon koruma çizgisi
    const lePts = wSecs.slice(2).map(sc => sc.le.clone().add(new THREE.Vector3(0.002, 0, 0)));
    airframe.add(new THREE.Mesh(new THREE.TubeGeometry(new THREE.CatmullRomCurve3(lePts), 24, 0.0036, 6, false), mats.carbon));

    // Kanat üstü yüksek görünürlük bandı
    const pb1 = wingStation(0.55, spec), pb2 = wingStation(0.69, spec);
    const band = new THREE.Mesh(new THREE.BoxGeometry(0.045, 0.003, Math.abs(pb2.z - pb1.z)), mats.accent);
    band.position.copy(toB((pb1.sLE + pb2.sLE) * 0.5 + pb1.chord * 0.35, (pb1.y + pb2.y) * 0.5 + 0.012, side * (pb1.z + pb2.z) * 0.5));
    airframe.add(band);

    // Yüksek STOL kanat destek payandası
    if (spec.wingType === 'high-wing') {
      const pTop = wingStation(0.42, spec);
      const a = toB(spec.wing.rootS + 0.08, -0.04, side * 0.055);
      const b = toB(pTop.sLE + 0.07, pTop.y - 0.006, side * pTop.z);
      const dv = b.clone().sub(a);
      const strut = new THREE.Mesh(new THREE.CylinderGeometry(0.0032, 0.0032, dv.length(), 8), mats.carbon);
      strut.position.copy(a).add(b).multiplyScalar(0.5);
      strut.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), dv.clone().normalize());
      airframe.add(strut);
    }

    // Hareketli kanatçık (veya uçan kanat için elevon!)
    const t0 = isBWB ? 0.36 : 0.45, t1 = 0.94;
    const p1 = wingStation(t0, spec), p2 = wingStation(t1, spec);
    const v1 = toB(p1.sLE + p1.chord * 0.74, p1.y, side * p1.z);
    const v2 = toB(p2.sLE + p2.chord * 0.74, p2.y, side * p2.z);
    addControlSurface({
      pA: side > 0 ? v1 : v2, pB: side > 0 ? v2 : v1,
      chordA: p1.chord * 0.24, chordB: p2.chord * 0.24, thick: 0.007, mat: mats.ctrl,
      normalRef: new THREE.Vector3(0, 1, -side * 0.06).normalize(),
      fn: isBWB
        ? (c) => (-c.pitch - side * c.roll * 0.9) * 0.42
        : (c) => (-side * c.roll) * 0.42,
    });

    // Winglet / Uç Dikey Kuyruk
    const tip = wingStation(1.0, spec);
    const wl = spec.winglet;
    if (spec.wingletType === 'c-winglet' && wl.h > 0) {
      const cPts = [
        new THREE.Vector3(tip.sLE, tip.y, side * tip.z),
        new THREE.Vector3(tip.sLE + 0.02, tip.y + wl.h * 0.22, side * (tip.z + 0.052)),
        new THREE.Vector3(tip.sLE + 0.065, tip.y + wl.h * 0.82, side * (tip.z + 0.048)),
        new THREE.Vector3(tip.sLE + 0.085, tip.y + wl.h * 1.04, side * (tip.z + 0.008)),
      ];
      const wCurve = new THREE.CubicBezierCurve3(...cPts);
      const wlSecs = [];
      for (let i = 0; i <= 10; i++) {
        const u = i / 10, pt = wCurve.getPoint(u), tan = wCurve.getTangent(u);
        const ny = side * tan.z, nz = -side * tan.y, nl = Math.hypot(ny, nz) || 1;
        wlSecs.push({ le: toB(pt.x, pt.y, pt.z), chord: tip.chord * (1 - 0.44 * u), normal: new THREE.Vector3(0, ny / nl, nz / nl), prof: symProf, twist: 0 });
      }
      airframe.add(loftRibbon(wlSecs, mats.carbon, { capStart: false, capEnd: true }));
      const lp = wCurve.getPoint(0.45);
      const led = new THREE.Mesh(new THREE.SphereGeometry(0.007, 10, 8), side < 0 ? mats.navRed : mats.navGreen);
      led.position.copy(toB(lp.x + 0.015, lp.y, lp.z + side * 0.005));
      airframe.add(led);
    } else if ((spec.wingletType === 'tip-fin' || spec.wingletType === 'swept-tip') && wl.h > 0) {
      const secs = [];
      for (let i = 0; i <= 5; i++) {
        const u = i / 5;
        secs.push({
          le: toB(tip.sLE + 0.06 * u, tip.y - (spec.wingletType === 'tip-fin' ? 0.02 : 0) + wl.h * u, side * (tip.z + 0.008 * u)),
          chord: wl.c * (1 - 0.38 * u), normal: new THREE.Vector3(0, 0, 1), prof: symProf, twist: 0,
        });
      }
      airframe.add(loftRibbon(secs, mats.carbon, { capStart: true, capEnd: true }));
      if (wl.hasRudder) {
        addControlSurface({
          pA: toB(tip.sLE + wl.c * 0.72, tip.y, side * tip.z),
          pB: toB(tip.sLE + 0.06 + wl.c * 0.45, tip.y + wl.h * 0.92, side * (tip.z + 0.007)),
          chordA: wl.c * 0.28, chordB: wl.c * 0.20, thick: 0.007, mat: mats.accent,
          normalRef: new THREE.Vector3(0, 0, 1),
          fn: (c) => c.yaw * 0.40,
        });
      }
      const led = new THREE.Mesh(new THREE.SphereGeometry(0.007, 10, 8), side < 0 ? mats.navRed : mats.navGreen);
      led.position.copy(toB(tip.sLE + 0.02, tip.y + wl.h * 0.4, side * (tip.z + 0.009)));
      airframe.add(led);
    } else {
      const led = new THREE.Mesh(new THREE.SphereGeometry(0.007, 10, 8), side < 0 ? mats.navRed : mats.navGreen);
      led.position.copy(toB(tip.sLE + 0.03, tip.y, side * (tip.z + 0.006)));
      airframe.add(led);
    }
  }

  /* ================= 4) KUYRUK / KANARD TAKIMI ================= */
  const tl = spec.tail;
  const tt = spec.tailType;
  if (tl) {
    if (tt === 'vtail' || tt === 'inv-vtail') {
      const cd = Math.cos(tl.dihedral), sd = Math.sin(tl.dihedral), sgn = Math.sign(tl.dihedral) || 1;
      for (const side of [1, -1]) {
        const normal = new THREE.Vector3(0, cd, -side * sd);
        const secs = [];
        for (let i = 0; i <= 5; i++) {
          const u = i / 5;
          secs.push({
            le: toB(tl.rootS + (tl.tipS - tl.rootS) * u, tl.rootY + tl.halfSpan * sd * u, side * tl.halfSpan * cd * u),
            chord: tl.rootC + (tl.tipC - tl.rootC) * u, normal, prof: symProf, twist: tl.inc,
          });
        }
        airframe.add(loftRibbon(secs, mats.body, { capStart: true, capEnd: true }));
        const pt = (u) => toB(
          tl.rootS + (tl.tipS - tl.rootS) * u + (tl.rootC + (tl.tipC - tl.rootC) * u) * 0.72,
          tl.rootY + tl.halfSpan * sd * u, side * tl.halfSpan * cd * u
        );
        const v1 = pt(0.10), v2 = pt(0.94);
        addControlSurface({
          pA: side > 0 ? v1 : v2, pB: side > 0 ? v2 : v1,
          chordA: tl.rootC * 0.28, chordB: tl.tipC * 0.28, thick: 0.007, mat: mats.accent, normalRef: normal,
          fn: (c) => (-c.pitch + side * sgn * c.yaw) * 0.42,
        });
      }
    } else if (tt === 'canard') {
      for (const side of [1, -1]) {
        const secs = [];
        for (let i = 0; i <= 5; i++) {
          const u = i / 5;
          secs.push({
            le: toB(tl.rootS + (tl.tipS - tl.rootS) * u, tl.rootY, side * tl.halfSpan * u),
            chord: tl.rootC + (tl.tipC - tl.rootC) * u, normal: new THREE.Vector3(0, 1, 0), prof: wingProf, twist: tl.inc,
          });
        }
        airframe.add(loftRibbon(secs, mats.body, { capStart: true, capEnd: true }));
        const v1 = toB(tl.rootS + tl.rootC * 0.72, tl.rootY, side * tl.halfSpan * 0.14);
        const v2 = toB(tl.tipS + tl.tipC * 0.72, tl.rootY, side * tl.halfSpan * 0.95);
        addControlSurface({
          pA: side > 0 ? v1 : v2, pB: side > 0 ? v2 : v1,
          chordA: tl.rootC * 0.28, chordB: tl.tipC * 0.28, thick: 0.006, mat: mats.accent,
          normalRef: new THREE.Vector3(0, 1, 0),
          fn: (c) => c.pitch * 0.42, // Kanard burnu kaldırırken firar kenarı AŞAĞI iner (+pitch)
        });
      }
    } else {
      // Yatay kuyruk
      for (const side of [1, -1]) {
        const secs = [];
        for (let i = 0; i <= 5; i++) {
          const u = i / 5;
          secs.push({
            le: toB(tl.rootS + (tl.tipS - tl.rootS) * u, tl.rootY, side * tl.halfSpan * u),
            chord: tl.rootC + (tl.tipC - tl.rootC) * u, normal: new THREE.Vector3(0, 1, 0), prof: symProf, twist: tl.inc,
          });
        }
        airframe.add(loftRibbon(secs, mats.body, { capStart: true, capEnd: true }));
        const v1 = toB(tl.rootS + tl.rootC * 0.72, tl.rootY, side * tl.halfSpan * 0.08);
        const v2 = toB(tl.tipS + tl.tipC * 0.72, tl.rootY, side * tl.halfSpan * 0.95);
        addControlSurface({
          pA: side > 0 ? v1 : v2, pB: side > 0 ? v2 : v1,
          chordA: tl.rootC * 0.28, chordB: tl.tipC * 0.28, thick: 0.007, mat: mats.accent,
          normalRef: new THREE.Vector3(0, 1, 0),
          fn: (c) => -c.pitch * 0.42,
        });
      }
      // Dikey stabilizatör(ler)
      const twinFin = (tt === 'htail' || tt === 'utail');
      const fzList = twinFin ? [tl.halfSpan, -tl.halfSpan] : [0];
      for (const fz of fzList) {
        const yBase = tt === 'htail' ? tl.rootY - tl.finH * 0.42 : (spec.fus.yTail || 0.02);
        const secs = [];
        for (let i = 0; i <= 5; i++) {
          const u = i / 5;
          secs.push({
            le: toB(tl.finS + 0.045 * u, yBase + tl.finH * u, fz),
            chord: tl.finC * (1 - 0.30 * u), normal: new THREE.Vector3(0, 0, 1), prof: symProf, twist: 0,
          });
        }
        airframe.add(loftRibbon(secs, mats.body, { capStart: true, capEnd: true }));
        addControlSurface({
          pA: toB(tl.finS + tl.finC * 0.72, yBase + 0.012, fz),
          pB: toB(tl.finS + 0.045 + tl.finC * 0.50, yBase + tl.finH * 0.94, fz),
          chordA: tl.finC * 0.28, chordB: tl.finC * 0.20, thick: 0.007, mat: mats.accent,
          normalRef: new THREE.Vector3(0, 0, 1),
          fn: (c) => c.yaw * 0.42,
        });
      }
    }
  }

  /* ================= 5) PERVANE & MOTORLAR (ÖN / İTİCİ / ÇİFT MOTOR) ================= */
  const propGroups = [];
  function buildPropAt(posVec, dirSign, spinSign) {
    // dirSign: +1 öne bakan çekici, -1 arkaya bakan itici
    const pg = new THREE.Group();
    pg.position.copy(posVec);
    const collar = new THREE.Mesh(new THREE.CylinderGeometry(0.020, 0.024, 0.026, 20), mats.carbon);
    collar.rotation.z = Math.PI / 2;
    collar.position.copy(posVec).add(new THREE.Vector3(-dirSign * 0.018, 0, 0));
    airframe.add(collar);

    const spinner = new THREE.Mesh(new THREE.ConeGeometry(0.021, 0.052, 20), mats.metal);
    spinner.rotation.z = -dirSign * Math.PI / 2;
    spinner.position.set(dirSign * 0.025, 0, 0);
    const sBand = new THREE.Mesh(new THREE.TorusGeometry(0.0205, 0.002, 8, 20), mats.accent);
    sBand.rotation.y = Math.PI / 2;
    pg.add(spinner, sBand);

    const rMax = spec.prop.D * 0.5;
    const nB = spec.prop.blades || 2;
    for (let k = 0; k < nB; k++) {
      const sh = new THREE.Shape();
      sh.moveTo(0.013, -0.0045);
      sh.bezierCurveTo(0.042, -0.013, 0.085, -0.011, rMax, -0.0025);
      sh.lineTo(rMax, 0.0035);
      sh.bezierCurveTo(0.082, 0.010, 0.040, 0.009, 0.013, 0.0045);
      sh.closePath();
      const bGeo = new THREE.ShapeGeometry(sh, 10);
      const pAttr = bGeo.attributes.position;
      for (let i = 0; i < pAttr.count; i++) {
        const r0 = pAttr.getX(i), y0 = pAttr.getY(i);
        const ang = Math.atan(spec.prop.pitch / (2 * Math.PI * Math.max(r0, 0.025))) * spinSign;
        pAttr.setZ(i, y0 * Math.sin(ang)); pAttr.setY(i, y0 * Math.cos(ang));
      }
      bGeo.computeVertexNormals();
      const holder = new THREE.Group();
      holder.add(new THREE.Mesh(bGeo, mats.prop));
      holder.rotation.y = Math.PI / 2;
      holder.rotation.x = (k * 2 * Math.PI) / nB;
      pg.add(holder);
    }
    const blur = new THREE.Mesh(new THREE.CircleGeometry(rMax * 0.98, 28), mats.propBlur);
    blur.rotation.y = Math.PI / 2;
    pg.add(blur);
    airframe.add(pg);
    propGroups.push({ pg, spinSign });
  }

  if (spec.propLayout === 'front') {
    buildPropAt(toB(spec.prop.s, spec.prop.y, 0), 1, 1);
  } else if (spec.propLayout === 'pusher') {
    buildPropAt(toB(spec.prop.s, spec.prop.y, 0), -1, 1);
  } else if (spec.propLayout === 'twin') {
    for (const side of [1, -1]) {
      const zM = side * spec.prop.zTwin;
      const nac = new THREE.Mesh(new THREE.CapsuleGeometry(0.024, 0.14, 8, 16), mats.body);
      nac.rotation.z = Math.PI / 2;
      nac.position.copy(toB(spec.prop.s + 0.09, spec.prop.y, zM));
      airframe.add(nac);
      buildPropAt(toB(spec.prop.s, spec.prop.y, zM), 1, side);
    }
  }

  /* ================= 6) İNİŞ TAKIMI & FAYDALI YÜK ================= */
  const gg = spec.gear;
  const wheelR = 0.026;
  function makeWheel(r = wheelR) {
    const wg = new THREE.Group();
    const tire = new THREE.Mesh(new THREE.CylinderGeometry(r, r, 0.014, 18), mats.tire);
    tire.rotation.x = Math.PI / 2; tire.castShadow = true;
    const hub = new THREE.Mesh(new THREE.CylinderGeometry(r * 0.48, r * 0.48, 0.016, 10), mats.metal);
    hub.rotation.x = Math.PI / 2;
    const spat = new THREE.Mesh(new THREE.SphereGeometry(r * 1.15, 12, 8, 0, Math.PI * 2, 0, Math.PI * 0.58), mats.body);
    spat.scale.set(1.6, 0.9, 0.52); spat.position.y = r * 0.14;
    wg.add(tire, hub, spat);
    return wg;
  }

  for (const side of [1, -1]) {
    const wheelY = -gg.h + wheelR - cgY;
    const topY = spec.wingType === 'gull' ? wingStation(0.28, spec).y : -0.036;
    const topZ = spec.wingType === 'gull' ? side * gg.mainZ : side * 0.042;
    const topPt = toB(cgS + gg.mainOffset * 0.8, topY, topZ);
    const botPt = new THREE.Vector3(-gg.mainOffset, wheelY, side * gg.mainZ);
    const dv = botPt.clone().sub(topPt);
    const leg = new THREE.Mesh(new THREE.BoxGeometry(0.016, dv.length(), 0.005), mats.carbon);
    leg.position.copy(topPt).add(botPt).multiplyScalar(0.5);
    leg.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), dv.clone().normalize());
    leg.castShadow = true;
    airframe.add(leg);
    const w = makeWheel(wheelR); w.position.copy(botPt); airframe.add(w);
  }

  const noseGearPivot = new THREE.Group();
  noseGearPivot.position.copy(toB(gg.noseS, -0.034, 0));
  const noseLen = (gg.h + 0.004) - wheelR - 0.034;
  const nStrut = new THREE.Mesh(new THREE.CylinderGeometry(0.0034, 0.004, Math.max(0.04, noseLen), 8), mats.carbon);
  nStrut.position.set(0, -noseLen * 0.5, 0);
  const nWheel = makeWheel(wheelR * 0.85); nWheel.position.set(0, -noseLen, 0);
  noseGearPivot.add(nStrut, nWheel);
  airframe.add(noseGearPivot);

  const payloadMesh = new THREE.Group();
  payloadMesh.position.copy(toB(spec.payload.s, -spec.fus.h * 0.48, 0));
  const podBody = new THREE.Mesh(new THREE.CapsuleGeometry(0.016, 0.068, 8, 12), mats.payload);
  podBody.rotation.z = Math.PI / 2;
  const podBand = new THREE.Mesh(new THREE.CylinderGeometry(0.017, 0.017, 0.014, 12), mats.accent);
  podBand.rotation.z = Math.PI / 2;
  payloadMesh.add(podBody, podBand);
  airframe.add(payloadMesh);

  /* ================= 7) CANLI AERODİNAMİK VEKTÖRLER & CG/NP ================= */
  const aeroGroup = new THREE.Group();
  aeroGroup.visible = false;
  root.add(aeroGroup);

  const cgSphere = new THREE.Mesh(new THREE.SphereGeometry(0.019, 14, 14), new THREE.MeshBasicMaterial({ color: 0x22d3ee, depthTest: false }));
  cgSphere.renderOrder = 99;
  const npSphere = new THREE.Mesh(new THREE.SphereGeometry(0.015, 14, 14), new THREE.MeshBasicMaterial({ color: 0xf43f5e, depthTest: false }));
  npSphere.position.set(cgS - model.stab.sNP, 0.02, 0); npSphere.renderOrder = 99;
  aeroGroup.add(cgSphere, npSphere);

  const liftArrows = [];
  for (const st of model.strips) {
    if (st.kind !== 'wing' && st.kind !== 'tail') continue;
    const arrow = new THREE.ArrowHelper(new THREE.Vector3(...st.n), new THREE.Vector3(...st.r), 0.14, 0x38bdf8, 0.036, 0.020);
    aeroGroup.add(arrow);
    liftArrows.push({ st, arrow });
  }

  function updateVisuals(simState, dt) {
    const info = simState.info;
    const ctrl = info.ctrl || { pitch: 0, roll: 0, yaw: 0, thr: 0 };
    const rpm = 24 + ctrl.thr * 270 + Math.min(info.V || 0, 28) * 3;
    for (const p of propGroups) p.pg.rotation.x += dt * rpm * p.spinSign;
    mats.propBlur.opacity = Math.min(0.25, Math.max(0, (ctrl.thr - 0.12) * 0.30));

    for (const h of ctrlHooks) h.hinge.rotation.z = h.fn(ctrl);
    noseGearPivot.rotation.y = -ctrl.yaw * 0.44;
    payloadMesh.visible = !simState.payloadDropped;

    if (aeroGroup.visible && info.stripLoads) {
      let k = 0;
      for (const sl of info.stripLoads) {
        if (sl.st.kind !== 'wing' && sl.st.kind !== 'tail') continue;
        const item = liftArrows[k++];
        if (!item) break;
        const mag = Math.min(0.75, Math.max(0.03, Math.abs(sl.L) * 0.42));
        const dir = new THREE.Vector3(...sl.st.n).multiplyScalar(sl.L >= 0 ? 1 : -1);
        item.arrow.setDirection(dir);
        item.arrow.setLength(mag, Math.min(0.055, mag * 0.35), 0.020);
        item.arrow.setColor(sl.sig > 0.35 ? 0xef4444 : (sl.st.kind === 'wing' ? 0x22d3ee : 0xf59e0b));
      }
    }
  }

  function setWireframe(on) {
    airframe.traverse((o) => {
      if (o.isMesh && o.material && o.material !== mats.propBlur && 'wireframe' in o.material) o.material.wireframe = on;
    });
  }

  const tip = wingStation(1.0, spec);
  const tipL = toB(tip.sLE + 0.05, tip.y + (spec.winglet?.h || 0) * 0.7, -(tip.z + 0.02));
  const tipR = toB(tip.sLE + 0.05, tip.y + (spec.winglet?.h || 0) * 0.7,  (tip.z + 0.02));

  return { root, airframe, aeroGroup, tipL, tipR, updateVisuals, setWireframe };
}
