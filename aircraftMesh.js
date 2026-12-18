// TEKNOFEST 8 Gerçekçi Sabit Kanat İHA — Atölye Kalitesi Parametrik 3B Üreteç v4.0
// Lazer kesim pahlı kontrplak kutu gövdeler + aerodinamik EPP damla gövdeler,
// gerçekçi NACA/Clark-Y/Selig kanat lofting, doğru orantılı yaylı iniş takımı,
// sade profesyonel havacılık kaplaması, hareketli flap/aileron ve X-Ray iç iskelet.

import * as THREE from 'three';
import { wingStation } from './physics.js';

export function nacaProfile(m, p, t, n = 20) {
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

/* ---------------- PROSEDÜREL ATÖLYE DOKULARI ---------------- */
let cachedCarbonTex = null;
function getCarbonTexture() {
  if (cachedCarbonTex) return cachedCarbonTex;
  const c = document.createElement('canvas'); c.width = 64; c.height = 64;
  const ctx = c.getContext('2d');
  ctx.fillStyle = '#181c22'; ctx.fillRect(0, 0, 64, 64);
  for (let y = 0; y < 64; y += 8) {
    for (let x = 0; x < 64; x += 8) {
      const alt = ((x + y) / 8) % 2 === 0;
      ctx.fillStyle = alt ? '#252c35' : '#12161b'; ctx.fillRect(x, y, 7, 7);
      ctx.fillStyle = alt ? '#313a46' : '#1a2028'; ctx.fillRect(x + 1, y + 1, 3, 5);
    }
  }
  const tex = new THREE.CanvasTexture(c);
  tex.wrapS = tex.wrapT = THREE.RepeatWrapping; tex.repeat.set(12, 12);
  tex.colorSpace = THREE.SRGBColorSpace;
  cachedCarbonTex = tex;
  return tex;
}

let cachedPanelTex = null;
function getPanelTexture() {
  if (cachedPanelTex) return cachedPanelTex;
  const c = document.createElement('canvas'); c.width = 256; c.height = 256;
  const ctx = c.getContext('2d');
  ctx.fillStyle = '#f8fafc'; ctx.fillRect(0, 0, 256, 256);
  // İnce film kaplama / fiber yüzey pürüzü
  for (let i = 0; i < 2000; i++) {
    const v = 242 + Math.floor(Math.random() * 12);
    ctx.fillStyle = `rgb(${v},${v},${v})`;
    ctx.fillRect(Math.random() * 256, Math.random() * 256, 2, 2);
  }
  // İnce panel çizgileri
  ctx.strokeStyle = 'rgba(15,23,42,0.11)'; ctx.lineWidth = 1;
  for (let x = 32; x < 256; x += 64) { ctx.beginPath(); ctx.moveTo(x, 0); ctx.lineTo(x, 256); ctx.stroke(); }
  for (let y = 64; y < 256; y += 64) { ctx.beginPath(); ctx.moveTo(0, y); ctx.lineTo(256, y); ctx.stroke(); }
  const tex = new THREE.CanvasTexture(c);
  tex.wrapS = tex.wrapT = THREE.RepeatWrapping; tex.repeat.set(3, 2);
  tex.colorSpace = THREE.SRGBColorSpace;
  cachedPanelTex = tex;
  return tex;
}

function makeWingBadgeTex(code = 'T-01', accentHex = 0xc2410c) {
  const c = document.createElement('canvas'); c.width = 256; c.height = 128;
  const ctx = c.getContext('2d');
  ctx.clearRect(0, 0, 256, 128);
  // Sade Türk Bayrağı
  ctx.fillStyle = '#dc2626'; ctx.fillRect(14, 28, 86, 58);
  ctx.strokeStyle = '#ffffff'; ctx.lineWidth = 2; ctx.strokeRect(14, 28, 86, 58);
  ctx.fillStyle = '#ffffff'; ctx.beginPath(); ctx.arc(48, 57, 15, 0, Math.PI * 2); ctx.fill();
  ctx.fillStyle = '#dc2626'; ctx.beginPath(); ctx.arc(53, 57, 12, 0, Math.PI * 2); ctx.fill();
  ctx.fillStyle = '#ffffff'; ctx.beginPath();
  for (let i = 0; i < 10; i++) {
    const r = i % 2 === 0 ? 7.5 : 3.0;
    const a = (i * Math.PI) / 5 - Math.PI / 2;
    const sx = 72 + Math.cos(a) * r, sy = 57 + Math.sin(a) * r;
    if (i === 0) ctx.moveTo(sx, sy); else ctx.lineTo(sx, sy);
  }
  ctx.closePath(); ctx.fill();

  // Sade takım kodu
  const acStr = '#' + accentHex.toString(16).padStart(6, '0');
  ctx.fillStyle = 'rgba(15,23,42,0.88)'; ctx.fillRect(108, 28, 134, 58);
  ctx.fillStyle = acStr; ctx.fillRect(108, 28, 134, 7);
  ctx.fillStyle = '#f8fafc'; ctx.font = 'bold 34px ui-monospace, Consolas, monospace'; ctx.textAlign = 'center';
  ctx.fillText(code, 175, 68);
  ctx.fillStyle = '#cbd5e1'; ctx.font = 'bold 11px system-ui, sans-serif';
  ctx.fillText('TEKNOFEST İHA', 175, 82);

  const tex = new THREE.CanvasTexture(c); tex.colorSpace = THREE.SRGBColorSpace;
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
  const panelTex = getPanelTexture();
  const isBoxFus = spec.fusStyle === 'box';

  const mats = {
    body:     new THREE.MeshStandardMaterial({ map: panelTex, color: col.body, roughness: 0.42, metalness: 0.08 }),
    wing:     new THREE.MeshStandardMaterial({ map: panelTex, color: col.wing, roughness: 0.44, metalness: 0.06 }),
    carbon:   new THREE.MeshStandardMaterial({ map: getCarbonTexture(), color: 0x333b44, roughness: 0.38, metalness: 0.35 }),
    accent:   new THREE.MeshStandardMaterial({ color: col.accent, roughness: 0.38, metalness: 0.14 }),
    ctrl:     new THREE.MeshStandardMaterial({ map: panelTex, color: col.wing, roughness: 0.48, metalness: 0.08 }),
    flap:     new THREE.MeshStandardMaterial({ color: col.accent, roughness: 0.42, metalness: 0.12 }),
    canopy:   new THREE.MeshStandardMaterial({ color: 0x111c2b, roughness: 0.10, metalness: 0.75 }),
    metal:    new THREE.MeshStandardMaterial({ color: 0xcbd5e1, roughness: 0.26, metalness: 0.85 }),
    copper:   new THREE.MeshStandardMaterial({ color: 0xb45c26, roughness: 0.32, metalness: 0.78 }),
    tire:     new THREE.MeshStandardMaterial({ color: 0x181a1d, roughness: 0.90 }),
    prop:     new THREE.MeshStandardMaterial({ color: 0x1a1e24, roughness: 0.30, metalness: 0.38, side: THREE.DoubleSide }),
    navRed:   new THREE.MeshStandardMaterial({ color: 0xff2233, emissive: 0xff1122, emissiveIntensity: 2.2 }),
    navGreen: new THREE.MeshStandardMaterial({ color: 0x10ff66, emissive: 0x10ee55, emissiveIntensity: 2.2 }),
    strobe:   new THREE.MeshStandardMaterial({ color: 0xffffff, emissive: 0xe0f2fe, emissiveIntensity: 0.2 }),
    beacon:   new THREE.MeshStandardMaterial({ color: 0xef4444, emissive: 0xdc2626, emissiveIntensity: 0.4 }),
    headlamp: new THREE.MeshStandardMaterial({ color: 0xfef9c3, emissive: 0xfef08a, emissiveIntensity: 2.2 }),
    payload:  new THREE.MeshStandardMaterial({ color: 0x475569, roughness: 0.45, metalness: 0.25 }),
    propBlur: new THREE.MeshBasicMaterial({ color: 0x94a3b8, transparent: true, opacity: 0.0, side: THREE.DoubleSide, depthWrite: false }),
    // X-Ray iç yapı materyalleri
    ribWood:  new THREE.MeshStandardMaterial({ color: 0xd9a962, roughness: 0.72, metalness: 0.05 }),
    sparGlow: new THREE.MeshStandardMaterial({ color: 0x0284c7, emissive: 0x0284c7, emissiveIntensity: 0.55, roughness: 0.3, metalness: 0.5 }),
    lipoPack: new THREE.MeshStandardMaterial({ color: 0xeab308, emissive: 0x854d0e, emissiveIntensity: 0.35, roughness: 0.35 }),
    pixhawk:  new THREE.MeshStandardMaterial({ color: 0x10b981, emissive: 0x047857, emissiveIntensity: 0.45, roughness: 0.35 }),
    servoBox: new THREE.MeshStandardMaterial({ color: 0x2563eb, emissive: 0x1d4ed8, emissiveIntensity: 0.35, roughness: 0.4 }),
  };

  const ctrlHooks = [];

  /* ================= 1) GÖVDE (PAHLI LAZER KUTU VEYA DAMLA EPP) & KARBON BORULAR ================= */
  {
    const L = spec.fus.len;
    const hw = spec.fus.w * 0.50, hh = spec.fus.h * 0.50;
    const isFrontProp = spec.propLayout === 'front';
    const isPusher = spec.propLayout === 'pusher';
    const N = 30, M = 24;
    const pos = [], uvs = [], idx = [];

    const podSec = (u) => {
      let hyTop, hyBot, hz, yC = 0;
      if (u < 0.22) {
        const s = u / 0.22;
        const e = isBoxFus ? Math.pow(s, 0.52) : Math.pow(Math.sin(s * Math.PI * 0.5), 0.72);
        const noseR = isFrontProp ? 0.024 : 0.012;
        hyTop = noseR + (hh - noseR) * e;
        hyBot = noseR + (hh * 0.86 - noseR) * e;
        hz = noseR + (hw - noseR) * e;
        yC = isFrontProp ? spec.prop.y * (1 - s) : -0.006 * (1 - s);
      } else if (u < 0.60) {
        hyTop = hh; hyBot = hh * 0.88; hz = hw; yC = 0.002;
      } else {
        const s = (u - 0.60) / 0.40;
        const endR = isPusher ? 0.026 : (spec.boomType === 'single' ? 0.010 : 0.016);
        const k = 1 - Math.pow(s, isBoxFus ? 1.15 : 1.32);
        hyTop = endR + (hh - endR) * k;
        hyBot = endR + (hh * 0.88 - endR) * k;
        hz = endR + (hw - endR) * k;
        yC = 0.002 + ((spec.fus.yTail || 0.018) - 0.002) * Math.pow(s, 1.15);
      }
      return { hyTop, hyBot, hz, yC };
    };

    for (let i = 0; i <= N; i++) {
      const u = i / N, s = u * L, cs = podSec(u), x = cgS - s;
      for (let j = 0; j <= M; j++) {
        const a = (j / M) * Math.PI * 2;
        const ca = Math.cos(a), sa = Math.sin(a);
        let yL, zL;
        if (isBoxFus) {
          // Gerçek lazer kesim 3 mm kavak kontrplak pahlı kutu kesit (superellipse n=0.45)!
          const pwr = 0.42;
          yL = Math.sign(sa) * Math.pow(Math.abs(sa), pwr) * (sa >= 0 ? cs.hyTop : cs.hyBot);
          zL = Math.sign(ca) * Math.pow(Math.abs(ca), pwr) * cs.hz;
        } else {
          yL = sa >= 0 ? Math.pow(sa, 0.90) * cs.hyTop : -Math.pow(-sa, 0.82) * cs.hyBot;
          zL = ca * cs.hz;
        }
        pos.push(x, cs.yC + yL - cgY, zL);
        uvs.push(u * 2, j / M);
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
    fGeo.setAttribute('uv', new THREE.Float32BufferAttribute(uvs, 2));
    fGeo.setIndex(idx); fGeo.computeVertexNormals();
    const fusMesh = new THREE.Mesh(fGeo, mats.body);
    fusMesh.castShadow = fusMesh.receiveShadow = true;
    airframe.add(fusMesh);

    // Kanopi / Aviyonik Kapağı
    const canS = Math.min(L * 0.34, 0.25);
    const canGeo = new THREE.SphereGeometry(hw * 0.74, 18, 12, 0, Math.PI * 2, 0, Math.PI * 0.50);
    canGeo.scale(2.3, isBoxFus ? 0.48 : 0.60, 0.88);
    const canopy = new THREE.Mesh(canGeo, mats.canopy);
    canopy.position.copy(toB(canS, hh * 0.76, 0));
    airframe.add(canopy);

    // Sade yan takım şeridi + motor soğutma yarığı
    for (const side of [1, -1]) {
      const stripe = new THREE.Mesh(new THREE.BoxGeometry(L * 0.48, 0.008, 0.004), mats.accent);
      stripe.position.copy(toB(L * 0.42, 0.004, side * (hw + 0.001)));
      const vent = new THREE.Mesh(new THREE.BoxGeometry(0.045, 0.012, 0.004), mats.carbon);
      vent.position.copy(toB(L * 0.22, -0.012, side * (hw * 0.96)));
      airframe.add(stripe, vent);
    }

    // EO Görev Kamerası (itici uçakta burunda, çekicide gövde altında!)
    const camPos = isPusher ? toB(0.06, -0.016, 0) : toB(0.22, -(hh * 0.88), 0);
    const gimbalBase = new THREE.Mesh(new THREE.CylinderGeometry(0.014, 0.016, 0.012, 14), mats.carbon);
    gimbalBase.position.copy(camPos).add(new THREE.Vector3(0, 0.012, 0));
    const cam = new THREE.Mesh(new THREE.SphereGeometry(0.016, 14, 12), mats.canopy);
    cam.position.copy(camPos);
    airframe.add(gimbalBase, cam);

    // İniş farı & Beacon & GPS kubbesi
    const lampLens = new THREE.Mesh(new THREE.SphereGeometry(0.0065, 10, 8), mats.headlamp);
    lampLens.position.copy(toB(0.11, -(hh * 0.65), 0));
    const beaconMesh = new THREE.Mesh(new THREE.SphereGeometry(0.006, 10, 8), mats.beacon);
    beaconMesh.position.copy(toB(L * 0.62, -(hh * 0.86), 0));
    const gpsMast = new THREE.Mesh(new THREE.CylinderGeometry(0.0025, 0.0025, 0.018, 8), mats.carbon);
    gpsMast.position.copy(toB(L * 0.56, hh * 0.96 + 0.009, 0));
    const gps = new THREE.Mesh(new THREE.CylinderGeometry(0.016, 0.018, 0.006, 16), mats.carbon);
    gps.position.copy(toB(L * 0.56, hh * 0.96 + 0.019, 0));
    airframe.add(lampLens, beaconMesh, gpsMast, gps);

    // Kuyruk karbon boruları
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
      const bz = spec.fus.boomZ || 0.25;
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

  /* ================= 2) KONTROL YÜZEYİ + SERVO HORN ================= */
  function addControlSurface({ pA, pB, chordA, chordB, thick, mat, normalRef, fn, addHorn = false }) {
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

    // Menteşe çizgisi (gerçek RC köpük/balsa kontrol ayrımı)
    const seam = new THREE.Mesh(new THREE.BoxGeometry(0.003, thick * 0.72, spanLen), mats.carbon);
    hinge.add(seam);

    if (addHorn) {
      const horn = new THREE.Mesh(new THREE.BoxGeometry(0.011, 0.014, 0.0022), mats.carbon);
      horn.position.set(-0.007, -0.008, 0);
      const rod = new THREE.Mesh(new THREE.CylinderGeometry(0.001, 0.001, 0.042, 6), mats.metal);
      rod.rotation.z = Math.PI / 2;
      rod.position.set(0.013, -0.013, 0);
      hinge.add(horn, rod);
    }

    pivot.add(hinge); airframe.add(pivot);
    ctrlHooks.push({ hinge, fn });
    return hinge;
  }

  /* ================= 3) ANA KANAT + FLAPLAR + AİLERON + LİVERY ================= */
  const foil = spec.wing.foil || [0.022, 0.40, 0.11];
  const wingProf = nacaProfile(foil[0], foil[1], foil[2], 22);
  const symProf  = nacaProfile(0, 0, 0.09, 16);
  const isBWB = spec.tailType === 'tailless';
  const hasFlaps = spec.hasFlaps !== false && !isBWB;
  const badgeTex = makeWingBadgeTex(spec.code || 'T-01', col.accent);
  const badgeMat = new THREE.MeshBasicMaterial({ map: badgeTex, transparent: true, polygonOffset: true, polygonOffsetFactor: -2 });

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

    // Kanat üstü Türk Bayrağı & Takım Kodu (her iki kanatta düz okunur, yüzeye sıfır!)
    const pDec = wingStation(0.36, spec);
    const decW = Math.min(0.20, spec.wing.halfSpan * 0.22);
    const decH = Math.min(0.10, pDec.chord * 0.44);
    const decal = new THREE.Mesh(new THREE.PlaneGeometry(decW, decH), badgeMat);
    decal.rotation.x = -Math.PI / 2;
    decal.rotation.z = Math.PI / 2;
    decal.position.copy(toB(pDec.sLE + pDec.chord * 0.40, pDec.y + foil[2] * pDec.chord * 0.72 + 0.002, side * pDec.z));
    airframe.add(decal);

    // Sağ kanatta gerçek Pitot-Statik hız sensörü tüpü
    if (side > 0) {
      const pPit = wingStation(0.32, spec);
      const pitot = new THREE.Mesh(new THREE.CylinderGeometry(0.0016, 0.0022, 0.068, 8), mats.metal);
      pitot.rotation.z = Math.PI / 2;
      pitot.position.copy(toB(pPit.sLE - 0.030, pPit.y - 0.004, pPit.z));
      airframe.add(pitot);
    }

    // Yüksek kanat destek payandası (T-01, T-06)
    if (spec.wingType === 'high-wing') {
      const pTop = wingStation(0.42, spec);
      const a = toB(spec.wing.rootS + 0.08, -0.042, side * 0.056);
      const b = toB(pTop.sLE + 0.07, pTop.y - 0.005, side * pTop.z);
      const dv = b.clone().sub(a);
      const strut = new THREE.Mesh(new THREE.CylinderGeometry(0.0032, 0.0032, dv.length(), 8), mats.carbon);
      strut.position.copy(a).add(b).multiplyScalar(0.5);
      strut.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), dv.clone().normalize());
      airframe.add(strut);
    }

    // Hareketli İç Kanat Flapları
    if (hasFlaps) {
      const fp1 = wingStation(0.14, spec), fp2 = wingStation(0.42, spec);
      const fv1 = toB(fp1.sLE + fp1.chord * 0.76, fp1.y, side * fp1.z);
      const fv2 = toB(fp2.sLE + fp2.chord * 0.76, fp2.y, side * fp2.z);
      addControlSurface({
        pA: side > 0 ? fv1 : fv2, pB: side > 0 ? fv2 : fv1,
        chordA: fp1.chord * 0.23, chordB: fp2.chord * 0.23, thick: 0.007, mat: mats.flap,
        normalRef: new THREE.Vector3(0, 1, -side * 0.05).normalize(),
        addHorn: true,
        fn: (c) => (c.flap || 0) * 0.60,
      });
    }

    // Hareketli Dış Kanatçık (Aileron veya Uçan Kanat Elevon)
    const t0 = isBWB ? 0.36 : 0.45, t1 = 0.94;
    const p1 = wingStation(t0, spec), p2 = wingStation(t1, spec);
    const v1 = toB(p1.sLE + p1.chord * 0.75, p1.y, side * p1.z);
    const v2 = toB(p2.sLE + p2.chord * 0.75, p2.y, side * p2.z);
    addControlSurface({
      pA: side > 0 ? v1 : v2, pB: side > 0 ? v2 : v1,
      chordA: p1.chord * 0.23, chordB: p2.chord * 0.23, thick: 0.007, mat: mats.ctrl,
      normalRef: new THREE.Vector3(0, 1, -side * 0.06).normalize(),
      addHorn: true,
      fn: isBWB
        ? (c) => (-c.pitch - side * c.roll * 0.9) * 0.36
        : (c) => (-side * c.roll) * 0.36,
    });

    // Uç kanatçığı / Winglet + Navigasyon & Strobe LED'leri
    const tip = wingStation(1.0, spec);
    const wl = spec.winglet;
    let ledPos, strobePos;
    if ((spec.wingletType === 'tip-fin' || spec.wingletType === 'swept-tip') && wl.h > 0) {
      const secs = [];
      for (let i = 0; i <= 5; i++) {
        const u = i / 5;
        secs.push({
          le: toB(tip.sLE + 0.05 * u, tip.y - (spec.wingletType === 'tip-fin' ? 0.02 : 0) + wl.h * u, side * (tip.z + 0.006 * u)),
          chord: wl.c * (1 - 0.35 * u), normal: new THREE.Vector3(0, 0, 1), prof: symProf, twist: 0,
        });
      }
      airframe.add(loftRibbon(secs, mats.carbon, { capStart: true, capEnd: true }));
      ledPos = toB(tip.sLE + 0.02, tip.y + wl.h * 0.4, side * (tip.z + 0.008));
      strobePos = toB(tip.sLE + 0.04, tip.y + wl.h * 0.85, side * (tip.z + 0.009));
    } else {
      ledPos = toB(tip.sLE + 0.03, tip.y, side * (tip.z + 0.005));
      strobePos = toB(tip.sLE + tip.chord * 0.55, tip.y, side * (tip.z + 0.006));
    }
    const led = new THREE.Mesh(new THREE.SphereGeometry(0.0065, 10, 8), side < 0 ? mats.navRed : mats.navGreen);
    led.position.copy(ledPos);
    const strobe = new THREE.Mesh(new THREE.SphereGeometry(0.0055, 8, 6), mats.strobe);
    strobe.position.copy(strobePos);
    airframe.add(led, strobe);
  }

  /* ================= 4) KUYRUK TAKIMI ================= */
  const tl = spec.tail;
  const tt = spec.tailType;
  const tailIncVis = model.tunedTailInc ?? (tl ? tl.inc : 0);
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
            chord: tl.rootC + (tl.tipC - tl.rootC) * u, normal, prof: symProf, twist: tailIncVis,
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
          addHorn: true,
          fn: (c) => (-c.pitch + side * sgn * c.yaw) * 0.36,
        });
      }
    } else {
      for (const side of [1, -1]) {
        const secs = [];
        for (let i = 0; i <= 5; i++) {
          const u = i / 5;
          secs.push({
            le: toB(tl.rootS + (tl.tipS - tl.rootS) * u, tl.rootY, side * tl.halfSpan * u),
            chord: tl.rootC + (tl.tipC - tl.rootC) * u, normal: new THREE.Vector3(0, 1, 0), prof: symProf, twist: tailIncVis,
          });
        }
        airframe.add(loftRibbon(secs, mats.body, { capStart: true, capEnd: true }));
        const v1 = toB(tl.rootS + tl.rootC * 0.72, tl.rootY, side * tl.halfSpan * 0.08);
        const v2 = toB(tl.tipS + tl.tipC * 0.72, tl.rootY, side * tl.halfSpan * 0.95);
        addControlSurface({
          pA: side > 0 ? v1 : v2, pB: side > 0 ? v2 : v1,
          chordA: tl.rootC * 0.28, chordB: tl.tipC * 0.28, thick: 0.007, mat: mats.accent,
          normalRef: new THREE.Vector3(0, 1, 0),
          addHorn: side > 0,
          fn: (c) => -c.pitch * 0.36,
        });
      }
      const twinFin = (tt === 'htail' || tt === 'utail');
      const fzList = twinFin ? [tl.halfSpan, -tl.halfSpan] : [0];
      for (const fz of fzList) {
        const yBase = tt === 'htail' ? tl.rootY - tl.finH * 0.42 : (spec.fus.yTail || 0.02);
        const secs = [];
        for (let i = 0; i <= 5; i++) {
          const u = i / 5;
          secs.push({
            le: toB(tl.finS + 0.042 * u, yBase + tl.finH * u, fz),
            chord: tl.finC * (1 - 0.28 * u), normal: new THREE.Vector3(0, 0, 1), prof: symProf, twist: 0,
          });
        }
        airframe.add(loftRibbon(secs, mats.body, { capStart: true, capEnd: true }));
        addControlSurface({
          pA: toB(tl.finS + tl.finC * 0.72, yBase + 0.012, fz),
          pB: toB(tl.finS + 0.042 + tl.finC * 0.52, yBase + tl.finH * 0.94, fz),
          chordA: tl.finC * 0.28, chordB: tl.finC * 0.20, thick: 0.007, mat: mats.accent,
          normalRef: new THREE.Vector3(0, 0, 1),
          fn: (c) => c.yaw * 0.36,
        });
      }
    }
  }

  /* ================= 5) FIRÇASIZ MOTOR & APC-E PERVANE ================= */
  const propGroups = [];
  function buildPropAt(posVec, dirSign, spinSign) {
    const pg = new THREE.Group();
    pg.position.copy(posVec);

    const stator = new THREE.Mesh(new THREE.CylinderGeometry(0.017, 0.017, 0.022, 16), mats.copper);
    stator.rotation.z = Math.PI / 2;
    stator.position.copy(posVec).add(new THREE.Vector3(-dirSign * 0.024, 0, 0));
    const bell = new THREE.Mesh(new THREE.CylinderGeometry(0.020, 0.022, 0.018, 20), mats.carbon);
    bell.rotation.z = Math.PI / 2;
    bell.position.copy(posVec).add(new THREE.Vector3(-dirSign * 0.014, 0, 0));
    airframe.add(stator, bell);

    const spinner = new THREE.Mesh(new THREE.ConeGeometry(0.020, 0.048, 20), mats.metal);
    spinner.rotation.z = -dirSign * Math.PI / 2;
    spinner.position.set(dirSign * 0.024, 0, 0);
    pg.add(spinner);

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
  buildPropAt(toB(spec.prop.s, spec.prop.y, 0), spec.propLayout === 'pusher' ? -1 : 1, 1);

  /* ================= 6) ORANTILI ALÜMİNYUM YAYLI İNİŞ TAKIMI & FAYDALI YÜK ================= */
  const gg = spec.gear;
  const wheelR = 0.030;
  function makeWheel(r = wheelR, withSpat = false) {
    const wg = new THREE.Group();
    const tire = new THREE.Mesh(new THREE.CylinderGeometry(r, r, 0.016, 20), mats.tire);
    tire.rotation.x = Math.PI / 2; tire.castShadow = true;
    const hub = new THREE.Mesh(new THREE.CylinderGeometry(r * 0.48, r * 0.48, 0.018, 12), mats.metal);
    hub.rotation.x = Math.PI / 2;
    wg.add(tire, hub);
    if (withSpat) {
      const spat = new THREE.Mesh(new THREE.SphereGeometry(r * 1.12, 12, 8, 0, Math.PI * 2, 0, Math.PI * 0.56), mats.body);
      spat.scale.set(1.5, 0.88, 0.55); spat.position.y = r * 0.14;
      wg.add(spat);
    }
    return wg;
  }

  const legMat = isBoxFus ? mats.metal : mats.carbon;
  for (const side of [1, -1]) {
    const wheelY = -gg.h + wheelR - cgY;
    const topPt = toB(cgS + gg.mainOffset * 0.85, -spec.fus.h * 0.40, side * (spec.fus.w * 0.38));
    const botPt = new THREE.Vector3(-gg.mainOffset, wheelY, side * gg.mainZ);
    const dv = botPt.clone().sub(topPt);
    const leg = new THREE.Mesh(new THREE.BoxGeometry(0.024, dv.length(), 0.005), legMat);
    leg.position.copy(topPt).add(botPt).multiplyScalar(0.5);
    leg.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), dv.clone().normalize());
    leg.castShadow = true;
    airframe.add(leg);
    const w = makeWheel(wheelR, !isBoxFus); w.position.copy(botPt); airframe.add(w);
  }

  const noseGearPivot = new THREE.Group();
  noseGearPivot.position.copy(toB(gg.noseS, -spec.fus.h * 0.38, 0));
  const noseLen = (gg.h + 0.002) - wheelR * 0.85 - spec.fus.h * 0.38;
  const nStrut = new THREE.Mesh(new THREE.CylinderGeometry(0.0036, 0.0042, Math.max(0.035, noseLen), 8), mats.metal);
  nStrut.position.set(0, -noseLen * 0.5, 0);
  const nWheel = makeWheel(wheelR * 0.85, false); nWheel.position.set(0, -noseLen, 0);
  noseGearPivot.add(nStrut, nWheel);
  airframe.add(noseGearPivot);

  // Sade mühendislik görev yükü podu
  const payloadMesh = new THREE.Group();
  payloadMesh.position.copy(toB(spec.payload.s, -spec.fus.h * 0.48, 0));
  const podBody = new THREE.Mesh(new THREE.CylinderGeometry(0.015, 0.015, 0.075, 12), mats.payload);
  podBody.rotation.z = Math.PI / 2;
  const podBand = new THREE.Mesh(new THREE.CylinderGeometry(0.016, 0.016, 0.014, 12), mats.accent);
  podBand.rotation.z = Math.PI / 2;
  payloadMesh.add(podBody, podBand);
  airframe.add(payloadMesh);

  // Gece iniş farı SpotLight
  const landingLight = new THREE.SpotLight(0xfffbeb, 0, 120, Math.PI * 0.24, 0.55, 1.2);
  landingLight.position.copy(toB(0.10, -spec.fus.h * 0.35, 0));
  const lightTgt = new THREE.Object3D();
  lightTgt.position.copy(toB(-18, -5.5, 0));
  root.add(landingLight, lightTgt);
  landingLight.target = lightTgt;

  /* ================= 7) X-RAY İÇ İSKELET (KARBON SPAR, 16 RİB, LİPO, PİXHAWK, SERVOLAR) ================= */
  const xrayGroup = new THREE.Group();
  xrayGroup.name = 'XRayInternals';
  xrayGroup.visible = false;
  root.add(xrayGroup);

  {
    for (const side of [1, -1]) {
      const sparPts = [];
      for (let i = 0; i <= 12; i++) {
        const t = (i / 12) * 0.94;
        const st = wingStation(t, spec);
        sparPts.push(toB(st.sLE + st.chord * 0.28, st.y, side * st.z));
      }
      xrayGroup.add(new THREE.Mesh(new THREE.TubeGeometry(new THREE.CatmullRomCurve3(sparPts), 22, 0.0055, 8, false), mats.sparGlow));

      const aftPts = [];
      for (let i = 0; i <= 8; i++) {
        const t = (i / 8) * 0.88;
        const st = wingStation(t, spec);
        aftPts.push(toB(st.sLE + st.chord * 0.64, st.y, side * st.z));
      }
      xrayGroup.add(new THREE.Mesh(new THREE.TubeGeometry(new THREE.CatmullRomCurve3(aftPts), 14, 0.0030, 6, false), mats.sparGlow));

      for (let r = 1; r <= 8; r++) {
        const st = wingStation(r / 8.6, spec);
        const rShape = new THREE.Shape();
        wingProf.forEach(([px, py], idx) => {
          const rx = -(px - 0.25) * st.chord - 0.25 * st.chord;
          const ry = py * st.chord;
          if (idx === 0) rShape.moveTo(rx, ry); else rShape.lineTo(rx, ry);
        });
        const rGeo = new THREE.ExtrudeGeometry(rShape, { depth: 0.0032, bevelEnabled: false });
        rGeo.translate(0, 0, -0.0016);
        const rib = new THREE.Mesh(rGeo, mats.ribWood);
        rib.position.copy(toB(st.sLE, st.y, side * st.z));
        rib.rotation.z = st.twist || 0;
        xrayGroup.add(rib);
      }

      const sAil = wingStation(0.58, spec);
      const srv1 = new THREE.Mesh(new THREE.BoxGeometry(0.024, 0.012, 0.022), mats.servoBox);
      srv1.position.copy(toB(sAil.sLE + sAil.chord * 0.54, sAil.y, side * sAil.z));
      xrayGroup.add(srv1);
      if (hasFlaps) {
        const sFlp = wingStation(0.26, spec);
        const srv2 = new THREE.Mesh(new THREE.BoxGeometry(0.024, 0.012, 0.022), mats.servoBox);
        srv2.position.copy(toB(sFlp.sLE + sFlp.chord * 0.54, sFlp.y, side * sFlp.z));
        xrayGroup.add(srv2);
      }
    }

    const spine = new THREE.Mesh(new THREE.BoxGeometry(spec.fus.len * 0.80, 0.006, spec.fus.w * 0.62), mats.ribWood);
    spine.position.copy(toB(spec.fus.len * 0.48, -spec.fus.h * 0.22, 0));
    xrayGroup.add(spine);

    const battBox = new THREE.Group();
    const battMesh = new THREE.Mesh(new THREE.BoxGeometry(0.115, 0.036, 0.044), mats.lipoPack);
    const xt60 = new THREE.Mesh(new THREE.BoxGeometry(0.018, 0.014, 0.016), mats.accent);
    xt60.position.set(-0.064, 0.005, 0);
    battBox.add(battMesh, xt60);
    battBox.position.copy(toB(model.battS, -0.006, 0));
    xrayGroup.add(battBox);

    const px = new THREE.Mesh(new THREE.BoxGeometry(0.072, 0.016, 0.044), mats.pixhawk);
    px.position.copy(toB(spec.wing.rootS + 0.08, 0.018, 0));
    const esc = new THREE.Mesh(new THREE.BoxGeometry(0.048, 0.012, 0.026), mats.accent);
    esc.position.copy(toB(spec.propLayout === 'pusher' ? spec.fus.len * 0.72 : 0.13, -0.012, 0));
    xrayGroup.add(px, esc);

    const cgRing = new THREE.Mesh(new THREE.TorusGeometry(0.042, 0.003, 8, 24), new THREE.MeshBasicMaterial({ color: 0x22d3ee }));
    cgRing.rotation.x = Math.PI / 2;
    const npRing = new THREE.Mesh(new THREE.TorusGeometry(0.036, 0.003, 8, 24), new THREE.MeshBasicMaterial({ color: 0xf43f5e }));
    npRing.rotation.x = Math.PI / 2;
    npRing.position.set(cgS - model.stab.sNP, 0, 0);
    xrayGroup.add(cgRing, npRing);
  }

  /* ================= 8) CANLI AERODİNAMİK VEKTÖRLER ================= */
  const aeroGroup = new THREE.Group();
  aeroGroup.visible = false;
  root.add(aeroGroup);

  const cgSphere = new THREE.Mesh(new THREE.SphereGeometry(0.018, 14, 14), new THREE.MeshBasicMaterial({ color: 0x22d3ee, depthTest: false }));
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

  let strobeClock = 0;
  function updateVisuals(simState, dt, isNight = false) {
    const info = simState.info;
    const ctrl = info.ctrl || { pitch: 0, roll: 0, yaw: 0, thr: 0, flap: 0 };
    const aThr = simState.actualThr ?? ctrl.thr ?? 0;
    const rpm = (aThr < 0.015 && (info.V || 0) < 2.0 ? 0 : 14) + aThr * 270 + Math.min(info.V || 0, 28) * 2.2;
    for (const p of propGroups) p.pg.rotation.x += dt * rpm * p.spinSign;
    mats.propBlur.opacity = Math.min(0.24, Math.max(0, (aThr - 0.10) * 0.28));

    strobeClock += dt;
    const cyc = strobeClock % 1.4;
    const flash = (cyc < 0.07) || (cyc > 0.15 && cyc < 0.22);
    mats.strobe.emissiveIntensity = flash ? 6.0 : 0.15;
    mats.beacon.emissiveIntensity = 0.4 + 3.0 * Math.max(0, Math.sin(strobeClock * 4.5));
    mats.navRed.emissiveIntensity = isNight ? 4.5 : 2.2;
    mats.navGreen.emissiveIntensity = isNight ? 4.5 : 2.2;
    landingLight.intensity = isNight ? 18.0 : 0.0;

    for (const h of ctrlHooks) h.hinge.rotation.z = h.fn(ctrl);
    noseGearPivot.rotation.y = -ctrl.yaw * 0.42;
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

  function setXRay(on) {
    xrayGroup.visible = on;
    for (const m of [mats.body, mats.wing]) {
      m.transparent = on;
      m.opacity = on ? 0.22 : 1.0;
      m.depthWrite = !on;
      m.needsUpdate = true;
    }
  }

  const tip = wingStation(1.0, spec);
  const tipL = toB(tip.sLE + 0.05, tip.y + (spec.winglet?.h || 0) * 0.7, -(tip.z + 0.02));
  const tipR = toB(tip.sLE + 0.05, tip.y + (spec.winglet?.h || 0) * 0.7,  (tip.z + 0.02));
  const gimbalLocalPos = spec.propLayout === 'pusher'
    ? toB(0.06, -0.020, 0)
    : toB(0.22, -(spec.fus.h * 0.54), 0);

  return { root, airframe, aeroGroup, xrayGroup, tipL, tipR, gimbalLocalPos, updateVisuals, setWireframe, setXRay };
}
