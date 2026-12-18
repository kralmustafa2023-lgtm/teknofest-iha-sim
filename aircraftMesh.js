// 11-Uçaklı TEKNOFEST Parametrik 3B Uçak Üreteci v2.0 PRO
// Yüksek detay dış kaplama, Türk bayrağı/filo kodu, pitot/anten/servo horn, hareketli flaplar,
// QuadPlane 4 dikey VTOL rotor, gece iniş farı/strobe LED'ler ve X-Ray iç iskelet (spar/rib/Pixhawk/LiPo).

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

/* ---------------- PROSEDÜREL HAVACILIK DOKULARI ---------------- */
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

let cachedPanelTex = null;
function getPanelTexture() {
  if (cachedPanelTex) return cachedPanelTex;
  const c = document.createElement('canvas');
  c.width = 256; c.height = 256;
  const ctx = c.getContext('2d');
  ctx.fillStyle = '#f8fafc'; ctx.fillRect(0, 0, 256, 256);
  // İnce kompozit mikro doku
  for (let i = 0; i < 2400; i++) {
    const v = 240 + Math.floor(Math.random() * 14);
    ctx.fillStyle = `rgb(${v},${v},${v})`;
    ctx.fillRect(Math.random() * 256, Math.random() * 256, 2, 2);
  }
  // Panel birleşim çizgileri & bakım kapağı
  ctx.strokeStyle = 'rgba(15,23,42,0.16)';
  ctx.lineWidth = 1.2;
  for (let x = 32; x < 256; x += 64) {
    ctx.beginPath(); ctx.moveTo(x, 0); ctx.lineTo(x, 256); ctx.stroke();
  }
  for (let y = 64; y < 256; y += 64) {
    ctx.beginPath(); ctx.moveTo(0, y); ctx.lineTo(256, y); ctx.stroke();
  }
  // Mikro perçin noktaları
  ctx.fillStyle = 'rgba(15,23,42,0.22)';
  for (let x = 36; x < 256; x += 64) {
    for (let y = 8; y < 256; y += 16) {
      ctx.fillRect(x, y, 1.5, 1.5);
    }
  }
  const tex = new THREE.CanvasTexture(c);
  tex.wrapS = tex.wrapT = THREE.RepeatWrapping; tex.repeat.set(3, 2);
  tex.colorSpace = THREE.SRGBColorSpace;
  cachedPanelTex = tex;
  return tex;
}

function makeWingBadgeTex(code = 'TF-01', accentHex = 0xea580c) {
  const c = document.createElement('canvas');
  c.width = 256; c.height = 128;
  const ctx = c.getContext('2d');
  ctx.clearRect(0, 0, 256, 128);
  // Sol taraf: Türk Bayrağı / Ay-Yıldız amblemi
  ctx.fillStyle = '#dc2626';
  ctx.fillRect(10, 24, 96, 64);
  ctx.strokeStyle = '#ffffff'; ctx.lineWidth = 2; ctx.strokeRect(10, 24, 96, 64);
  // Hilal
  ctx.fillStyle = '#ffffff';
  ctx.beginPath(); ctx.arc(48, 56, 17, 0, Math.PI * 2); ctx.fill();
  ctx.fillStyle = '#dc2626';
  ctx.beginPath(); ctx.arc(53, 56, 13.5, 0, Math.PI * 2); ctx.fill();
  // Yıldız
  ctx.fillStyle = '#ffffff';
  ctx.beginPath();
  for (let i = 0; i < 10; i++) {
    const r = i % 2 === 0 ? 8.5 : 3.5;
    const a = (i * Math.PI) / 5 - Math.PI / 2;
    const sx = 74 + Math.cos(a) * r, sy = 56 + Math.sin(a) * r;
    if (i === 0) ctx.moveTo(sx, sy); else ctx.lineTo(sx, sy);
  }
  ctx.closePath(); ctx.fill();

  // Sağ taraf: TEKNOFEST filo kodu
  const acStr = '#' + accentHex.toString(16).padStart(6, '0');
  ctx.fillStyle = 'rgba(15,23,42,0.88)';
  ctx.fillRect(114, 24, 132, 64);
  ctx.fillStyle = acStr;
  ctx.fillRect(114, 24, 132, 8);
  ctx.fillStyle = '#f8fafc';
  ctx.font = 'bold 34px ui-monospace, Consolas, monospace';
  ctx.textAlign = 'center';
  ctx.fillText(code, 180, 66);
  ctx.fillStyle = '#94a3b8';
  ctx.font = 'bold 12px system-ui, sans-serif';
  ctx.fillText('TEKNOFEST İHA', 180, 82);

  const tex = new THREE.CanvasTexture(c);
  tex.colorSpace = THREE.SRGBColorSpace;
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
  const mats = {
    body:     new THREE.MeshStandardMaterial({ map: panelTex, color: col.body, roughness: 0.28, metalness: 0.14 }),
    wing:     new THREE.MeshStandardMaterial({ map: panelTex, color: col.wing, roughness: 0.32, metalness: 0.12 }),
    carbon:   new THREE.MeshStandardMaterial({ map: getCarbonTexture(), color: 0x323942, roughness: 0.36, metalness: 0.42 }),
    accent:   new THREE.MeshStandardMaterial({ color: col.accent, roughness: 0.30, metalness: 0.24 }),
    ctrl:     new THREE.MeshStandardMaterial({ color: col.ctrl, roughness: 0.34, metalness: 0.24 }),
    flap:     new THREE.MeshStandardMaterial({ color: 0xf59e0b, roughness: 0.34, metalness: 0.22 }),
    canopy:   new THREE.MeshStandardMaterial({ color: 0x0a1522, roughness: 0.06, metalness: 0.88 }),
    metal:    new THREE.MeshStandardMaterial({ color: 0xcbd5e1, roughness: 0.20, metalness: 0.92 }),
    copper:   new THREE.MeshStandardMaterial({ color: 0xc26a2b, roughness: 0.28, metalness: 0.82 }),
    tire:     new THREE.MeshStandardMaterial({ color: 0x16181a, roughness: 0.85 }),
    prop:     new THREE.MeshStandardMaterial({ color: 0x161a1f, roughness: 0.26, metalness: 0.45, side: THREE.DoubleSide }),
    navRed:   new THREE.MeshStandardMaterial({ color: 0xff2233, emissive: 0xff1122, emissiveIntensity: 2.6 }),
    navGreen: new THREE.MeshStandardMaterial({ color: 0x10ff66, emissive: 0x10ee55, emissiveIntensity: 2.6 }),
    strobe:   new THREE.MeshStandardMaterial({ color: 0xffffff, emissive: 0xe0f2fe, emissiveIntensity: 0.2 }),
    beacon:   new THREE.MeshStandardMaterial({ color: 0xef4444, emissive: 0xdc2626, emissiveIntensity: 0.4 }),
    headlamp: new THREE.MeshStandardMaterial({ color: 0xfef9c3, emissive: 0xfef08a, emissiveIntensity: 2.5 }),
    payload:  new THREE.MeshStandardMaterial({ color: 0xef4444, roughness: 0.32, metalness: 0.15 }),
    propBlur: new THREE.MeshBasicMaterial({ color: 0x94a3b8, transparent: true, opacity: 0.0, side: THREE.DoubleSide, depthWrite: false }),
    vtolBlur: new THREE.MeshBasicMaterial({ color: 0x38bdf8, transparent: true, opacity: 0.0, side: THREE.DoubleSide, depthWrite: false }),
    // X-Ray iç yapı materyalleri
    ribWood:  new THREE.MeshStandardMaterial({ color: 0xd9a962, roughness: 0.72, metalness: 0.05 }),
    sparGlow: new THREE.MeshStandardMaterial({ color: 0x38bdf8, emissive: 0x0284c7, emissiveIntensity: 0.55, roughness: 0.3, metalness: 0.5 }),
    lipoPack: new THREE.MeshStandardMaterial({ color: 0xeab308, emissive: 0x854d0e, emissiveIntensity: 0.35, roughness: 0.35 }),
    pixhawk:  new THREE.MeshStandardMaterial({ color: 0x10b981, emissive: 0x047857, emissiveIntensity: 0.45, roughness: 0.35 }),
    servoBox: new THREE.MeshStandardMaterial({ color: 0x2563eb, emissive: 0x1d4ed8, emissiveIntensity: 0.35, roughness: 0.4 }),
  };

  const ctrlHooks = []; // { hinge, fn(ctrl) }

  /* ================= 1) GÖVDE, DETAYLAR & KARBON KUYRUK BORULARI ================= */
  {
    const L = spec.fus.len;
    const hw = spec.fus.w * 0.52, hh = spec.fus.h * 0.52;
    const isFrontProp = spec.propLayout === 'front';
    const isPusher = spec.propLayout === 'pusher';
    const isTwinFus = spec.boomType === 'twin-fuselage';
    const isChined = !!spec.fus.chined;
    const fusZList = isTwinFus ? [spec.fus.boomZ || 0.28, -(spec.fus.boomZ || 0.28)] : [0];
    const N = 32, M = 24;

    const podSec = (u) => {
      let hyTop, hyBot, hz, yC = 0;
      if (u < 0.25) {
        const s = u / 0.25;
        const e = Math.pow(Math.sin(s * Math.PI * 0.5), isChined ? 0.85 : 0.72);
        const noseR = (isFrontProp || isTwinFus) ? 0.022 : 0.009;
        hyTop = noseR + (hh - noseR) * e;
        hyBot = noseR + (hh * 0.82 - noseR) * e;
        hz = noseR + (hw - noseR) * e;
        yC = (isFrontProp || isTwinFus) ? spec.prop.y * (1 - s) : -0.008 * (1 - s);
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

    for (const fzOff of fusZList) {
      const pos = [], uvs = [], idx = [];
      for (let i = 0; i <= N; i++) {
        const u = i / N, s = u * L, cs = podSec(u), x = cgS - s;
        for (let j = 0; j <= M; j++) {
          const a = (j / M) * Math.PI * 2;
          const ca = Math.cos(a), sa = Math.sin(a);
          let yL, zL;
          if (isChined) {
            yL = sa >= 0 ? Math.pow(sa, 1.25) * cs.hyTop : -Math.pow(-sa, 1.35) * cs.hyBot * 0.72;
            zL = Math.sign(ca) * Math.pow(Math.abs(ca), 0.78) * cs.hz * (sa < 0 ? 0.92 : 1.0);
          } else {
            yL = sa >= 0 ? Math.pow(sa, 0.90) * cs.hyTop : -Math.pow(-sa, 0.82) * cs.hyBot;
            zL = ca * cs.hz;
          }
          pos.push(x, cs.yC + yL - cgY, zL + fzOff);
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

      const canS = spec.tailType === 'canard' ? 0.34 : Math.min(L * 0.38, 0.28);
      const canGeo = new THREE.SphereGeometry(hw * 0.76, isChined ? 8 : 22, 12, 0, Math.PI * 2, 0, Math.PI * 0.52);
      canGeo.scale(2.5, isChined ? 0.52 : 0.62, 0.88);
      const canopy = new THREE.Mesh(canGeo, mats.canopy);
      canopy.position.copy(toB(canS, hh * 0.68, fzOff));
      airframe.add(canopy);

      for (const side of [1, -1]) {
        const stripe = new THREE.Mesh(new THREE.BoxGeometry(L * 0.52, 0.006, 0.008), mats.accent);
        stripe.position.copy(toB(L * 0.42, 0.004, fzOff + side * (hw + 0.001)));
        const vent = new THREE.Mesh(new THREE.BoxGeometry(0.055, 0.014, 0.006), mats.carbon);
        vent.position.copy(toB(L * 0.24, -0.012, fzOff + side * (hw * 0.94)));
        airframe.add(stripe, vent);
      }
    }
    if (isTwinFus) {
      const pod = new THREE.Mesh(new THREE.CapsuleGeometry(0.036, 0.22, 8, 16), mats.carbon);
      pod.rotation.z = Math.PI / 2;
      pod.position.copy(toB(spec.wing.rootS + 0.12, -0.024, 0));
      airframe.add(pod);
    }

    // Gimbal EO Kamera Podu, İniş Farı, Beacon & GPS (çift gövdede sağ gövde/merkez pod üzerine tam hizalı!)
    const accZ = isTwinFus ? (spec.fus.boomZ || 0.28) : 0;
    const camPos = isTwinFus
      ? toB(spec.wing.rootS + 0.02, -0.052, 0)
      : ((isPusher || spec.propLayout === 'twin') ? toB(0.08, -(hh * 0.72), 0) : toB(0.22, -(hh * 0.90), 0));
    const gimbalBase = new THREE.Mesh(new THREE.CylinderGeometry(0.016, 0.019, 0.014, 14), mats.carbon);
    gimbalBase.position.copy(camPos).add(new THREE.Vector3(0, 0.014, 0));
    const cam = new THREE.Mesh(new THREE.SphereGeometry(0.020, 16, 12), mats.canopy);
    cam.position.copy(camPos);
    const camRing = new THREE.Mesh(new THREE.TorusGeometry(0.012, 0.0022, 8, 16), mats.accent);
    camRing.rotation.y = Math.PI / 2;
    camRing.position.copy(camPos).add(new THREE.Vector3(0.016, -0.004, 0));
    airframe.add(gimbalBase, cam, camRing);

    const lampPos = toB(0.11, -(hh * 0.62), accZ);
    const lampLens = new THREE.Mesh(new THREE.SphereGeometry(0.008, 10, 8), mats.headlamp);
    lampLens.position.copy(lampPos);
    airframe.add(lampLens);

    const beaconMesh = new THREE.Mesh(new THREE.SphereGeometry(0.007, 10, 8), mats.beacon);
    beaconMesh.position.copy(toB(L * 0.62, -(hh * 0.85), accZ));
    airframe.add(beaconMesh);

    const gpsMast = new THREE.Mesh(new THREE.CylinderGeometry(0.003, 0.003, 0.022, 8), mats.carbon);
    gpsMast.position.copy(toB(L * 0.56, hh * 0.96 + 0.010, accZ));
    const gps = new THREE.Mesh(new THREE.CylinderGeometry(0.018, 0.020, 0.006, 16), mats.carbon);
    gps.position.copy(toB(L * 0.56, hh * 0.96 + 0.022, accZ));
    airframe.add(gpsMast, gps);

    for (const side of [1, -1]) {
      const ant = new THREE.Mesh(new THREE.CylinderGeometry(0.0012, 0.0018, 0.068, 6), mats.carbon);
      ant.position.copy(toB(L * 0.66, hh * 0.85 + 0.024, accZ + side * 0.018));
      ant.rotation.x = side * 0.42;
      airframe.add(ant);
    }

    // Kuyruk boruları (single veya twin — VTOL bom uzantısı dahil!)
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
        const startS = spec.vtol ? spec.vtol.frontS : (wPt.sLE + wPt.chord * 0.35);
        const startY = spec.vtol ? wPt.y + 0.005 : wPt.y;
        const p0 = toB(startS, startY, side * bz);
        const p1 = toB(spec.fus.boomEnd, tailY, side * bz);
        const dv = p1.clone().sub(p0);
        const boom = new THREE.Mesh(new THREE.CylinderGeometry(0.0065, 0.008, dv.length(), 12), mats.carbon);
        boom.position.copy(p0).add(p1).multiplyScalar(0.5);
        boom.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), dv.clone().normalize());
        boom.castShadow = true;
        airframe.add(boom);
      }
    }
  }

  /* ================= 2) KONTROL YÜZEYİ + SERVO HORN YARDIMCISI ================= */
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

    // Mikro servo kontrol boynuzu (horn) + pushrod çubuğu!
    if (addHorn) {
      const horn = new THREE.Mesh(new THREE.BoxGeometry(0.012, 0.016, 0.0025), mats.carbon);
      horn.position.set(-0.008, -0.009, 0);
      const rod = new THREE.Mesh(new THREE.CylinderGeometry(0.001, 0.001, 0.045, 6), mats.metal);
      rod.rotation.z = Math.PI / 2;
      rod.position.set(0.014, -0.014, 0);
      hinge.add(horn, rod);
    }

    pivot.add(hinge); airframe.add(pivot);
    ctrlHooks.push({ hinge, fn });
    return hinge;
  }

  /* ================= 3) ANA KANAT + FLAPLAR + AİLERON + LİVERY + PİTOT ================= */
  const foil = spec.wing.foil || [0.022, 0.40, 0.11];
  const wingProf = nacaProfile(foil[0], foil[1], foil[2], 20);
  const symProf  = nacaProfile(0, 0, 0.09, 16);
  const isBWB = spec.tailType === 'tailless';
  const hasFlaps = spec.hasFlaps !== false && !isBWB;
  const badgeTex = makeWingBadgeTex(spec.code || 'TF-01', col.accent);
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

    // Hücum kenarı karbon koruma çizgisi
    const lePts = wSecs.slice(2).map(sc => sc.le.clone().add(new THREE.Vector3(0.002, 0, 0)));
    airframe.add(new THREE.Mesh(new THREE.TubeGeometry(new THREE.CatmullRomCurve3(lePts), 24, 0.0036, 6, false), mats.carbon));

    // Kanat üstü yüksek görünürlük bandı
    const pb1 = wingStation(0.56, spec), pb2 = wingStation(0.70, spec);
    const band = new THREE.Mesh(new THREE.BoxGeometry(0.042, 0.003, Math.abs(pb2.z - pb1.z)), mats.accent);
    band.position.copy(toB((pb1.sLE + pb2.sLE) * 0.5 + pb1.chord * 0.35, (pb1.y + pb2.y) * 0.5 + foil[2] * pb1.chord * 0.72, side * (pb1.z + pb2.z) * 0.5));
    airframe.add(band);

    // Kanat üstü Türk Bayrağı & TEKNOFEST Filo Kodu plakası (her iki kanatta düz okunur!)
    const pDec = wingStation(0.36, spec);
    const decW = Math.min(0.22, spec.wing.halfSpan * 0.24);
    const decH = Math.min(0.11, pDec.chord * 0.48);
    const decal = new THREE.Mesh(new THREE.PlaneGeometry(decW, decH), badgeMat);
    decal.rotation.x = -Math.PI / 2;
    decal.rotation.z = Math.PI / 2;
    decal.position.copy(toB(pDec.sLE + pDec.chord * 0.42, pDec.y + foil[2] * pDec.chord * 0.74 + 0.003, side * pDec.z));
    airframe.add(decal);

    // Sağ kanatta metal Pitot-Statik hız sensörü tüpü!
    if (side > 0) {
      const pPit = wingStation(0.32, spec);
      const pitot = new THREE.Mesh(new THREE.CylinderGeometry(0.0018, 0.0024, 0.072, 8), mats.metal);
      pitot.rotation.z = Math.PI / 2;
      pitot.position.copy(toB(pPit.sLE - 0.032, pPit.y - 0.004, pPit.z));
      const pTip = new THREE.Mesh(new THREE.CylinderGeometry(0.0024, 0.0024, 0.010, 8), mats.accent);
      pTip.rotation.z = Math.PI / 2;
      pTip.position.copy(toB(pPit.sLE - 0.066, pPit.y - 0.004, pPit.z));
      airframe.add(pitot, pTip);
    }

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

    // 3A) Hareketli İç Kanat Flapları (0° / 15° / 35°!)
    if (hasFlaps) {
      const fp1 = wingStation(0.14, spec), fp2 = wingStation(0.42, spec);
      const fv1 = toB(fp1.sLE + fp1.chord * 0.75, fp1.y, side * fp1.z);
      const fv2 = toB(fp2.sLE + fp2.chord * 0.75, fp2.y, side * fp2.z);
      addControlSurface({
        pA: side > 0 ? fv1 : fv2, pB: side > 0 ? fv2 : fv1,
        chordA: fp1.chord * 0.24, chordB: fp2.chord * 0.24, thick: 0.007, mat: mats.flap,
        normalRef: new THREE.Vector3(0, 1, -side * 0.05).normalize(),
        addHorn: true,
        fn: (c) => (c.flap || 0) * 0.62,
      });
    }

    // 3B) Hareketli Dış Kanatçık (Aileron veya Uçan Kanat Elevon!)
    const t0 = isBWB ? 0.36 : 0.45, t1 = 0.94;
    const p1 = wingStation(t0, spec), p2 = wingStation(t1, spec);
    const v1 = toB(p1.sLE + p1.chord * 0.74, p1.y, side * p1.z);
    const v2 = toB(p2.sLE + p2.chord * 0.74, p2.y, side * p2.z);
    addControlSurface({
      pA: side > 0 ? v1 : v2, pB: side > 0 ? v2 : v1,
      chordA: p1.chord * 0.24, chordB: p2.chord * 0.24, thick: 0.007, mat: mats.ctrl,
      normalRef: new THREE.Vector3(0, 1, -side * 0.06).normalize(),
      addHorn: true,
      fn: isBWB
        ? (c) => (-c.pitch - side * c.roll * 0.9) * 0.42
        : (c) => (-side * c.roll) * 0.42,
    });

    // 3C) Winglet + Navigasyon & Çakar Strobe LED'leri
    const tip = wingStation(1.0, spec);
    const wl = spec.winglet;
    let ledPos, strobePos;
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
      const lp = wCurve.getPoint(0.45), sp = wCurve.getPoint(0.75);
      ledPos = toB(lp.x + 0.015, lp.y, lp.z + side * 0.005);
      strobePos = toB(sp.x + 0.02, sp.y, sp.z + side * 0.006);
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
      ledPos = toB(tip.sLE + 0.02, tip.y + wl.h * 0.4, side * (tip.z + 0.009));
      strobePos = toB(tip.sLE + 0.05, tip.y + wl.h * 0.85, side * (tip.z + 0.010));
    } else {
      ledPos = toB(tip.sLE + 0.03, tip.y, side * (tip.z + 0.006));
      strobePos = toB(tip.sLE + tip.chord * 0.55, tip.y, side * (tip.z + 0.008));
    }
    const led = new THREE.Mesh(new THREE.SphereGeometry(0.0075, 10, 8), side < 0 ? mats.navRed : mats.navGreen);
    led.position.copy(ledPos);
    const strobe = new THREE.Mesh(new THREE.SphereGeometry(0.0065, 8, 6), mats.strobe);
    strobe.position.copy(strobePos);
    airframe.add(led, strobe);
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
          addHorn: true,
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
          fn: (c) => c.pitch * 0.42,
        });
      }
    } else if (tt === 'box-wing') {
      const tipBot = wingStation(1.0, spec);
      const yTipTop = tipBot.y + (spec.wing.boxHeight || 0.24);
      for (const side of [1, -1]) {
        const secs = [];
        for (let i = 0; i <= 10; i++) {
          const u = i / 10;
          secs.push({
            le: toB(tl.rootS + (tipBot.sLE - tl.rootS) * u, tl.rootY + (yTipTop - tl.rootY) * u, side * spec.wing.halfSpan * u),
            chord: tl.rootC + (tl.tipC - tl.rootC) * u, normal: new THREE.Vector3(0, 1, 0), prof: wingProf, twist: tl.inc,
          });
        }
        airframe.add(loftRibbon(secs, mats.wing, { capStart: true, capEnd: true }));

        const joinSecs = [];
        for (let i = 0; i <= 6; i++) {
          const u = i / 6;
          joinSecs.push({
            le: toB(tipBot.sLE, tipBot.y + (yTipTop - tipBot.y) * u, side * spec.wing.halfSpan),
            chord: tipBot.chord + (tl.tipC - tipBot.chord) * u, normal: new THREE.Vector3(0, 0, 1), prof: symProf, twist: 0,
          });
        }
        airframe.add(loftRibbon(joinSecs, mats.carbon, { capStart: true, capEnd: true }));

        const v1 = toB(tl.rootS + tl.rootC * 0.72, tl.rootY, side * spec.wing.halfSpan * 0.08);
        const v2 = toB(tl.rootS + (tipBot.sLE - tl.rootS) * 0.50 + (tl.rootC + tl.tipC) * 0.36, (tl.rootY + yTipTop) * 0.5, side * spec.wing.halfSpan * 0.50);
        addControlSurface({
          pA: side > 0 ? v1 : v2, pB: side > 0 ? v2 : v1,
          chordA: tl.rootC * 0.26, chordB: tl.tipC * 0.26, thick: 0.007, mat: mats.accent,
          normalRef: new THREE.Vector3(0, 1, 0), addHorn: true,
          fn: (c) => -c.pitch * 0.42,
        });
      }
      const fSecs = [];
      for (let i = 0; i <= 5; i++) {
        const u = i / 5;
        fSecs.push({
          le: toB(tl.finS + 0.03 * u, (spec.fus.yTail || 0.02) + tl.finH * u, 0),
          chord: tl.finC * (1 - 0.20 * u), normal: new THREE.Vector3(0, 0, 1), prof: symProf, twist: 0,
        });
      }
      airframe.add(loftRibbon(fSecs, mats.body, { capStart: true, capEnd: true }));
      addControlSurface({
        pA: toB(tl.finS + tl.finC * 0.72, (spec.fus.yTail || 0.02) + 0.015, 0),
        pB: toB(tl.finS + 0.03 + tl.finC * 0.56, (spec.fus.yTail || 0.02) + tl.finH * 0.92, 0),
        chordA: tl.finC * 0.28, chordB: tl.finC * 0.22, thick: 0.007, mat: mats.accent,
        normalRef: new THREE.Vector3(0, 0, 1), fn: (c) => c.yaw * 0.42,
      });
    } else {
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
          addHorn: side > 0,
          fn: (c) => -c.pitch * 0.42,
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

  /* ================= 5) PERVANE, BAKIR SARGILI FIRÇASIZ MOTOR, EDF JET, TİLT-ROTOR & VTOL ================= */
  const propGroups = [];
  const vtolRotors = [];
  const tiltPods = [];
  let edfGlowMat = null;

  function buildPropAt(posVec, dirSign, spinSign, parentGrp = airframe) {
    const pg = new THREE.Group();
    pg.position.copy(posVec);

    const stator = new THREE.Mesh(new THREE.CylinderGeometry(0.017, 0.017, 0.022, 16), mats.copper);
    stator.rotation.z = Math.PI / 2;
    stator.position.copy(posVec).add(new THREE.Vector3(-dirSign * 0.024, 0, 0));
    const bell = new THREE.Mesh(new THREE.CylinderGeometry(0.020, 0.022, 0.018, 20), mats.carbon);
    bell.rotation.z = Math.PI / 2;
    bell.position.copy(posVec).add(new THREE.Vector3(-dirSign * 0.014, 0, 0));
    parentGrp.add(stator, bell);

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
    parentGrp.add(pg);
    propGroups.push({ pg, spinSign });
  }

  if (spec.propLayout === 'front') {
    buildPropAt(toB(spec.prop.s, spec.prop.y, 0), 1, 1);
  } else if (spec.propLayout === 'pusher') {
    buildPropAt(toB(spec.prop.s, spec.prop.y, 0), -1, 1);
  } else if (spec.propLayout === 'twin') {
    for (const side of [1, -1]) {
      const zM = side * spec.prop.zTwin;
      if (spec.boomType !== 'twin-fuselage') {
        const nac = new THREE.Mesh(new THREE.CapsuleGeometry(0.024, 0.14, 8, 16), mats.body);
        nac.rotation.z = Math.PI / 2;
        nac.position.copy(toB(spec.prop.s + 0.09, spec.prop.y, zM));
        airframe.add(nac);
      }
      buildPropAt(toB(spec.prop.s, spec.prop.y, zM), 1, side);
    }
  } else if (spec.propLayout === 'edf') {
    const ep = toB(spec.prop.s, spec.prop.y, 0);
    const pylon = new THREE.Mesh(new THREE.BoxGeometry(0.16, 0.055, 0.022), mats.carbon);
    pylon.position.copy(ep).add(new THREE.Vector3(0, -0.042, 0));
    const duct = new THREE.Mesh(new THREE.CylinderGeometry(0.044, 0.046, 0.22, 24, 1, true), mats.body);
    duct.rotation.z = Math.PI / 2; duct.position.copy(ep);
    const ductInMat = mats.carbon.clone(); ductInMat.side = THREE.BackSide;
    const ductIn = new THREE.Mesh(new THREE.CylinderGeometry(0.040, 0.042, 0.215, 24, 1, true), ductInMat);
    ductIn.rotation.z = Math.PI / 2; ductIn.position.copy(ep);
    const intakeLip = new THREE.Mesh(new THREE.TorusGeometry(0.044, 0.005, 10, 24), mats.metal);
    intakeLip.rotation.y = Math.PI / 2; intakeLip.position.copy(ep).add(new THREE.Vector3(0.11, 0, 0));
    const nozzle = new THREE.Mesh(new THREE.CylinderGeometry(0.034, 0.043, 0.065, 22, 1, true), mats.carbon);
    nozzle.rotation.z = Math.PI / 2; nozzle.position.copy(ep).add(new THREE.Vector3(-0.14, 0, 0));
    const fanG = new THREE.Group(); fanG.position.copy(ep).add(new THREE.Vector3(0.04, 0, 0));
    fanG.add(new THREE.Mesh(new THREE.SphereGeometry(0.014, 12, 8), mats.metal));
    for (let k = 0; k < 12; k++) {
      const bl = new THREE.Mesh(new THREE.BoxGeometry(0.004, 0.036, 0.011), mats.prop);
      const ang = (k * Math.PI * 2) / 12;
      bl.position.set(0, Math.cos(ang) * 0.021, Math.sin(ang) * 0.021);
      bl.rotation.x = ang; bl.rotation.y = 0.45;
      fanG.add(bl);
    }
    propGroups.push({ pg: fanG, spinSign: 1 });
    edfGlowMat = new THREE.MeshBasicMaterial({ color: 0x38bdf8, transparent: true, opacity: 0.0, side: THREE.DoubleSide, depthWrite: false });
    const exhaust = new THREE.Mesh(new THREE.ConeGeometry(0.028, 0.24, 16, 1, true), edfGlowMat);
    exhaust.rotation.z = Math.PI / 2;
    exhaust.position.copy(ep).add(new THREE.Vector3(-0.27, 0, 0));
    airframe.add(pylon, duct, ductIn, intakeLip, nozzle, fanG, exhaust);
  } else if (spec.propLayout === 'tilt-rotor') {
    for (const side of [1, -1]) {
      const zM = side * spec.prop.zTwin;
      const pivotPos = toB(spec.prop.s + 0.06, spec.prop.y, zM);
      const hubMount = new THREE.Mesh(new THREE.CylinderGeometry(0.016, 0.016, 0.035, 12), mats.carbon);
      hubMount.rotation.x = Math.PI / 2; hubMount.position.copy(pivotPos);
      airframe.add(hubMount);

      const tiltGrp = new THREE.Group();
      tiltGrp.position.copy(pivotPos);
      const podShell = new THREE.Mesh(new THREE.CapsuleGeometry(0.022, 0.10, 8, 16), mats.body);
      podShell.rotation.z = Math.PI / 2;
      const podStripe = new THREE.Mesh(new THREE.TorusGeometry(0.0225, 0.0025, 8, 16), mats.accent);
      podStripe.rotation.y = Math.PI / 2;
      tiltGrp.add(podShell, podStripe);
      buildPropAt(new THREE.Vector3(0.072, 0, 0), 1, side, tiltGrp);
      airframe.add(tiltGrp);
      tiltPods.push(tiltGrp);
    }
  }

  if (spec.vtol) {
    const vt = spec.vtol;
    const coords = vt.isTiltRotor
      ? [[vt.rearS, 0, 1]]
      : [
          [vt.frontS,  vt.boomZ,  1],
          [vt.frontS, -vt.boomZ, -1],
          [vt.rearS,   vt.boomZ, -1],
          [vt.rearS,  -vt.boomZ,  1],
        ];
    for (const [rs, rz, spin] of coords) {
      const mp = toB(rs, vt.rotorY, rz);
      const mount = new THREE.Mesh(new THREE.CylinderGeometry(0.015, 0.018, 0.026, 14), mats.carbon);
      mount.position.copy(mp).add(new THREE.Vector3(0, -0.020, 0));
      const coil = new THREE.Mesh(new THREE.CylinderGeometry(0.014, 0.014, 0.012, 12), mats.copper);
      coil.position.copy(mp).add(new THREE.Vector3(0, -0.012, 0));
      const mRing = new THREE.Mesh(new THREE.TorusGeometry(0.016, 0.0022, 6, 14), mats.accent);
      mRing.rotation.x = Math.PI / 2; mRing.position.copy(mp).add(new THREE.Vector3(0, -0.008, 0));
      airframe.add(mount, coil, mRing);

      const rg = new THREE.Group();
      rg.position.copy(mp);
      const hub = new THREE.Mesh(new THREE.ConeGeometry(0.011, 0.018, 12), mats.metal);
      hub.position.y = 0.008; rg.add(hub);
      const rV = vt.isTiltRotor ? vt.rotorD * 0.40 : vt.rotorD * 0.5;
      for (const ang of [0, Math.PI]) {
        const blade = new THREE.Mesh(new THREE.BoxGeometry(rV * 0.94, 0.0028, 0.018), mats.prop);
        blade.position.set(Math.cos(ang) * rV * 0.48, 0.003, Math.sin(ang) * rV * 0.48);
        blade.rotation.y = -ang;
        blade.rotation.x = 0.16 * spin;
        rg.add(blade);
      }
      const vBlur = new THREE.Mesh(new THREE.CircleGeometry(rV * 0.98, 24), mats.vtolBlur);
      vBlur.rotation.x = -Math.PI / 2; vBlur.position.y = 0.004;
      rg.add(vBlur);
      airframe.add(rg);
      vtolRotors.push({ rg, spin });
    }
  }

  /* ================= 6) İNİŞ TAKIMI, FAYDALI YÜK & GECE FAR IŞIĞI ================= */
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
  const noseLen = (gg.h + 0.004) - wheelR - 0.034;
  if (spec.boomType === 'twin-fuselage') {
    const bz = spec.fus.boomZ || 0.28;
    noseGearPivot.position.copy(toB(gg.noseS, -0.034, 0));
    for (const side of [1, -1]) {
      const nStrut = new THREE.Mesh(new THREE.CylinderGeometry(0.0034, 0.004, Math.max(0.04, noseLen), 8), mats.carbon);
      nStrut.position.set(0, -noseLen * 0.5, side * bz);
      const nWheel = makeWheel(wheelR * 0.85); nWheel.position.set(0, -noseLen, side * bz);
      noseGearPivot.add(nStrut, nWheel);
    }
  } else {
    noseGearPivot.position.copy(toB(gg.noseS, -0.034, 0));
    const nStrut = new THREE.Mesh(new THREE.CylinderGeometry(0.0034, 0.004, Math.max(0.04, noseLen), 8), mats.carbon);
    nStrut.position.set(0, -noseLen * 0.5, 0);
    const nWheel = makeWheel(wheelR * 0.85); nWheel.position.set(0, -noseLen, 0);
    noseGearPivot.add(nStrut, nWheel);
  }
  airframe.add(noseGearPivot);

  const payloadMesh = new THREE.Group();
  payloadMesh.position.copy(toB(spec.payload.s, -spec.fus.h * 0.48, 0));
  const podBody = new THREE.Mesh(new THREE.CapsuleGeometry(0.016, 0.068, 8, 12), mats.payload);
  podBody.rotation.z = Math.PI / 2;
  const podBand = new THREE.Mesh(new THREE.CylinderGeometry(0.017, 0.017, 0.014, 12), mats.accent);
  podBand.rotation.z = Math.PI / 2;
  payloadMesh.add(podBody, podBand);
  airframe.add(payloadMesh);

  // Gece uçuşu iniş farı SpotLight (sadece gece modunda aktif)
  const landingLight = new THREE.SpotLight(0xfffbeb, 0, 120, Math.PI * 0.24, 0.55, 1.2);
  landingLight.position.copy(toB(0.10, -spec.fus.h * 0.35, 0));
  const lightTgt = new THREE.Object3D();
  lightTgt.position.copy(toB(-18, -5.5, 0));
  root.add(landingLight, lightTgt);
  landingLight.target = lightTgt;

  /* ================= 7) X-RAY İÇ İSKELET (KARBON SPAR, RİBLER, LİPO, PİXHAWK, SERVO) ================= */
  const xrayGroup = new THREE.Group();
  xrayGroup.name = 'XRayInternals';
  xrayGroup.visible = false;
  root.add(xrayGroup);

  {
    // 7A) Ana Karbon Kanat Spar Borusu (her iki kanatta kök -> %92 açıklık) + Çapraz Burulma Sparı
    for (const side of [1, -1]) {
      const sparPts = [];
      for (let i = 0; i <= 12; i++) {
        const t = (i / 12) * 0.94;
        const st = wingStation(t, spec);
        sparPts.push(toB(st.sLE + st.chord * 0.28, st.y, side * st.z));
      }
      const sparCurve = new THREE.CatmullRomCurve3(sparPts);
      xrayGroup.add(new THREE.Mesh(new THREE.TubeGeometry(sparCurve, 22, 0.0055, 8, false), mats.sparGlow));

      // Arka yardımcı spar
      const aftPts = [];
      for (let i = 0; i <= 8; i++) {
        const t = (i / 8) * 0.88;
        const st = wingStation(t, spec);
        aftPts.push(toB(st.sLE + st.chord * 0.64, st.y, side * st.z));
      }
      xrayGroup.add(new THREE.Mesh(new THREE.TubeGeometry(new THREE.CatmullRomCurve3(aftPts), 14, 0.0032, 6, false), mats.sparGlow));

      // 7B) Lazer Kesim NACA Kanat Sinirleri (Ribs — her kanatta 8 adet!)
      for (let r = 1; r <= 8; r++) {
        const t = (r / 8.6);
        const st = wingStation(t, spec);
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

      // 7C) Kanat İçi Dijital Servolar (Aileron + Flap)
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

    // 7D) Gövde İçi Karbon Omurga + Hareketli LiPo Batarya Bloğu (tam model.battS konumunda!)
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

    // 7E) Pixhawk Uçuş Kontrolcüsü + ESC + Alıcı
    const px = new THREE.Mesh(new THREE.BoxGeometry(0.072, 0.016, 0.044), mats.pixhawk);
    px.position.copy(toB(spec.wing.rootS + 0.08, 0.018, 0));
    const esc = new THREE.Mesh(new THREE.BoxGeometry(0.048, 0.012, 0.026), mats.accent);
    esc.position.copy(toB(spec.propLayout === 'pusher' ? spec.fus.len * 0.72 : 0.13, -0.012, 0));
    xrayGroup.add(px, esc);

    // 7F) X-Ray CG (Cyan) ve NP (Kırmızı) 3B Referans Halkaları
    const cgRing = new THREE.Mesh(new THREE.TorusGeometry(0.042, 0.003, 8, 24), new THREE.MeshBasicMaterial({ color: 0x22d3ee }));
    cgRing.rotation.x = Math.PI / 2;
    const npRing = new THREE.Mesh(new THREE.TorusGeometry(0.036, 0.003, 8, 24), new THREE.MeshBasicMaterial({ color: 0xf43f5e }));
    npRing.rotation.x = Math.PI / 2;
    npRing.position.set(cgS - model.stab.sNP, 0, 0);
    xrayGroup.add(cgRing, npRing);
  }

  /* ================= 8) CANLI AERODİNAMİK VEKTÖRLER & CG/NP ================= */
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

  let strobeClock = 0;
  function updateVisuals(simState, dt, isNight = false) {
    const info = simState.info;
    const ctrl = info.ctrl || { pitch: 0, roll: 0, yaw: 0, thr: 0, flap: 0 };
    const fwdActive = (simState.vtolBlend > 0.7 && !spec.vtol?.isTiltRotor) ? 0 : Math.max(ctrl.thr, spec.vtol?.isTiltRotor ? (simState.vtolThr || 0) : 0);
    const rpm = (fwdActive < 0.02 && (info.V || 0) < 2 ? 0 : (spec.isEdfJet ? 45 : 18)) + fwdActive * (spec.isEdfJet ? 440 : 270) + Math.min(info.V || 0, 28) * 2.5;
    for (const p of propGroups) p.pg.rotation.x += dt * rpm * p.spinSign;
    mats.propBlur.opacity = Math.min(0.26, Math.max(0, (fwdActive - 0.10) * 0.30));

    if (tiltPods.length) {
      const ang = simState.tiltAngle || 0;
      for (const tp of tiltPods) tp.rotation.z = ang;
    }
    if (edfGlowMat) {
      edfGlowMat.opacity = Math.max(0, (ctrl.thr - 0.15) * 0.52);
    }

    // VTOL 4 dikey rotor animasyonu (hover'da hızlı, sabit kanat seyirde rüzgâra park!)
    if (vtolRotors.length) {
      const vThr = simState.vtolThr || 0;
      const vSpin = simState.vtolBlend > 0.04 ? (28 + vThr * 240) : 0;
      for (const vr of vtolRotors) {
        if (vSpin > 0) vr.rg.rotation.y += dt * vSpin * vr.spin;
        else vr.rg.rotation.y += (0 - ((vr.rg.rotation.y % Math.PI + Math.PI) % Math.PI)) * Math.min(1, dt * 6);
      }
      mats.vtolBlur.opacity = simState.vtolBlend > 0.04 ? Math.min(0.32, 0.06 + vThr * 0.28) : 0;
    }

    // Çakarlı havacılık strobe (çift flaş / 1.4 sn) & gövde altı kırmızı beacon
    strobeClock += dt;
    const cyc = strobeClock % 1.4;
    const flash = (cyc < 0.07) || (cyc > 0.15 && cyc < 0.22);
    mats.strobe.emissiveIntensity = flash ? 6.5 : 0.15;
    mats.beacon.emissiveIntensity = 0.4 + 3.2 * Math.max(0, Math.sin(strobeClock * 4.5));
    mats.navRed.emissiveIntensity = isNight ? 4.5 : 2.2;
    mats.navGreen.emissiveIntensity = isNight ? 4.5 : 2.2;
    landingLight.intensity = isNight ? 18.0 : 0.0;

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
      if (o.isMesh && o.material && o.material !== mats.propBlur && o.material !== mats.vtolBlur && 'wireframe' in o.material) {
        o.material.wireframe = on;
      }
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
  const gimbalLocalPos = (spec.propLayout === 'pusher' || spec.propLayout === 'twin')
    ? toB(0.08, -(spec.fus.h * 0.45), 0)
    : toB(0.22, -(spec.fus.h * 0.56), 0);

  return { root, airframe, aeroGroup, xrayGroup, tipL, tipR, gimbalLocalPos, updateVisuals, setWireframe, setXRay };
}
