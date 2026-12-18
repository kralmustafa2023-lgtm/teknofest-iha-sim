// Gerçekçi Anadolu Vadisi Arazisi, Katmanlı Çam & Meşe Ormanı, Göl, TEKNOFEST Havaalanı,
// VTOL Helipad, Pnömatik Katapult, 3 Aşamalı Görev Parkuru, Gündüz/Gün Batımı/Gece Atmosferi,
// Termik Yükseliciler ve Lastik/Kırım/Darbe Parçacık Sistemi (60 FPS optimize)
import * as THREE from 'three';

/* ---------------- PROSEDÜREL ARAZİ YÜKSEKLİĞİ ---------------- */
function hash2(ix, iz) {
  const n = Math.sin(ix * 127.1 + iz * 311.7) * 43758.5453123;
  return n - Math.floor(n);
}
function vnoise(x, z) {
  const ix = Math.floor(x), iz = Math.floor(z);
  const fx = x - ix, fz = z - iz;
  const ux = fx * fx * (3 - 2 * fx), uz = fz * fz * (3 - 2 * fz);
  const a = hash2(ix, iz), b = hash2(ix + 1, iz);
  const c = hash2(ix, iz + 1), d = hash2(ix + 1, iz + 1);
  return a + (b - a) * ux + (c - a) * uz + (a - b - c + d) * ux * uz;
}
function fbm(x, z, oct = 4) {
  let v = 0, amp = 0.5, freq = 1;
  for (let i = 0; i < oct; i++) {
    v += amp * vnoise(x * freq, z * freq);
    freq *= 2.04; amp *= 0.48;
  }
  return v;
}
function ridge(x, z) {
  let v = 0, amp = 0.55, freq = 1;
  for (let i = 0; i < 4; i++) {
    const n = 1.0 - Math.abs(vnoise(x * freq, z * freq) * 2.0 - 1.0);
    v += amp * n * n;
    freq *= 2.1; amp *= 0.46;
  }
  return v;
}

export function terrainHeight(x, z) {
  const dx = Math.max(0, Math.abs(x) - 215);
  const dz = Math.max(0, Math.abs(z) - 185);
  const d = Math.hypot(dx, dz);
  if (d <= 0) return 0;
  const lakeD = Math.hypot(x - 460, z - 360);
  if (lakeD < 225) {
    const lt = Math.max(0, 1 - lakeD / 225);
    const flatBlend = Math.min(1, d / 260);
    return Math.max(-6, fbm(x * 0.002, z * 0.002, 3) * 18 * flatBlend - lt * lt * 14);
  }
  const t = Math.min(1, d / 780);
  const smooth = t * t * (3 - 2 * t);
  const hills = fbm(x * 0.0014 + 3.1, z * 0.0014 - 1.7, 4) * 95;
  const peaks = ridge(x * 0.00095 - 2.4, z * 0.00095 + 4.2) * 330;
  const distFactor = Math.min(1, Math.max(0, (d - 150) / 920));
  return smooth * (hills + peaks * distFactor * distFactor);
}

/* ---------------- PROSEDÜREL DOKULAR ---------------- */
function makeGroundDetailTexture() {
  const c = document.createElement('canvas');
  c.width = 512; c.height = 512;
  const ctx = c.getContext('2d');
  ctx.fillStyle = '#dcdcdc'; ctx.fillRect(0, 0, 512, 512);
  for (let i = 0; i < 16000; i++) {
    const v = 185 + Math.floor(Math.random() * 68);
    ctx.fillStyle = `rgb(${v},${v + 2},${v - 2})`;
    ctx.fillRect(Math.random() * 512, Math.random() * 512, 2 + Math.random() * 4, 2 + Math.random() * 4);
  }
  ctx.strokeStyle = 'rgba(130,145,120,0.22)'; ctx.lineWidth = 1;
  for (let i = 0; i < 1800; i++) {
    const x = Math.random() * 512, y = Math.random() * 512;
    ctx.beginPath(); ctx.moveTo(x, y); ctx.lineTo(x + (Math.random() - 0.5) * 6, y - 4 - Math.random() * 6); ctx.stroke();
  }
  const tex = new THREE.CanvasTexture(c);
  tex.wrapS = tex.wrapT = THREE.RepeatWrapping; tex.repeat.set(170, 170);
  tex.anisotropy = 8; tex.colorSpace = THREE.SRGBColorSpace;
  return tex;
}

function makeBarkTexture() {
  const c = document.createElement('canvas');
  c.width = 128; c.height = 128;
  const ctx = c.getContext('2d');
  ctx.fillStyle = '#4e392a'; ctx.fillRect(0, 0, 128, 128);
  for (let i = 0; i < 420; i++) {
    ctx.fillStyle = Math.random() > 0.5 ? '#3a291d' : '#634a38';
    ctx.fillRect(Math.random() * 128, Math.random() * 128, 2 + Math.random() * 3, 12 + Math.random() * 24);
  }
  const tex = new THREE.CanvasTexture(c);
  tex.wrapS = tex.wrapT = THREE.RepeatWrapping; tex.colorSpace = THREE.SRGBColorSpace;
  return tex;
}

function makeFoliageTexture() {
  const c = document.createElement('canvas');
  c.width = 128; c.height = 128;
  const ctx = c.getContext('2d');
  ctx.fillStyle = '#c8d4c2'; ctx.fillRect(0, 0, 128, 128);
  for (let i = 0; i < 1400; i++) {
    const v = 135 + Math.floor(Math.random() * 115);
    ctx.fillStyle = `rgb(${v - 10},${v + 8},${v - 14})`;
    ctx.beginPath(); ctx.arc(Math.random() * 128, Math.random() * 128, 2 + Math.random() * 4, 0, Math.PI * 2); ctx.fill();
  }
  const tex = new THREE.CanvasTexture(c);
  tex.wrapS = tex.wrapT = THREE.RepeatWrapping; tex.repeat.set(2, 2); tex.colorSpace = THREE.SRGBColorSpace;
  return tex;
}

function makeRunwayTexture() {
  const c = document.createElement('canvas');
  c.width = 512; c.height = 2048;
  const ctx = c.getContext('2d');
  ctx.fillStyle = '#272c32'; ctx.fillRect(0, 0, 512, 2048);
  for (let i = 0; i < 8500; i++) {
    const v = 30 + Math.floor(Math.random() * 26);
    ctx.fillStyle = `rgb(${v},${v + 2},${v + 4})`;
    ctx.fillRect(Math.random() * 512, Math.random() * 2048, 2, 3);
  }
  const skidGrad = ctx.createLinearGradient(0, 260, 0, 620);
  skidGrad.addColorStop(0, 'rgba(10,12,14,0)');
  skidGrad.addColorStop(0.4, 'rgba(10,12,14,0.40)');
  skidGrad.addColorStop(1, 'rgba(10,12,14,0)');
  ctx.fillStyle = skidGrad;
  ctx.fillRect(150, 260, 212, 360); ctx.fillRect(150, 1420, 212, 360);

  ctx.fillStyle = '#e2e8f0';
  ctx.fillRect(22, 0, 9, 2048); ctx.fillRect(481, 0, 9, 2048);
  for (let k = 0; k < 6; k++) {
    const x = 58 + k * 71;
    ctx.fillRect(x, 32, 40, 108); ctx.fillRect(x, 2048 - 140, 40, 108);
  }
  ctx.fillStyle = '#f1f5f9'; ctx.font = 'bold 90px ui-monospace, monospace'; ctx.textAlign = 'center';
  ctx.fillText('09', 256, 245);
  ctx.save(); ctx.translate(256, 2048 - 245); ctx.rotate(Math.PI); ctx.fillText('27', 0, 0); ctx.restore();
  ctx.fillRect(102, 410, 44, 150); ctx.fillRect(366, 410, 44, 150);
  ctx.fillRect(102, 1488, 44, 150); ctx.fillRect(366, 1488, 44, 150);
  for (let y = 320; y < 1720; y += 112) ctx.fillRect(249, y, 14, 62);

  const tex = new THREE.CanvasTexture(c);
  tex.anisotropy = 8; tex.colorSpace = THREE.SRGBColorSpace;
  return tex;
}

function makeHelipadTexture() {
  const c = document.createElement('canvas'); c.width = 512; c.height = 512;
  const ctx = c.getContext('2d');
  ctx.fillStyle = '#2d353e'; ctx.fillRect(0, 0, 512, 512);
  ctx.strokeStyle = '#f59e0b'; ctx.lineWidth = 18;
  ctx.strokeRect(20, 20, 472, 472);
  ctx.beginPath(); ctx.arc(256, 256, 175, 0, Math.PI * 2); ctx.stroke();
  ctx.fillStyle = '#f8fafc';
  ctx.fillRect(164, 130, 36, 252);
  ctx.fillRect(312, 130, 36, 252);
  ctx.fillRect(164, 238, 184, 36);
  ctx.fillStyle = '#38bdf8'; ctx.font = 'bold 28px ui-monospace, monospace'; ctx.textAlign = 'center';
  ctx.fillText('VTOL PAD · 01', 256, 466);
  const tex = new THREE.CanvasTexture(c); tex.colorSpace = THREE.SRGBColorSpace; return tex;
}

function makeTargetTexture() {
  const c = document.createElement('canvas'); c.width = 512; c.height = 512;
  const ctx = c.getContext('2d');
  ctx.fillStyle = 'rgba(42,48,54,0.55)';
  ctx.beginPath(); ctx.arc(256, 256, 250, 0, Math.PI * 2); ctx.fill();
  const rings = [[238, '#b91c1c'], [182, '#e2e8f0'], [128, '#dc2626'], [74, '#f8fafc'], [28, '#f59e0b']];
  for (const [r, col] of rings) { ctx.beginPath(); ctx.arc(256, 256, r, 0, Math.PI * 2); ctx.fillStyle = col; ctx.fill(); }
  ctx.strokeStyle = 'rgba(15,23,42,0.7)'; ctx.lineWidth = 4;
  ctx.beginPath(); ctx.moveTo(256, 18); ctx.lineTo(256, 494); ctx.moveTo(18, 256); ctx.lineTo(494, 256); ctx.stroke();
  const tex = new THREE.CanvasTexture(c); tex.colorSpace = THREE.SRGBColorSpace; return tex;
}

function makeBannerTexture() {
  const c = document.createElement('canvas'); c.width = 512; c.height = 128;
  const ctx = c.getContext('2d');
  ctx.fillStyle = '#0f172a'; ctx.fillRect(0, 0, 512, 128);
  ctx.fillStyle = '#f59e0b'; ctx.fillRect(0, 0, 512, 8); ctx.fillRect(0, 120, 512, 8);
  ctx.fillStyle = '#f8fafc'; ctx.font = 'bold 34px system-ui, sans-serif'; ctx.textAlign = 'center';
  ctx.fillText('TEKNOFEST İHA TEST PİSTİ', 256, 58);
  ctx.fillStyle = '#38bdf8'; ctx.font = '600 19px ui-monospace, monospace';
  ctx.fillText('11 MODEL FİLO · VTOL · OTONOM GÖREV', 256, 96);
  const tex = new THREE.CanvasTexture(c); tex.colorSpace = THREE.SRGBColorSpace; return tex;
}

function makeHazardTexture() {
  const c = document.createElement('canvas'); c.width = 128; c.height = 128;
  const ctx = c.getContext('2d');
  ctx.fillStyle = '#eab308'; ctx.fillRect(0, 0, 128, 128); ctx.fillStyle = '#18181b';
  for (let i = -128; i < 256; i += 32) {
    ctx.beginPath(); ctx.moveTo(i, 0); ctx.lineTo(i + 16, 0); ctx.lineTo(i + 144, 128); ctx.lineTo(i + 128, 128); ctx.closePath(); ctx.fill();
  }
  const tex = new THREE.CanvasTexture(c); tex.wrapS = tex.wrapT = THREE.RepeatWrapping; tex.repeat.set(4, 1);
  tex.colorSpace = THREE.SRGBColorSpace; return tex;
}

function makeRuffledBoughGeo(rBot, rTop, height, yBase) {
  const geo = new THREE.CylinderGeometry(rTop, rBot, height, 11, 2, false);
  const p = geo.attributes.position;
  for (let i = 0; i < p.count; i++) {
    const x = p.getX(i), y = p.getY(i), z = p.getZ(i);
    const r = Math.hypot(x, z);
    if (r > 0.05) {
      const ang = Math.atan2(z, x);
      const wave = 1.0 + 0.24 * Math.sin(ang * 5 + yBase * 2.1) + 0.14 * Math.cos(ang * 3 - y * 1.5);
      const droop = y < 0 ? -0.35 * (r / Math.max(0.1, rBot)) : 0;
      p.setXYZ(i, x * wave, y + droop + yBase, z * wave);
    } else p.setY(i, y + yBase);
  }
  geo.computeVertexNormals();
  return geo;
}

function makeOrganicCrownGeo(radius, yBase) {
  const geo = new THREE.IcosahedronGeometry(radius, 2);
  const p = geo.attributes.position;
  for (let i = 0; i < p.count; i++) {
    const x = p.getX(i), y = p.getY(i), z = p.getZ(i);
    const bump = 1.0 + 0.18 * Math.sin(x * 1.9 + z * 1.4) + 0.14 * Math.cos(y * 2.3 - x * 1.6);
    p.setXYZ(i, x * bump * 1.08, y * bump * 0.86 + yBase, z * bump * 1.05);
  }
  geo.computeVertexNormals();
  return geo;
}

export function buildWorld(scene) {
  const worldGroup = new THREE.Group();
  scene.add(worldGroup);

  /* ---- 1) ATMOSFERİK GÖKYÜZÜ + YILDIZ KUBBESİ (GÜNDÜZ / GÜN BATIMI / GECE) ---- */
  const sunDir = new THREE.Vector3(0.55, 0.36, -0.45).normalize();
  const skyMat = new THREE.ShaderMaterial({
    side: THREE.BackSide, depthWrite: false,
    uniforms: {
      sunDir: { value: sunDir.clone() },
      zenith: { value: new THREE.Color(0x133e76) },
      horizon: { value: new THREE.Color(0x9ac4e6) },
      haze: { value: new THREE.Color(0xf0dfc8) },
      sunGlow: { value: new THREE.Color(0xffdb9e) },
      sunPower: { value: 0.48 },
    },
    vertexShader: `varying vec3 vDir; void main(){ vDir = normalize(position); gl_Position = projectionMatrix * modelViewMatrix * vec4(position,1.0); }`,
    fragmentShader: `
      uniform vec3 sunDir, zenith, horizon, haze, sunGlow;
      uniform float sunPower;
      varying vec3 vDir;
      void main(){
        float h = clamp(vDir.y, 0.0, 1.0);
        vec3 col = mix(haze, horizon, smoothstep(0.0, 0.14, h));
        col = mix(col, zenith, smoothstep(0.10, 0.78, h));
        float sunAmt = max(dot(vDir, sunDir), 0.0);
        col += sunGlow * pow(sunAmt, 18.0) * sunPower;
        col += vec3(1.0, 0.96, 0.88) * smoothstep(0.9982, 0.9995, sunAmt) * (sunPower * 3.0);
        gl_FragColor = vec4(col, 1.0);
      }`,
  });
  worldGroup.add(new THREE.Mesh(new THREE.SphereGeometry(2500, 36, 22), skyMat));

  // Gece yıldız kubbesi
  const starCount = 700;
  const starPos = new Float32Array(starCount * 3);
  for (let i = 0; i < starCount; i++) {
    const u = hash2(i, 11) * Math.PI * 2;
    const v = 0.08 + hash2(i, 29) * 0.90;
    const r = 2350;
    const cosPhi = Math.sqrt(1 - v * v);
    starPos[i * 3] = Math.cos(u) * cosPhi * r;
    starPos[i * 3 + 1] = v * r;
    starPos[i * 3 + 2] = Math.sin(u) * cosPhi * r;
  }
  const starGeo = new THREE.BufferGeometry();
  starGeo.setAttribute('position', new THREE.BufferAttribute(starPos, 3));
  const starMat = new THREE.PointsMaterial({ color: 0xe2f1ff, size: 7.5, sizeAttenuation: true, transparent: true, opacity: 0.0 });
  const stars = new THREE.Points(starGeo, starMat);
  worldGroup.add(stars);

  /* ---- 2) DAĞLIK VADİ ARAZİSİ & GÖL ---- */
  let waterMat;
  {
    const size = 4400, segs = 160;
    const tGeo = new THREE.PlaneGeometry(size, size, segs, segs);
    tGeo.rotateX(-Math.PI / 2);
    const pos = tGeo.attributes.position;
    for (let i = 0; i < pos.count; i++) pos.setY(i, terrainHeight(pos.getX(i), pos.getZ(i)));
    tGeo.computeVertexNormals();

    const norm = tGeo.attributes.normal;
    const cols = new Float32Array(pos.count * 3);
    const cMeadow = new THREE.Color(0x5b744b);
    const cSteppe = new THREE.Color(0x8a855b);
    const cForest = new THREE.Color(0x3a5237);
    const cShore  = new THREE.Color(0xb6a382);
    const cRock   = new THREE.Color(0x6e6a64);
    const cSnow   = new THREE.Color(0xe2ebf2);
    const tmp = new THREE.Color();

    for (let i = 0; i < pos.count; i++) {
      const x = pos.getX(i), y = pos.getY(i), z = pos.getZ(i), ny = norm.getY(i);
      const patch = fbm(x * 0.0065 + 1.2, z * 0.0065 - 0.7, 3);
      tmp.copy(cMeadow).lerp(cSteppe, Math.max(0, Math.min(1, patch * 1.3 - 0.18)));
      const lakeD = Math.hypot(x - 460, z - 360);
      if (lakeD < 225 && y < 3.5) tmp.lerp(cShore, Math.min(1, (3.5 - y) / 4.2));
      if (y > 14) tmp.lerp(cForest, Math.min(0.68, (y - 14) / 72));
      const slopeRock = Math.max(0, Math.min(1, (0.87 - ny) * 4.5));
      const altRock = Math.max(0, Math.min(1, (y - 95) / 85));
      tmp.lerp(cRock, Math.min(0.94, Math.max(slopeRock, altRock)));
      if (y > 195 && ny > 0.60) tmp.lerp(cSnow, Math.min(0.88, (y - 195) / 75));
      cols[i * 3] = tmp.r; cols[i * 3 + 1] = tmp.g; cols[i * 3 + 2] = tmp.b;
    }
    tGeo.setAttribute('color', new THREE.BufferAttribute(cols, 3));
    const terrain = new THREE.Mesh(
      tGeo,
      new THREE.MeshStandardMaterial({ vertexColors: true, map: makeGroundDetailTexture(), roughness: 0.94, metalness: 0.02 })
    );
    terrain.receiveShadow = true;
    worldGroup.add(terrain);

    waterMat = new THREE.MeshStandardMaterial({ color: 0x1d5a7c, roughness: 0.12, metalness: 0.62 });
    const lake = new THREE.Mesh(new THREE.CircleGeometry(202, 48), waterMat);
    lake.rotation.x = -Math.PI / 2; lake.position.set(460, -0.75, 360);
    worldGroup.add(lake);
  }

  /* ---- 3) KATMANLI ÇAM & MEŞE ORMANI + ÇALILIKLAR ---- */
  {
    const barkMat = new THREE.MeshStandardMaterial({ map: makeBarkTexture(), roughness: 0.95 });
    const folTex = makeFoliageTexture();
    const pineMatDark = new THREE.MeshStandardMaterial({ map: folTex, color: 0xffffff, roughness: 0.88 });
    const pineMatMid  = new THREE.MeshStandardMaterial({ map: folTex, color: 0xffffff, roughness: 0.86 });
    const oakMat      = new THREE.MeshStandardMaterial({ map: folTex, color: 0xffffff, roughness: 0.85 });

    const pines = [], oaks = [], bushes = [];
    for (let i = 0; i < 1100 && (pines.length < 240 || oaks.length < 150); i++) {
      const ang = hash2(i, 17) * Math.PI * 2;
      const dist = 125 + hash2(i, 31) * 580;
      const x = Math.cos(ang) * dist, z = Math.sin(ang) * dist;
      if (Math.abs(z) < 56 && Math.abs(x) < 340) continue;
      if (x > -165 && x < -55 && z > -55 && z < 15) continue;
      const lakeD = Math.hypot(x - 460, z - 360);
      if (lakeD < 208) continue;
      const y = terrainHeight(x, z);
      if (y > 95 || y < -0.2) continue;
      const item = { x, y, z, s: 0.72 + hash2(i, 53) * 0.95, ry: hash2(i, 71) * Math.PI * 2, hue: hash2(i, 97) };
      const wantOak = (lakeD < 275 || y < 8) && hash2(i, 13) > 0.42;
      if (wantOak && oaks.length < 150) oaks.push(item);
      else if (pines.length < 240) pines.push(item);
    }

    const pTrunkG = new THREE.CylinderGeometry(0.18, 0.42, 4.6, 7); pTrunkG.translate(0, 2.3, 0);
    const tier1 = makeRuffledBoughGeo(2.85, 1.05, 3.2, 4.3);
    const tier2 = makeRuffledBoughGeo(2.30, 0.78, 3.0, 6.5);
    const tier3 = makeRuffledBoughGeo(1.65, 0.45, 2.6, 8.5);
    const tier4 = makeRuffledBoughGeo(0.95, 0.08, 2.2, 10.3);

    const mPTrunk = new THREE.InstancedMesh(pTrunkG, barkMat, pines.length);
    const mPT1 = new THREE.InstancedMesh(tier1, pineMatDark, pines.length);
    const mPT2 = new THREE.InstancedMesh(tier2, pineMatMid, pines.length);
    const mPT3 = new THREE.InstancedMesh(tier3, pineMatMid, pines.length);
    const mPT4 = new THREE.InstancedMesh(tier4, pineMatMid, pines.length);
    const dummy = new THREE.Object3D();
    const cDark = new THREE.Color(), cLit = new THREE.Color();

    pines.forEach((p, idx) => {
      dummy.position.set(p.x, p.y, p.z);
      dummy.rotation.set((p.hue - 0.5) * 0.06, p.ry, (p.hue - 0.5) * 0.05);
      dummy.scale.set(p.s, p.s * (0.9 + p.hue * 0.35), p.s);
      dummy.updateMatrix();
      mPTrunk.setMatrixAt(idx, dummy.matrix); mPT1.setMatrixAt(idx, dummy.matrix);
      mPT2.setMatrixAt(idx, dummy.matrix); mPT3.setMatrixAt(idx, dummy.matrix); mPT4.setMatrixAt(idx, dummy.matrix);
      cDark.setHSL(0.32 + (p.hue - 0.5) * 0.05, 0.34, 0.21 + p.hue * 0.05);
      cLit.setHSL(0.30 + (p.hue - 0.5) * 0.05, 0.32, 0.28 + p.hue * 0.07);
      mPT1.setColorAt(idx, cDark); mPT2.setColorAt(idx, cLit); mPT3.setColorAt(idx, cLit);
      mPT4.setColorAt(idx, cLit.clone().offsetHSL(-0.01, 0.02, 0.04));
    });
    [mPTrunk, mPT1, mPT2, mPT3, mPT4].forEach(m => {
      m.instanceMatrix.needsUpdate = true; if (m.instanceColor) m.instanceColor.needsUpdate = true; worldGroup.add(m);
    });

    const oTrunkG = new THREE.CylinderGeometry(0.24, 0.45, 3.8, 7); oTrunkG.translate(0, 1.9, 0);
    const oC1 = makeOrganicCrownGeo(2.55, 5.4);
    const oC2 = makeOrganicCrownGeo(1.95, 6.4); oC2.translate(1.25, 0, 0.65);
    const oC3 = makeOrganicCrownGeo(1.85, 5.9); oC3.translate(-1.15, 0, -0.75);

    const mOTrunk = new THREE.InstancedMesh(oTrunkG, barkMat, oaks.length);
    const mOC1 = new THREE.InstancedMesh(oC1, oakMat, oaks.length);
    const mOC2 = new THREE.InstancedMesh(oC2, oakMat, oaks.length);
    const mOC3 = new THREE.InstancedMesh(oC3, oakMat, oaks.length);

    oaks.forEach((p, idx) => {
      dummy.position.set(p.x, p.y, p.z); dummy.rotation.set(0, p.ry, 0);
      dummy.scale.set(p.s, p.s * (0.85 + p.hue * 0.3), p.s); dummy.updateMatrix();
      mOTrunk.setMatrixAt(idx, dummy.matrix); mOC1.setMatrixAt(idx, dummy.matrix);
      mOC2.setMatrixAt(idx, dummy.matrix); mOC3.setMatrixAt(idx, dummy.matrix);
      const hue = 0.23 + p.hue * 0.09;
      cLit.setHSL(hue, 0.36, 0.31 + p.hue * 0.08); cDark.setHSL(hue + 0.02, 0.34, 0.24 + p.hue * 0.05);
      mOC1.setColorAt(idx, cLit); mOC2.setColorAt(idx, cLit.clone().offsetHSL(-0.02, 0.04, 0.04)); mOC3.setColorAt(idx, cDark);
    });
    [mOTrunk, mOC1, mOC2, mOC3].forEach(m => {
      m.instanceMatrix.needsUpdate = true; if (m.instanceColor) m.instanceColor.needsUpdate = true; worldGroup.add(m);
    });

    for (let i = 0; i < 400 && bushes.length < 220; i++) {
      const ang = hash2(i, 41) * Math.PI * 2;
      const dist = 55 + hash2(i, 61) * 320;
      const x = Math.cos(ang) * dist, z = Math.sin(ang) * dist;
      if (Math.abs(z) < 24 && Math.abs(x) < 200) continue;
      if (x > -165 && x < -60 && z > -48 && z < -4) continue;
      const y = terrainHeight(x, z);
      if (y > 40 || y < 0) continue;
      bushes.push({ x, y, z, s: 0.45 + hash2(i, 83) * 0.75, ry: hash2(i, 29) * Math.PI * 2, h: hash2(i, 19) });
    }
    const bushGeo = makeOrganicCrownGeo(1.15, 0.55);
    const mBush = new THREE.InstancedMesh(bushGeo, oakMat, bushes.length);
    bushes.forEach((b, idx) => {
      dummy.position.set(b.x, b.y, b.z); dummy.rotation.set(0, b.ry, 0);
      dummy.scale.set(b.s * 1.25, b.s * 0.65, b.s); dummy.updateMatrix();
      mBush.setMatrixAt(idx, dummy.matrix);
      cLit.setHSL(0.24 + b.h * 0.08, 0.30, 0.28 + b.h * 0.07);
      mBush.setColorAt(idx, cLit);
    });
    mBush.instanceMatrix.needsUpdate = mBush.instanceColor.needsUpdate = true;
    worldGroup.add(mBush);
  }

  /* ---- 4) KÜMÜLÜS BULUTLAR ---- */
  const cloudMat = new THREE.MeshStandardMaterial({ color: 0xffffff, roughness: 1, metalness: 0, transparent: true, opacity: 0.90 });
  {
    const puffs = [];
    for (let i = 0; i < 28; i++) {
      const ang = (i / 28) * Math.PI * 2 + 0.15;
      const dist = 240 + (i % 5) * 280;
      const cx = Math.cos(ang) * dist, cz = Math.sin(ang) * dist;
      const cy = 155 + (i % 4) * 34;
      for (let k = 0; k < 5; k++) {
        puffs.push({
          x: cx + (k - 2) * 19, y: cy + (k % 2) * 6, z: cz + (((k * 7) % 3) - 1) * 13,
          sx: 23 + (k % 3) * 10, sy: 8 + (k % 2) * 4.5, sz: 19 + (k % 2) * 8, top: k % 2 === 1,
        });
      }
    }
    const cGeo = new THREE.IcosahedronGeometry(1, 2);
    const clouds = new THREE.InstancedMesh(cGeo, cloudMat, puffs.length);
    const dummy = new THREE.Object3D();
    const colTop = new THREE.Color(0xfffaf2), colBase = new THREE.Color(0xdbe8f4);
    puffs.forEach((p, i) => {
      dummy.position.set(p.x, p.y, p.z); dummy.scale.set(p.sx, p.sy, p.sz); dummy.updateMatrix();
      clouds.setMatrixAt(i, dummy.matrix); clouds.setColorAt(i, p.top ? colTop : colBase);
    });
    clouds.instanceMatrix.needsUpdate = clouds.instanceColor.needsUpdate = true;
    worldGroup.add(clouds);
  }

  /* ---- 5) TEKNOFEST PİSTİ, VTOL HELİPAD, ALS YAKLAŞMA IŞIKLARI & GECE AYDINLATMASI ---- */
  const runway = new THREE.Mesh(
    new THREE.PlaneGeometry(18, 360),
    new THREE.MeshStandardMaterial({ map: makeRunwayTexture(), roughness: 0.86 })
  );
  runway.rotation.x = -Math.PI / 2; runway.rotation.z = -Math.PI / 2;
  runway.position.set(0, 0.02, 0); runway.receiveShadow = true;
  worldGroup.add(runway);

  const apronMat = new THREE.MeshStandardMaterial({ color: 0x333b44, roughness: 0.9 });
  const apron = new THREE.Mesh(new THREE.PlaneGeometry(86, 28), apronMat);
  apron.rotation.x = -Math.PI / 2; apron.position.set(-116, 0.015, -22); apron.receiveShadow = true;
  const taxi = new THREE.Mesh(new THREE.PlaneGeometry(10, 14), apronMat);
  taxi.rotation.x = -Math.PI / 2; taxi.position.set(-100, 0.016, -12);
  worldGroup.add(apron, taxi);

  // VTOL Helipad (H-PAD @ [-116, 0, -16])
  const vtolPad = new THREE.Mesh(
    new THREE.BoxGeometry(10.5, 0.14, 10.5),
    new THREE.MeshStandardMaterial({ map: makeHelipadTexture(), roughness: 0.82 })
  );
  vtolPad.position.set(-116, 0.07, -16); vtolPad.receiveShadow = true;
  worldGroup.add(vtolPad);
  const padLightMat = new THREE.MeshStandardMaterial({ color: 0x22d3ee, emissive: 0x06b6d4, emissiveIntensity: 1.5 });
  for (const [dx, dz] of [[-5, -5], [5, -5], [-5, 5], [5, 5]]) {
    const pl = new THREE.Mesh(new THREE.SphereGeometry(0.18, 8, 6), padLightMat);
    pl.position.set(-116 + dx, 0.24, -16 + dz); worldGroup.add(pl);
  }

  // Pist kenar ışıkları (Gece yüksek parlaklık!)
  const edgeLightMat = new THREE.MeshStandardMaterial({ color: 0xf59e0b, emissive: 0xf59e0b, emissiveIntensity: 0.6 });
  {
    const pts = [];
    for (let x = -172; x <= 172; x += 28) pts.push([x, -10.5], [x, 10.5]);
    const coneGeo = new THREE.CylinderGeometry(0.16, 0.28, 0.50, 8); coneGeo.translate(0, 0.25, 0);
    const cones = new THREE.InstancedMesh(coneGeo, edgeLightMat, pts.length);
    const dummy = new THREE.Object3D();
    pts.forEach(([x, z], i) => { dummy.position.set(x, 0, z); dummy.updateMatrix(); cones.setMatrixAt(i, dummy.matrix); });
    cones.instanceMatrix.needsUpdate = true; worldGroup.add(cones);
  }
  // Eşik yeşil & bitiş kırmızı pist ışıkları + PAPI
  for (let z = -8; z <= 8; z += 4) {
    const gL = new THREE.Mesh(new THREE.SphereGeometry(0.22, 8, 6), new THREE.MeshBasicMaterial({ color: 0x22c55e }));
    gL.position.set(-180, 0.25, z);
    const rL = new THREE.Mesh(new THREE.SphereGeometry(0.22, 8, 6), new THREE.MeshBasicMaterial({ color: 0xef4444 }));
    rL.position.set(180, 0.25, z);
    worldGroup.add(gL, rL);
  }
  for (let k = 0; k < 4; k++) {
    const isRed = k < 2;
    const lamp = new THREE.Mesh(
      new THREE.BoxGeometry(0.7, 0.35, 0.5),
      new THREE.MeshStandardMaterial({ color: isRed ? 0xef4444 : 0xffffff, emissive: isRed ? 0xdc2626 : 0xf8fafc, emissiveIntensity: 2.0 })
    );
    lamp.position.set(-158, 0.25, 13.5 + k * 1.4); worldGroup.add(lamp);
  }

  // Sıralı Yanıp Sönen ALS Pist 09 Yaklaşma Strobeları ("Running Rabbit" gece yaklaşma ışıkları!)
  const alsLights = [];
  for (let i = 0; i < 8; i++) {
    const mat = new THREE.MeshBasicMaterial({ color: 0xe0f2fe });
    const m = new THREE.Mesh(new THREE.SphereGeometry(0.28, 8, 6), mat);
    m.position.set(-200 - i * 18, 0.35, 0);
    worldGroup.add(m);
    alsLights.push({ mesh: m, mat, idx: i });
  }

  // Gece apron/hangar ışık kaynakları
  const nightApronLight = new THREE.PointLight(0xffedd5, 0, 95, 1.4);
  nightApronLight.position.set(-112, 11, -24);
  const nightRunwayLight = new THREE.PointLight(0xbae6fd, 0, 120, 1.3);
  nightRunwayLight.position.set(-140, 12, 0);
  worldGroup.add(nightApronLight, nightRunwayLight);

  /* ---- 6) PNÖMATİK KATAPULT FIRLATMA PLATFORMU ---- */
  const rampPitch = 12 * Math.PI / 180;
  const railStart = new THREE.Vector3(-145.0, 1.25, -15.0);
  const railLen = 5.6;
  const railDir = new THREE.Vector3(Math.cos(rampPitch), Math.sin(rampPitch), 0);
  const railEnd = railStart.clone().addScaledVector(railDir, railLen);

  const catGroup = new THREE.Group();
  const steelMat = new THREE.MeshStandardMaterial({ color: 0x475569, roughness: 0.45, metalness: 0.65 });
  const darkMat  = new THREE.MeshStandardMaterial({ color: 0x1e293b, roughness: 0.6, metalness: 0.4 });
  const tankMat  = new THREE.MeshStandardMaterial({ color: 0x0284c7, roughness: 0.35, metalness: 0.45 });
  const hazMat   = new THREE.MeshStandardMaterial({ map: makeHazardTexture(), roughness: 0.5 });

  const pad = new THREE.Mesh(new THREE.BoxGeometry(8.8, 0.12, 4.4), new THREE.MeshStandardMaterial({ color: 0x475569, roughness: 0.9 }));
  pad.position.set(-142.2, 0.06, -15.0); pad.receiveShadow = true;
  const hazStrip = new THREE.Mesh(new THREE.BoxGeometry(8.85, 0.03, 0.35), hazMat);
  hazStrip.position.set(-142.2, 0.125, -12.95);
  catGroup.add(pad, hazStrip);

  const railHolder = new THREE.Group();
  railHolder.position.copy(railStart).add(railEnd).multiplyScalar(0.5);
  railHolder.rotation.z = rampPitch;
  for (const dz of [-0.26, 0.26]) {
    const beam = new THREE.Mesh(new THREE.BoxGeometry(railLen + 0.3, 0.10, 0.07), steelMat);
    beam.position.set(0, -0.05, dz); beam.castShadow = true;
    const rod = new THREE.Mesh(new THREE.CylinderGeometry(0.018, 0.018, railLen + 0.2, 12), new THREE.MeshStandardMaterial({ color: 0xe2e8f0, roughness: 0.2, metalness: 0.9 }));
    rod.rotation.z = Math.PI / 2; rod.position.set(0, 0.025, dz);
    railHolder.add(beam, rod);
  }
  for (let x = -2.4; x <= 2.4; x += 0.8) {
    const cross = new THREE.Mesh(new THREE.BoxGeometry(0.08, 0.08, 0.58), darkMat);
    cross.position.set(x, -0.07, 0); railHolder.add(cross);
  }
  const stopper = new THREE.Mesh(new THREE.BoxGeometry(0.18, 0.24, 0.72), hazMat);
  stopper.position.set(railLen * 0.5 + 0.12, 0.04, 0); railHolder.add(stopper);
  catGroup.add(railHolder);

  const buildLeg = (uFrac) => {
    const pt = railStart.clone().addScaledVector(railDir, railLen * uFrac);
    for (const side of [-1, 1]) {
      const top = new THREE.Vector3(pt.x, pt.y - 0.1, pt.z + side * 0.26);
      const bot = new THREE.Vector3(pt.x, 0.12, pt.z + side * 0.92);
      const d = bot.clone().sub(top);
      const leg = new THREE.Mesh(new THREE.CylinderGeometry(0.042, 0.052, d.length(), 10), darkMat);
      leg.position.copy(top).add(bot).multiplyScalar(0.5);
      leg.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), d.clone().normalize());
      leg.castShadow = true; catGroup.add(leg);
    }
  };
  buildLeg(0.15); buildLeg(0.85);

  const airTank = new THREE.Mesh(new THREE.CapsuleGeometry(0.22, 1.3, 8, 16), tankMat);
  airTank.rotation.z = Math.PI / 2; airTank.position.set(-142.4, 0.52, -15.0);
  const ctrlBox = new THREE.Mesh(new THREE.BoxGeometry(0.55, 0.85, 0.45), darkMat);
  ctrlBox.position.set(-144.8, 0.55, -13.6);
  const catBeaconMat = new THREE.MeshStandardMaterial({ color: 0xf59e0b, emissive: 0xf59e0b, emissiveIntensity: 1.5 });
  const catBeacon = new THREE.Mesh(new THREE.SphereGeometry(0.09, 12, 10), catBeaconMat);
  catBeacon.position.set(-144.8, 1.04, -13.6);
  catGroup.add(airTank, ctrlBox, catBeacon);

  const shuttle = new THREE.Group();
  const sBase = new THREE.Mesh(new THREE.BoxGeometry(0.55, 0.08, 0.64), new THREE.MeshStandardMaterial({ color: 0xf97316, roughness: 0.35, metalness: 0.3 }));
  const sCL = new THREE.Mesh(new THREE.BoxGeometry(0.32, 0.16, 0.05), darkMat); sCL.position.set(0, 0.10, -0.14);
  const sCR = sCL.clone(); sCR.position.z = 0.14;
  shuttle.add(sBase, sCL, sCR); shuttle.rotation.z = rampPitch;
  catGroup.add(shuttle); worldGroup.add(catGroup);

  const catapult = {
    pitch: rampPitch, railLen,
    railPos(u) {
      const pt = railStart.clone().addScaledVector(railDir, 0.45 + u * (railLen - 0.75));
      shuttle.position.copy(pt).add(new THREE.Vector3(0, 0.06, 0));
      const normal = new THREE.Vector3(-Math.sin(rampPitch), Math.cos(rampPitch), 0);
      const planePt = pt.clone().addScaledVector(normal, 0.32);
      return [planePt.x, planePt.y, planePt.z];
    },
    beaconMat: catBeaconMat,
  };
  catapult.railPos(0);

  /* ---- 7) HANGAR, KULE, GÜNEŞ PANELLERİ, SERVİS ARACI, ÇADIRLAR & VADİ EVLERİ ---- */
  const hangar = new THREE.Group(); hangar.position.set(-112, 0, -35);
  const hBody = new THREE.Mesh(new THREE.BoxGeometry(20, 6.0, 12), new THREE.MeshStandardMaterial({ color: 0xdbe2ea, roughness: 0.68 }));
  hBody.position.y = 3.0; hBody.castShadow = hBody.receiveShadow = true;
  const hDoor = new THREE.Mesh(new THREE.PlaneGeometry(11, 4.4), new THREE.MeshStandardMaterial({ color: 0x1e293b, roughness: 0.7 }));
  hDoor.position.set(0, 2.2, 6.04);
  const hRoof = new THREE.Mesh(new THREE.CylinderGeometry(6.3, 6.3, 20.6, 18, 1, false, 0, Math.PI), new THREE.MeshStandardMaterial({ color: 0x334155, roughness: 0.45, metalness: 0.45 }));
  hRoof.rotation.z = Math.PI / 2; hRoof.rotation.x = Math.PI / 2; hRoof.position.y = 5.8;
  const banner = new THREE.Mesh(new THREE.PlaneGeometry(14, 3.0), new THREE.MeshStandardMaterial({ map: makeBannerTexture(), roughness: 0.5 }));
  banner.position.set(0, 5.2, 6.08);
  hangar.add(hBody, hDoor, hRoof, banner); worldGroup.add(hangar);

  const tower = new THREE.Group(); tower.position.set(-86, 0, -31);
  const tShaft = new THREE.Mesh(new THREE.BoxGeometry(3.8, 11, 3.8), new THREE.MeshStandardMaterial({ color: 0xcbd5e1, roughness: 0.75 }));
  tShaft.position.y = 5.5; tShaft.castShadow = true;
  const tCab = new THREE.Mesh(new THREE.CylinderGeometry(3.4, 2.7, 2.8, 8), new THREE.MeshStandardMaterial({ color: 0x0f172a, roughness: 0.12, metalness: 0.85 }));
  tCab.position.y = 12.2;
  const tCap = new THREE.Mesh(new THREE.CylinderGeometry(3.7, 3.7, 0.5, 8), new THREE.MeshStandardMaterial({ color: 0x475569 }));
  tCap.position.y = 13.8;
  const radar = new THREE.Group(); radar.position.y = 14.7;
  const rMast = new THREE.Mesh(new THREE.CylinderGeometry(0.12, 0.16, 1.4, 8), steelMat); rMast.position.y = -0.3;
  const rBar = new THREE.Mesh(new THREE.BoxGeometry(2.6, 0.42, 0.16), new THREE.MeshStandardMaterial({ color: 0xf59e0b, roughness: 0.4 }));
  const towerBeacon = new THREE.Mesh(new THREE.SphereGeometry(0.24, 8, 6), new THREE.MeshBasicMaterial({ color: 0xef4444 }));
  towerBeacon.position.y = 1.0;
  radar.add(rMast, rBar, towerBeacon); tower.add(tShaft, tCab, tCap, radar); worldGroup.add(tower);

  const solarMat = new THREE.MeshStandardMaterial({ color: 0x1e3a8a, roughness: 0.22, metalness: 0.72 });
  for (let i = 0; i < 4; i++) {
    const sp = new THREE.Mesh(new THREE.BoxGeometry(3.6, 0.08, 2.1), solarMat);
    sp.position.set(-76 + i * 4.4, 1.15, -36); sp.rotation.x = 0.42;
    const leg = new THREE.Mesh(new THREE.CylinderGeometry(0.08, 0.1, 1.1, 6), steelMat);
    leg.position.set(-76 + i * 4.4, 0.55, -36);
    worldGroup.add(sp, leg);
  }

  {
    const van = new THREE.Group(); van.position.set(-125, 0, -24); van.rotation.y = 0.28;
    const vBody = new THREE.Mesh(new THREE.BoxGeometry(4.8, 1.5, 1.9), new THREE.MeshStandardMaterial({ color: 0xf8fafc, roughness: 0.4 }));
    vBody.position.y = 1.05; vBody.castShadow = true;
    const vCab = new THREE.Mesh(new THREE.BoxGeometry(2.4, 0.75, 1.75), new THREE.MeshStandardMaterial({ color: 0x1e293b, roughness: 0.2, metalness: 0.6 }));
    vCab.position.set(0.4, 1.9, 0);
    van.add(vBody, vCab);
    for (const [wx, wz] of [[-1.5, -0.95], [1.5, -0.95], [-1.5, 0.95], [1.5, 0.95]]) {
      const w = new THREE.Mesh(new THREE.CylinderGeometry(0.36, 0.36, 0.22, 12), darkMat);
      w.rotation.x = Math.PI / 2; w.position.set(wx, 0.36, wz); van.add(w);
    }
    worldGroup.add(van);
  }

  for (let i = 0; i < 3; i++) {
    const tent = new THREE.Group(); tent.position.set(-134 + i * 7.5, 0, -30);
    const roof = new THREE.Mesh(new THREE.ConeGeometry(3.2, 1.5, 4), new THREE.MeshStandardMaterial({ color: i === 1 ? 0x0284c7 : 0xf1f5f9, roughness: 0.8 }));
    roof.rotation.y = Math.PI / 4; roof.position.y = 2.9; tent.add(roof);
    for (const [px, pz] of [[-1.9, -1.9], [1.9, -1.9], [-1.9, 1.9], [1.9, 1.9]]) {
      const leg = new THREE.Mesh(new THREE.CylinderGeometry(0.04, 0.04, 2.2, 6), steelMat);
      leg.position.set(px, 1.1, pz); tent.add(leg);
    }
    worldGroup.add(tent);
  }

  const wallMat = new THREE.MeshStandardMaterial({ color: 0xe7e2d8, roughness: 0.9 });
  const roofMat = new THREE.MeshStandardMaterial({ color: 0x9a3412, roughness: 0.85 });
  for (const [hx, hz, ry] of [[240, 210, 0.3], [268, 224, -0.4], [254, 245, 0.9], [-240, 230, 0.5], [-265, 250, -0.2], [310, -255, 0.7]]) {
    const gy = terrainHeight(hx, hz);
    const h = new THREE.Group(); h.position.set(hx, gy, hz); h.rotation.y = ry;
    const b = new THREE.Mesh(new THREE.BoxGeometry(9, 4.5, 7), wallMat); b.position.y = 2.25;
    const r = new THREE.Mesh(new THREE.ConeGeometry(6.8, 2.8, 4), roofMat); r.rotation.y = Math.PI / 4; r.position.y = 5.9;
    h.add(b, r); worldGroup.add(h);
  }

  const pole = new THREE.Mesh(new THREE.CylinderGeometry(0.06, 0.08, 7.5, 8), steelMat);
  pole.position.set(-64, 3.75, -16);
  const sock = new THREE.Mesh(new THREE.ConeGeometry(0.45, 2.4, 12, 1, true), new THREE.MeshStandardMaterial({ color: 0xf97316, side: THREE.DoubleSide }));
  sock.rotation.z = -Math.PI / 2; sock.position.set(-62.8, 7.2, -16);
  worldGroup.add(pole, sock);

  /* ---- 8) TERMİK YÜKSELİCİ SÜTUNLAR (PLANÖRLER İÇİN!) ---- */
  const thermals = [
    { x: 220, z: 120, r: 58, strength: 3.1, topY: 210 },
    { x: -190, z: 165, r: 54, strength: 2.7, topY: 190 },
    { x: 310, z: -90, r: 62, strength: 3.4, topY: 230 },
    { x: -30, z: -260, r: 55, strength: 2.9, topY: 200 },
  ];
  const thermalGroup = new THREE.Group();
  const thermalRings = [];
  const tRingGeo = new THREE.RingGeometry(18, 21, 28);
  const tRingMat = new THREE.MeshBasicMaterial({ color: 0x34d399, transparent: true, opacity: 0.22, side: THREE.DoubleSide, depthWrite: false });
  thermals.forEach((th, idx) => {
    for (let k = 0; k < 5; k++) {
      const m = new THREE.Mesh(tRingGeo, tRingMat);
      m.rotation.x = -Math.PI / 2;
      thermalGroup.add(m);
      thermalRings.push({ mesh: m, th, phase: (k / 5 + idx * 0.17) % 1 });
    }
  });
  thermalGroup.visible = true;
  worldGroup.add(thermalGroup);

  function sampleThermal(x, y, z) {
    let up = 0;
    for (const th of thermals) {
      if (y < 6 || y > th.topY) continue;
      const d = Math.hypot(x - th.x, z - th.z);
      if (d < th.r) {
        const core = Math.cos((d / th.r) * Math.PI * 0.5);
        const altFade = Math.min(1, (y - 6) / 18) * Math.min(1, (th.topY - y) / 35);
        up += th.strength * core * core * altFade;
      }
    }
    return up;
  }

  /* ---- 9) HEDEF ALANI & SİNYAL DUMANI ---- */
  const targetPos = new THREE.Vector3(78, 0.04, 0);
  const targetDisc = new THREE.Mesh(new THREE.CircleGeometry(8.5, 48), new THREE.MeshBasicMaterial({ map: makeTargetTexture(), transparent: true }));
  targetDisc.rotation.x = -Math.PI / 2; targetDisc.position.copy(targetPos); worldGroup.add(targetDisc);

  for (const [dx, dz] of [[-9.5, -9.5], [9.5, -9.5], [-9.5, 9.5], [9.5, 9.5]]) {
    const fPole = new THREE.Mesh(new THREE.CylinderGeometry(0.05, 0.05, 2.6, 6), steelMat);
    fPole.position.set(targetPos.x + dx, 1.3, targetPos.z + dz);
    const flag = new THREE.Mesh(new THREE.BoxGeometry(0.8, 0.5, 0.04), new THREE.MeshStandardMaterial({ color: 0xef4444 }));
    flag.position.set(targetPos.x + dx + 0.4, 2.3, targetPos.z + dz);
    worldGroup.add(fPole, flag);
  }
  const smokePuffs = [];
  const smokeGeo = new THREE.SphereGeometry(1, 8, 8);
  for (let i = 0; i < 10; i++) {
    const sm = new THREE.Mesh(smokeGeo, new THREE.MeshBasicMaterial({ color: 0xfb923c, transparent: true, opacity: 0.32, depthWrite: false }));
    worldGroup.add(sm); smokePuffs.push({ mesh: sm, phase: i / 10 });
  }

  /* ---- 10) 6 ADET YER PİLONLU AR TELEMETRİ KAPISI ---- */
  const gateDefs = [
    { pos: [10,   24,   0],   rotY: 0 },
    { pos: [180,  38, -28],   rotY: 0.36 },
    { pos: [275,  46, -130],  rotY: Math.PI * 0.56 },
    { pos: [155,  40, -235],  rotY: Math.PI * 0.94 },
    { pos: [-65,  32, -195],  rotY: Math.PI * 1.28 },
    { pos: [-145, 24,  -68],  rotY: Math.PI * 1.68 },
  ];
  const gates = gateDefs.map((gd, idx) => {
    const grp = new THREE.Group(); grp.position.set(...gd.pos); grp.rotation.y = gd.rotY;
    const active = idx === 0;
    const mat = new THREE.MeshBasicMaterial({ color: active ? 0x22d3ee : 0xf59e0b, transparent: true, opacity: active ? 0.85 : 0.35, side: THREE.DoubleSide });
    const ring = new THREE.Mesh(new THREE.RingGeometry(9.6, 10.2, 36), mat); ring.rotation.y = Math.PI / 2;
    const innerRing = new THREE.Mesh(new THREE.RingGeometry(8.9, 9.1, 36), new THREE.MeshBasicMaterial({ color: 0xffffff, transparent: true, opacity: active ? 0.35 : 0.12, side: THREE.DoubleSide }));
    innerRing.rotation.y = Math.PI / 2;
    const gy = terrainHeight(gd.pos[0], gd.pos[2]);
    const hBeam = Math.max(4, gd.pos[1] - gy - 10);
    const beam = new THREE.Mesh(new THREE.CylinderGeometry(0.08, 0.12, hBeam, 6), new THREE.MeshBasicMaterial({ color: active ? 0x22d3ee : 0xf59e0b, transparent: true, opacity: active ? 0.35 : 0.14 }));
    beam.position.set(0, -10 - hBeam * 0.5, 0);
    grp.add(ring, innerRing, beam);

    const pylon = new THREE.Mesh(new THREE.CylinderGeometry(0.32, 0.55, 6.5, 8), new THREE.MeshStandardMaterial({ color: 0xdc2626, roughness: 0.6 }));
    pylon.position.set(gd.pos[0], gy + 3.25, gd.pos[2]);
    worldGroup.add(pylon, grp);
    return { grp, mat, beamMat: beam.material, pos: new THREE.Vector3(...gd.pos), radius: 11.0, passed: false };
  });

  /* ---- 11) PARÇACIK EFEKT HAVUZU (LASTİK DUMANI + KIRIM PARÇALANMA + YÜK TOZU) ---- */
  const fxList = [];
  const fxPuffGeo = new THREE.IcosahedronGeometry(0.42, 1);
  const fxDebrisGeo = new THREE.BoxGeometry(0.24, 0.04, 0.16);

  function spawnFxItem({ pos, vel, color, size, life, gravity = 0, grow = 1.6, isDebris = false }) {
    const mat = isDebris
      ? new THREE.MeshStandardMaterial({ color, roughness: 0.5 })
      : new THREE.MeshBasicMaterial({ color, transparent: true, opacity: 0.72, depthWrite: false });
    const mesh = new THREE.Mesh(isDebris ? fxDebrisGeo : fxPuffGeo, mat);
    mesh.position.set(pos[0], pos[1], pos[2]);
    mesh.scale.setScalar(size);
    worldGroup.add(mesh);
    fxList.push({
      mesh, mat, vel: vel.slice(), life, maxLife: life, gravity, grow, size, isDebris,
      spin: isDebris ? [(Math.random() - 0.5) * 14, (Math.random() - 0.5) * 14, (Math.random() - 0.5) * 14] : null,
    });
  }

  function spawnTouchdownPuff(pos) {
    for (let i = 0; i < 8; i++) {
      spawnFxItem({
        pos: [pos[0] + (Math.random() - 0.5) * 0.6, pos[1] + 0.12, pos[2] + (Math.random() - 0.5) * 0.6],
        vel: [(Math.random() - 0.5) * 2.2, 0.6 + Math.random() * 1.1, (Math.random() - 0.5) * 2.2],
        color: 0xe2e8f0, size: 0.45 + Math.random() * 0.35, life: 1.15, gravity: -0.2, grow: 2.8,
      });
    }
  }

  function spawnCrashBurst(pos, vel = [0, 0, 0], accentColor = 0xf59e0b) {
    for (let i = 0; i < 18; i++) {
      spawnFxItem({
        pos: [pos[0], pos[1] + 0.25, pos[2]],
        vel: [vel[0] * 0.35 + (Math.random() - 0.5) * 12, 2.5 + Math.random() * 8.5, vel[2] * 0.35 + (Math.random() - 0.5) * 12],
        color: i % 3 === 0 ? accentColor : (i % 2 === 0 ? 0xf1f5f9 : 0x1e293b),
        size: 0.7 + Math.random() * 0.9, life: 3.4, gravity: 9.81, grow: 1.0, isDebris: true,
      });
    }
    for (let i = 0; i < 16; i++) {
      spawnFxItem({
        pos: [pos[0] + (Math.random() - 0.5) * 0.9, pos[1] + 0.3, pos[2] + (Math.random() - 0.5) * 0.9],
        vel: [(Math.random() - 0.5) * 4.5, 1.8 + Math.random() * 3.8, (Math.random() - 0.5) * 4.5],
        color: i < 6 ? 0xf97316 : 0x475569,
        size: 0.8 + Math.random() * 0.7, life: 2.6 + Math.random() * 1.4, gravity: -0.4, grow: 3.4,
      });
    }
  }

  function spawnImpactDust(pos) {
    for (let i = 0; i < 12; i++) {
      const a = (i / 12) * Math.PI * 2;
      spawnFxItem({
        pos: [pos[0], pos[1] + 0.15, pos[2]],
        vel: [Math.cos(a) * (2.5 + Math.random() * 2.5), 1.4 + Math.random() * 1.8, Math.sin(a) * (2.5 + Math.random() * 2.5)],
        color: 0xd6c7a9, size: 0.6, life: 1.5, gravity: 1.2, grow: 2.6,
      });
    }
  }

  function spawnWaterSplash(pos) {
    for (let i = 0; i < 20; i++) {
      const a = (i / 20) * Math.PI * 2;
      spawnFxItem({
        pos: [pos[0], -0.6, pos[2]],
        vel: [Math.cos(a) * (2.0 + Math.random() * 4.5), 4.5 + Math.random() * 6.5, Math.sin(a) * (2.0 + Math.random() * 4.5)],
        color: i % 2 === 0 ? 0xe0f2fe : 0x7dd3fc, size: 0.55 + Math.random() * 0.45, life: 1.8, gravity: 9.81, grow: 1.9,
      });
    }
  }

  function clearFx() {
    while (fxList.length) {
      const f = fxList.pop();
      worldGroup.remove(f.mesh); f.mat.dispose();
    }
  }

  /* ---- 12) DÜŞEN YÜK, CCIP, İZLER & HANGAR STÜDYOSU ---- */
  const droppedPod = new THREE.Mesh(new THREE.CapsuleGeometry(0.16, 0.48, 8, 14), new THREE.MeshStandardMaterial({ color: 0xef4444, emissive: 0x991b1b, emissiveIntensity: 0.5 }));
  droppedPod.visible = false; worldGroup.add(droppedPod);

  const ccipRing = new THREE.Mesh(new THREE.RingGeometry(1.1, 1.55, 32), new THREE.MeshBasicMaterial({ color: 0x22d3ee, side: THREE.DoubleSide, transparent: true, opacity: 0.85 }));
  ccipRing.rotation.x = -Math.PI / 2; ccipRing.position.y = 0.08; ccipRing.visible = false; worldGroup.add(ccipRing);

  function makeTrail() {
    const maxN = 130, pts = new Float32Array(maxN * 3);
    const geo = new THREE.BufferGeometry(); geo.setAttribute('position', new THREE.BufferAttribute(pts, 3));
    const line = new THREE.Line(geo, new THREE.LineBasicMaterial({ color: 0xe0f2fe, transparent: true, opacity: 0.38 }));
    line.frustumCulled = false; worldGroup.add(line);
    return { line, pts, count: 0, maxN };
  }
  const trails = [makeTrail(), makeTrail()];
  function pushTrail(tr, v) {
    if (tr.count < tr.maxN) { const k = tr.count * 3; tr.pts[k] = v.x; tr.pts[k + 1] = v.y; tr.pts[k + 2] = v.z; tr.count++; }
    else { tr.pts.copyWithin(0, 3); const k = (tr.maxN - 1) * 3; tr.pts[k] = v.x; tr.pts[k + 1] = v.y; tr.pts[k + 2] = v.z; }
    tr.line.geometry.setDrawRange(0, tr.count);
    tr.line.geometry.attributes.position.needsUpdate = true;
  }
  function clearTrails() { trails.forEach(tr => { tr.count = 0; tr.line.geometry.setDrawRange(0, 0); }); }

  /* ---- 12B) AYDINLIK ULTRA-GERÇEKÇİ TEKNOFEST HAVACILIK AR-GE HANGARI ---- */
  const studioGroup = new THREE.Group();
  {
    const floorY = -0.235;
    // 1) Parlak açık gri epoksi hangar zemini + güvenlik çizgileri + cetvel
    const makeHangarFloorTex = () => {
      const c = document.createElement('canvas'); c.width = 1024; c.height = 1024;
      const ctx = c.getContext('2d');
      ctx.fillStyle = '#cfd8e3'; ctx.fillRect(0, 0, 1024, 1024);
      // İnce beton/epoksi doku
      for (let i = 0; i < 18000; i++) {
        const v = 196 + Math.floor(Math.random() * 22);
        ctx.fillStyle = `rgb(${v},${v + 5},${v + 12})`;
        ctx.fillRect(Math.random() * 1024, Math.random() * 1024, 3, 3);
      }
      // Epoksi zemin karoları
      ctx.strokeStyle = 'rgba(100,116,139,0.22)'; ctx.lineWidth = 2;
      for (let k = 0; k <= 1024; k += 128) {
        ctx.beginPath(); ctx.moveTo(k, 0); ctx.lineTo(k, 1024); ctx.stroke();
        ctx.beginPath(); ctx.moveTo(0, k); ctx.lineTo(1024, k); ctx.stroke();
      }
      // Güvenlik yürüyüş koridoru sarı çizgileri
      ctx.strokeStyle = '#eab308'; ctx.lineWidth = 10;
      ctx.strokeRect(110, 110, 804, 804);
      // Merkez ölçüm artısı ve metre halkaları
      ctx.strokeStyle = 'rgba(2,132,199,0.45)'; ctx.lineWidth = 3;
      ctx.beginPath(); ctx.arc(512, 512, 165, 0, Math.PI * 2); ctx.stroke();
      ctx.beginPath(); ctx.arc(512, 512, 265, 0, Math.PI * 2); ctx.stroke();
      ctx.setLineDash([10, 8]);
      ctx.beginPath(); ctx.moveTo(150, 512); ctx.lineTo(874, 512); ctx.moveTo(512, 150); ctx.lineTo(512, 874); ctx.stroke();
      ctx.setLineDash([]);
      const tex = new THREE.CanvasTexture(c); tex.anisotropy = 8; tex.colorSpace = THREE.SRGBColorSpace;
      return tex;
    };

    const hFloor = new THREE.Mesh(
      new THREE.PlaneGeometry(16, 14),
      new THREE.MeshStandardMaterial({ map: makeHangarFloorTex(), roughness: 0.36, metalness: 0.14 })
    );
    hFloor.rotation.x = -Math.PI / 2; hFloor.position.y = floorY; hFloor.receiveShadow = true;
    studioGroup.add(hFloor);

    // 2) Merkezi Modern Sergi Platformu (Fırçalanmış alüminyum halka + açık gümüş zemin!)
    const padTexCanvas = document.createElement('canvas'); padTexCanvas.width = 512; padTexCanvas.height = 512;
    {
      const ctx = padTexCanvas.getContext('2d');
      const g = ctx.createRadialGradient(256, 256, 20, 256, 256, 256);
      g.addColorStop(0, '#eef3f8'); g.addColorStop(0.78, '#d5dfe9'); g.addColorStop(1, '#94a3b8');
      ctx.fillStyle = g; ctx.fillRect(0, 0, 512, 512);
      ctx.strokeStyle = 'rgba(15,23,42,0.22)'; ctx.lineWidth = 2;
      for (const r of [90, 150, 210]) { ctx.beginPath(); ctx.arc(256, 256, r, 0, Math.PI * 2); ctx.stroke(); }
      ctx.strokeStyle = '#f59e0b'; ctx.lineWidth = 6;
      ctx.beginPath(); ctx.arc(256, 256, 238, 0, Math.PI * 2); ctx.stroke();
      ctx.fillStyle = '#334155'; ctx.font = 'bold 16px ui-monospace, monospace'; ctx.textAlign = 'center';
      ctx.fillText('1.0 m', 256, 174); ctx.fillText('2.0 m', 256, 114);
      ctx.fillText('TEKNOFEST AR-GE PLATFORMU', 256, 444);
    }
    const padTex = new THREE.CanvasTexture(padTexCanvas); padTex.colorSpace = THREE.SRGBColorSpace;
    const studioPad = new THREE.Mesh(
      new THREE.CylinderGeometry(2.15, 2.25, 0.035, 64),
      new THREE.MeshStandardMaterial({ map: padTex, roughness: 0.42, metalness: 0.18 })
    );
    studioPad.position.y = floorY + 0.017; studioPad.receiveShadow = true;
    const padRim = new THREE.Mesh(
      new THREE.TorusGeometry(2.18, 0.025, 10, 64),
      new THREE.MeshStandardMaterial({ color: 0x0284c7, emissive: 0x0369a1, emissiveIntensity: 0.35, roughness: 0.3, metalness: 0.7 })
    );
    padRim.rotation.x = Math.PI / 2; padRim.position.y = floorY + 0.03;
    studioGroup.add(studioPad, padRim);

    // 3) Aydınlık Endüstriyel Hangar Duvarları, Süpürgelik & Çelik Makas Çatı!
    const wallLightMat = new THREE.MeshStandardMaterial({ color: 0xe6edf5, roughness: 0.82, metalness: 0.04 });
    const dadoMat      = new THREE.MeshStandardMaterial({ color: 0x3b495a, roughness: 0.65, metalness: 0.15 });
    const trussMat     = new THREE.MeshStandardMaterial({ color: 0x64748b, roughness: 0.48, metalness: 0.58 });
    const stripeMat    = new THREE.MeshStandardMaterial({ color: 0xea580c, roughness: 0.4 });

    // Arka duvar (-Z = -5.8) & Sol duvar (-X = -6.8) & Sağ duvar (+X = +6.8)
    const addWall = (w, h, x, z, ry) => {
      const wg = new THREE.Group(); wg.position.set(x, floorY, z); wg.rotation.y = ry;
      const upper = new THREE.Mesh(new THREE.PlaneGeometry(w, h), wallLightMat);
      upper.position.y = h * 0.5; upper.receiveShadow = true;
      const lower = new THREE.Mesh(new THREE.BoxGeometry(w, 1.15, 0.08), dadoMat);
      lower.position.set(0, 0.575, 0.02);
      const band = new THREE.Mesh(new THREE.BoxGeometry(w, 0.08, 0.10), stripeMat);
      band.position.set(0, 1.18, 0.02);
      wg.add(upper, lower, band);
      studioGroup.add(wg);
    };
    addWall(15.6, 5.4, 0, -5.8, 0);
    addWall(13.6, 5.4, -6.8, 0, Math.PI / 2);
    addWall(13.6, 5.4, 6.8, 0, -Math.PI / 2);

    // Çelik çatı kirişleri + tavan panelleri + 4 adet parlak LED tavan softbox barı!
    const roofCeiling = new THREE.Mesh(new THREE.PlaneGeometry(16, 14), new THREE.MeshStandardMaterial({ color: 0xd8e2ec, roughness: 0.9 }));
    roofCeiling.rotation.x = Math.PI / 2; roofCeiling.position.y = floorY + 5.35;
    studioGroup.add(roofCeiling);

    const ledBarMat = new THREE.MeshBasicMaterial({ color: 0xffffff });
    for (let xi = -4.8; xi <= 4.8; xi += 2.4) {
      const girder = new THREE.Mesh(new THREE.BoxGeometry(0.16, 0.24, 13.4), trussMat);
      girder.position.set(xi, floorY + 5.15, 0);
      const colL = new THREE.Mesh(new THREE.BoxGeometry(0.24, 5.3, 0.24), trussMat);
      colL.position.set(xi, floorY + 2.65, -5.65);
      studioGroup.add(girder, colL);
    }
    for (const lz of [-2.4, 0, 2.4]) {
      const ledHousing = new THREE.Mesh(new THREE.BoxGeometry(7.2, 0.08, 0.42), trussMat);
      ledHousing.position.set(0, floorY + 5.02, lz);
      const ledStrip = new THREE.Mesh(new THREE.PlaneGeometry(7.0, 0.34), ledBarMat);
      ledStrip.rotation.x = Math.PI / 2; ledStrip.position.set(0, floorY + 4.97, lz);
      studioGroup.add(ledHousing, ledStrip);
    }

    // Açık Güneşli Hangar Kapısı (+Z = +5.8): Dışarıda parlak gökyüzü & pist manzarası!
    const skyBackdropCanvas = document.createElement('canvas'); skyBackdropCanvas.width = 512; skyBackdropCanvas.height = 256;
    {
      const ctx = skyBackdropCanvas.getContext('2d');
      const sg = ctx.createLinearGradient(0, 0, 0, 256);
      sg.addColorStop(0, '#3b82f6'); sg.addColorStop(0.55, '#bae6fd'); sg.addColorStop(0.70, '#789262'); sg.addColorStop(1, '#94a3b8');
      ctx.fillStyle = sg; ctx.fillRect(0, 0, 512, 256);
      // Uzak bulutlar
      ctx.fillStyle = 'rgba(255,255,255,0.75)';
      ctx.beginPath(); ctx.ellipse(140, 75, 62, 16, 0, 0, Math.PI * 2); ctx.ellipse(360, 58, 75, 18, 0, 0, Math.PI * 2); ctx.fill();
    }
    const openDoor = new THREE.Mesh(
      new THREE.PlaneGeometry(11.5, 4.5),
      new THREE.MeshBasicMaterial({ map: new THREE.CanvasTexture(skyBackdropCanvas) })
    );
    openDoor.rotation.y = Math.PI; openDoor.position.set(0, floorY + 2.25, 6.2);
    const doorFrameTop = new THREE.Mesh(new THREE.BoxGeometry(15.6, 1.0, 0.35), dadoMat);
    doorFrameTop.position.set(0, floorY + 4.9, 6.1);
    studioGroup.add(openDoor, doorFrameTop);

    // 4) Arka Duvar Kurumsal TEKNOFEST AR-GE Panosu + Blueprint Teknik Çizim Panosu
    const signCanvas = document.createElement('canvas'); signCanvas.width = 1024; signCanvas.height = 256;
    {
      const ctx = signCanvas.getContext('2d');
      ctx.fillStyle = '#0f172a'; ctx.fillRect(0, 0, 1024, 256);
      ctx.fillStyle = '#0284c7'; ctx.fillRect(0, 0, 1024, 14);
      ctx.fillStyle = '#f59e0b'; ctx.fillRect(0, 242, 1024, 14);
      // Türk bayrağı amblemi
      ctx.fillStyle = '#dc2626'; ctx.fillRect(36, 56, 140, 94);
      ctx.fillStyle = '#fff'; ctx.beginPath(); ctx.arc(92, 103, 25, 0, Math.PI * 2); ctx.fill();
      ctx.fillStyle = '#dc2626'; ctx.beginPath(); ctx.arc(100, 103, 20, 0, Math.PI * 2); ctx.fill();
      ctx.fillStyle = '#fff'; ctx.beginPath(); ctx.arc(130, 103, 9, 0, Math.PI * 2); ctx.fill();
      ctx.fillStyle = '#f8fafc'; ctx.font = 'bold 52px system-ui, sans-serif'; ctx.textAlign = 'left';
      ctx.fillText('TEKNOFEST İHA AR-GE HANGARI', 205, 114);
      ctx.fillStyle = '#38bdf8'; ctx.font = '600 26px ui-monospace, monospace';
      ctx.fillText('17 ÖZGÜN MİMARİ · VTOL · EDF JET · 6-DOF TEST MERKEZİ', 205, 168);
    }
    const signTex = new THREE.CanvasTexture(signCanvas); signTex.colorSpace = THREE.SRGBColorSpace;
    const hSign = new THREE.Mesh(new THREE.BoxGeometry(5.6, 1.35, 0.08), new THREE.MeshStandardMaterial({ map: signTex, roughness: 0.35 }));
    hSign.position.set(0, floorY + 3.2, -5.72);
    studioGroup.add(hSign);

    // Blueprint teknik pano (sağ arka duvar)
    const bpCanvas = document.createElement('canvas'); bpCanvas.width = 512; bpCanvas.height = 320;
    {
      const ctx = bpCanvas.getContext('2d');
      ctx.fillStyle = '#0c4a6e'; ctx.fillRect(0, 0, 512, 320);
      ctx.strokeStyle = 'rgba(186,230,253,0.18)'; ctx.lineWidth = 1;
      for (let x = 0; x < 512; x += 24) { ctx.beginPath(); ctx.moveTo(x, 0); ctx.lineTo(x, 320); ctx.stroke(); }
      for (let y = 0; y < 320; y += 24) { ctx.beginPath(); ctx.moveTo(0, y); ctx.lineTo(512, y); ctx.stroke(); }
      ctx.strokeStyle = '#e0f2fe'; ctx.lineWidth = 2.5;
      // NACA kanat profili çizimi
      ctx.beginPath(); ctx.moveTo(50, 140); ctx.quadraticCurveTo(180, 65, 450, 140); ctx.quadraticCurveTo(180, 175, 50, 140); ctx.stroke();
      ctx.setLineDash([6, 4]); ctx.beginPath(); ctx.moveTo(35, 140); ctx.lineTo(470, 140); ctx.stroke(); ctx.setLineDash([]);
      ctx.fillStyle = '#bae6fd'; ctx.font = 'bold 18px ui-monospace, monospace';
      ctx.fillText('NACA AERODİNAMİK KESİT & CG ANALİZİ', 38, 42);
      ctx.fillText('CL/CD OPTİMİZASYONU · KARBON SPAR', 38, 285);
    }
    const bpBoard = new THREE.Mesh(new THREE.BoxGeometry(2.3, 1.4, 0.05), new THREE.MeshStandardMaterial({ map: new THREE.CanvasTexture(bpCanvas), roughness: 0.45 }));
    bpBoard.position.set(4.3, floorY + 2.55, -5.72);
    studioGroup.add(bpBoard);

    // 5) Mühendislik Çalışma Tezgâhı + Bilgisayar + Kırmızı Takım Arabası!
    const bench = new THREE.Group(); bench.position.set(-3.9, floorY, -4.7);
    const bTop = new THREE.Mesh(new THREE.BoxGeometry(2.6, 0.08, 0.9), new THREE.MeshStandardMaterial({ color: 0xc29b61, roughness: 0.65 }));
    bTop.position.y = 0.90; bTop.castShadow = true;
    const bFrame = new THREE.Mesh(new THREE.BoxGeometry(2.5, 0.88, 0.82), dadoMat);
    bFrame.position.y = 0.44;
    const mon = new THREE.Mesh(new THREE.BoxGeometry(0.68, 0.42, 0.04), new THREE.MeshStandardMaterial({ color: 0x0f172a, emissive: 0x0ea5e9, emissiveIntensity: 0.35 }));
    mon.position.set(-0.4, 1.22, -0.2);
    const monStand = new THREE.Mesh(new THREE.BoxGeometry(0.08, 0.2, 0.08), trussMat);
    monStand.position.set(-0.4, 1.0, -0.2);
    bench.add(bTop, bFrame, mon, monStand);
    studioGroup.add(bench);

    // Kırmızı 6 çekmeceli takım arabası (Tool Chest)
    const chest = new THREE.Group(); chest.position.set(-1.9, floorY, -4.85);
    const cBody = new THREE.Mesh(new THREE.BoxGeometry(0.95, 1.02, 0.58), new THREE.MeshStandardMaterial({ color: 0xdc2626, roughness: 0.35, metalness: 0.35 }));
    cBody.position.y = 0.56; cBody.castShadow = true;
    for (let d = 0; d < 5; d++) {
      const handle = new THREE.Mesh(new THREE.BoxGeometry(0.74, 0.025, 0.03), new THREE.MeshStandardMaterial({ color: 0xe2e8f0, metalness: 0.85, roughness: 0.2 }));
      handle.position.set(0, 0.22 + d * 0.17, 0.30); chest.add(handle);
    }
    chest.add(cBody);
    studioGroup.add(chest);

    // 4 köşe güvenlik dubası / bariyer direği
    for (const [bx, bz] of [[-2.6, -2.6], [2.6, -2.6], [-2.6, 2.6], [2.6, 2.6]]) {
      const post = new THREE.Mesh(new THREE.CylinderGeometry(0.035, 0.045, 0.85, 10), new THREE.MeshStandardMaterial({ color: 0xf59e0b, roughness: 0.4 }));
      post.position.set(bx, floorY + 0.425, bz);
      const base = new THREE.Mesh(new THREE.CylinderGeometry(0.14, 0.16, 0.05, 12), dadoMat);
      base.position.set(bx, floorY + 0.025, bz);
      studioGroup.add(post, base);
    }

    // 6) Hangar İçi Aydınlık 3-Noktalı Stüdyo Işıkları!
    const hLight1 = new THREE.PointLight(0xffffff, 24, 18, 1.2); hLight1.position.set(0, floorY + 4.4, 0.6);
    const hLight2 = new THREE.PointLight(0xe0f2fe, 16, 16, 1.3); hLight2.position.set(-4.2, floorY + 3.8, -2.2);
    const hLight3 = new THREE.PointLight(0xfff7ed, 16, 16, 1.3); hLight3.position.set(4.2, floorY + 3.8, 2.2);
    studioGroup.add(hLight1, hLight2, hLight3);
  }
  studioGroup.visible = false;
  scene.add(studioGroup);

  function resetGates() {
    gates.forEach((gt, i) => {
      gt.passed = false; const active = i === 0;
      gt.mat.color.setHex(active ? 0x22d3ee : 0xf59e0b); gt.mat.opacity = active ? 0.85 : 0.35;
      gt.beamMat.color.setHex(active ? 0x22d3ee : 0xf59e0b); gt.beamMat.opacity = active ? 0.35 : 0.14;
    });
  }

  /* ---- 13) GÜNÜN SAATİ / ATMOSFER YÖNETİMİ ---- */
  let currentTod = 'day';
  function setTimeOfDay(tod, sun, hemi, isHangar) {
    currentTod = tod;
    if (tod === 'day') {
      skyMat.uniforms.sunDir.value.set(0.55, 0.36, -0.45).normalize();
      skyMat.uniforms.zenith.value.setHex(0x133e76);
      skyMat.uniforms.horizon.value.setHex(0x9ac4e6);
      skyMat.uniforms.haze.value.setHex(0xf0dfc8);
      skyMat.uniforms.sunGlow.value.setHex(0xffdb9e);
      skyMat.uniforms.sunPower.value = 0.48;
      starMat.opacity = 0.0;
      cloudMat.color.setHex(0xffffff);
      waterMat.color.setHex(0x1d5a7c);
      sun.color.setHex(0xfff1dc); sun.intensity = 2.35;
      hemi.color.setHex(0xe0f2fe); hemi.groundColor.setHex(0x3b4938); hemi.intensity = 0.94;
      scene.fog.color.setHex(0xc4d9eb);
      if (!isHangar) scene.background.setHex(0x7cb0d9);
      edgeLightMat.emissiveIntensity = 0.55;
      padLightMat.emissiveIntensity = 1.2;
      nightApronLight.intensity = 0; nightRunwayLight.intensity = 0;
    } else if (tod === 'sunset') {
      skyMat.uniforms.sunDir.value.set(0.86, 0.09, -0.42).normalize();
      skyMat.uniforms.zenith.value.setHex(0x1c1b42);
      skyMat.uniforms.horizon.value.setHex(0xd96b43);
      skyMat.uniforms.haze.value.setHex(0xffb470);
      skyMat.uniforms.sunGlow.value.setHex(0xff7e33);
      skyMat.uniforms.sunPower.value = 0.85;
      starMat.opacity = 0.25;
      cloudMat.color.setHex(0xffcca8);
      waterMat.color.setHex(0x4b3b54);
      sun.color.setHex(0xff9b54); sun.intensity = 1.85;
      hemi.color.setHex(0xffc99e); hemi.groundColor.setHex(0x2d2433); hemi.intensity = 0.72;
      scene.fog.color.setHex(0xc97b5d);
      if (!isHangar) scene.background.setHex(0x6e4352);
      edgeLightMat.emissiveIntensity = 1.8;
      padLightMat.emissiveIntensity = 2.4;
      nightApronLight.intensity = 18; nightRunwayLight.intensity = 12;
    } else {
      // Gece uçuşu!
      skyMat.uniforms.sunDir.value.set(-0.4, 0.55, 0.4).normalize();
      skyMat.uniforms.zenith.value.setHex(0x030712);
      skyMat.uniforms.horizon.value.setHex(0x0d1b33);
      skyMat.uniforms.haze.value.setHex(0x162845);
      skyMat.uniforms.sunGlow.value.setHex(0x93c5fd);
      skyMat.uniforms.sunPower.value = 0.12;
      starMat.opacity = 0.92;
      cloudMat.color.setHex(0x1e293b);
      waterMat.color.setHex(0x091526);
      sun.color.setHex(0x93c5fd); sun.intensity = 0.52;
      hemi.color.setHex(0x1e3a5f); hemi.groundColor.setHex(0x090d16); hemi.intensity = 0.42;
      scene.fog.color.setHex(0x0a1324);
      if (!isHangar) scene.background.setHex(0x060c18);
      edgeLightMat.emissiveIntensity = 4.2;
      padLightMat.emissiveIntensity = 4.2;
      nightApronLight.intensity = 55; nightRunwayLight.intensity = 38;
    }
  }

  function updateEnv(t, dt) {
    sock.rotation.y = Math.sin(t * 2.1) * 0.16;
    radar.rotation.y += dt * 1.1;
    catBeaconMat.emissiveIntensity = 0.8 + 1.2 * Math.abs(Math.sin(t * 5.0));
    waterMat.roughness = 0.10 + 0.04 * Math.sin(t * 1.8);

    // Sıralı ALS yaklaşma ışıkları (pist 09'a doğru akan çakar!)
    const activeRabbit = Math.floor(t * 10) % alsLights.length;
    for (const al of alsLights) {
      const isLit = (alsLights.length - 1 - al.idx) === activeRabbit;
      al.mesh.scale.setScalar(isLit ? (currentTod === 'night' ? 2.4 : 1.5) : 0.7);
      al.mat.color.setHex(isLit ? 0xffffff : (currentTod === 'night' ? 0x38bdf8 : 0x64748b));
    }

    // Termik halkalarının yükselme animasyonu
    if (thermalGroup.visible) {
      for (const tr of thermalRings) {
        const p = (tr.phase + t * 0.085) % 1;
        const gy = terrainHeight(tr.th.x, tr.th.z);
        tr.mesh.position.set(tr.th.x, gy + 8 + p * (tr.th.topY - 12), tr.th.z);
        const s = 0.8 + p * 0.75;
        tr.mesh.scale.setScalar(s);
      }
    }

    // Hedef dumanı
    for (const sp of smokePuffs) {
      const p = (sp.phase + t * 0.14) % 1;
      sp.mesh.position.set(targetPos.x + 8.5 + p * 11 + Math.sin(t * 1.5 + sp.phase * 9) * 0.8, 0.5 + p * 15, targetPos.z - 8.5 + p * 5);
      const sc = 0.55 + p * 2.6; sp.mesh.scale.set(sc, sc * 0.8, sc); sp.mesh.material.opacity = (1 - p) * 0.30;
    }

    // Parçacık efektleri (lastik dumanı, kırım enkazı, yük tozu)
    for (let i = fxList.length - 1; i >= 0; i--) {
      const f = fxList[i];
      f.life -= dt;
      if (f.life <= 0) {
        worldGroup.remove(f.mesh); f.mat.dispose(); fxList.splice(i, 1); continue;
      }
      f.vel[1] -= f.gravity * dt;
      f.mesh.position.x += f.vel[0] * dt;
      f.mesh.position.y += f.vel[1] * dt;
      f.mesh.position.z += f.vel[2] * dt;
      const gy = terrainHeight(f.mesh.position.x, f.mesh.position.z);
      if (f.isDebris && f.mesh.position.y < gy + 0.06) {
        f.mesh.position.y = gy + 0.06;
        f.vel[0] *= 0.65; f.vel[1] = Math.abs(f.vel[1]) * 0.3; f.vel[2] *= 0.65;
      }
      if (f.spin) {
        f.mesh.rotation.x += f.spin[0] * dt; f.mesh.rotation.y += f.spin[1] * dt; f.mesh.rotation.z += f.spin[2] * dt;
      } else {
        const ratio = 1 - f.life / f.maxLife;
        f.mesh.scale.setScalar(f.size * (1 + ratio * f.grow));
        f.mat.opacity = Math.max(0, (1 - ratio) * 0.68);
      }
    }
  }

  return {
    worldGroup, studioGroup, gates, targetPos, thermals, thermalGroup,
    droppedPod, ccipRing, trails, pushTrail, clearTrails, resetGates, catapult,
    updateEnv, terrainHeight, sampleThermal, setTimeOfDay,
    spawnTouchdownPuff, spawnCrashBurst, spawnImpactDust, spawnWaterSplash, clearFx,
  };
}
