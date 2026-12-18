// TEKNOFEST İHA Stüdyo Modülü:
// 1) Canlı Aerodinamik Polar Grafikler (CL-CD-Alpha & L/D-Güç vs Hız)
// 2) Gerçek 1:1 mm Ölçekli 2D Sıcak Tel / Lazer Kesim Şablonu (.SVG Dışa Aktarım)
// 3) Yer Kontrol İstasyonu (GCS) Taktik Radar Haritası

import { computePolars, wingStation, DEG } from './physics.js';
import { nacaProfile } from './aircraftMesh.js';

/* ==================== 1) CANLI AERODİNAMİK POLAR GRAFİKLER ==================== */
export function drawPolarCharts(clCanvas, ldCanvas, model, liveAoADeg = null, liveSpeedMs = null) {
  if (!clCanvas || !ldCanvas) return;
  const polars = model._polars || (model._polars = computePolars(model));

  // --- Grafik 1: CL & CD*10 vs Hücum Açısı (AoA) ---
  {
    const ctx = clCanvas.getContext('2d');
    const W = clCanvas.width, H = clCanvas.height;
    ctx.clearRect(0, 0, W, H);
    ctx.fillStyle = '#09101a'; ctx.fillRect(0, 0, W, H);

    const pad = { l: 34, r: 12, t: 18, b: 22 };
    const pw = W - pad.l - pad.r, ph = H - pad.t - pad.b;
    const xOf = (deg) => pad.l + ((deg + 6) / 26) * pw;
    const yOf = (val) => pad.t + ph - ((val + 0.4) / 2.2) * ph;

    // Izgara
    ctx.strokeStyle = 'rgba(148,163,184,0.14)'; ctx.lineWidth = 1;
    for (let deg = -5; deg <= 20; deg += 5) {
      const x = xOf(deg); ctx.beginPath(); ctx.moveTo(x, pad.t); ctx.lineTo(x, pad.t + ph); ctx.stroke();
    }
    for (let v = 0; v <= 1.6; v += 0.4) {
      const y = yOf(v); ctx.beginPath(); ctx.moveTo(pad.l, y); ctx.lineTo(pad.l + pw, y); ctx.stroke();
    }
    // Sıfır çizgisi
    ctx.strokeStyle = 'rgba(148,163,184,0.35)';
    ctx.beginPath(); ctx.moveTo(pad.l, yOf(0)); ctx.lineTo(pad.l + pw, yOf(0)); ctx.stroke();

    // CL Eğrisi (Cyan)
    ctx.strokeStyle = '#22d3ee'; ctx.lineWidth = 2; ctx.beginPath();
    polars.alphaCurve.forEach((pt, i) => {
      const x = xOf(pt.deg), y = yOf(pt.CL);
      if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
    });
    ctx.stroke();

    // CD * 10 Eğrisi (Amber)
    ctx.strokeStyle = '#f59e0b'; ctx.lineWidth = 1.6; ctx.beginPath();
    polars.alphaCurve.forEach((pt, i) => {
      const x = xOf(pt.deg), y = yOf(Math.min(1.75, pt.CD * 10));
      if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
    });
    ctx.stroke();

    // Maksimum CL (Stall) noktası
    let bestCL = polars.alphaCurve[0];
    for (const pt of polars.alphaCurve) if (pt.CL > bestCL.CL) bestCL = pt;
    ctx.fillStyle = '#f43f5e';
    ctx.beginPath(); ctx.arc(xOf(bestCL.deg), yOf(bestCL.CL), 3.6, 0, Math.PI * 2); ctx.fill();

    // Canlı uçuş AoA noktası
    if (liveAoADeg !== null && Number.isFinite(liveAoADeg)) {
      const lx = xOf(Math.max(-6, Math.min(20, liveAoADeg)));
      ctx.strokeStyle = 'rgba(52,211,153,0.75)'; ctx.setLineDash([3, 3]);
      ctx.beginPath(); ctx.moveTo(lx, pad.t); ctx.lineTo(lx, pad.t + ph); ctx.stroke();
      ctx.setLineDash([]);
    }

    // Başlık & Eksen yazıları
    ctx.fillStyle = '#e2e8f0'; ctx.font = '600 10px ui-monospace, monospace';
    ctx.fillText('CL (Cyan) · CD×10 (Amber) vs AoA°', pad.l, 12);
    ctx.fillStyle = '#94a3b8'; ctx.font = '9px ui-monospace, monospace';
    ctx.fillText('-5°', xOf(-5) - 6, H - 6);
    ctx.fillText('0°', xOf(0) - 4, H - 6);
    ctx.fillText('10°', xOf(10) - 6, H - 6);
    ctx.fillText('20°', xOf(20) - 10, H - 6);
    ctx.fillText('1.6', 4, yOf(1.6) + 3);
    ctx.fillText('0.8', 4, yOf(0.8) + 3);
    ctx.fillText('0.0', 4, yOf(0) + 3);
    ctx.fillStyle = '#f43f5e';
    ctx.fillText(`CLmax ${bestCL.CL.toFixed(2)} @${bestCL.deg}°`, xOf(bestCL.deg) - 48, yOf(bestCL.CL) - 6);
  }

  // --- Grafik 2: L/D & Elektrik Gücü (W) vs Hız (km/s) ---
  {
    const ctx = ldCanvas.getContext('2d');
    const W = ldCanvas.width, H = ldCanvas.height;
    ctx.clearRect(0, 0, W, H);
    ctx.fillStyle = '#09101a'; ctx.fillRect(0, 0, W, H);

    const sc = polars.speedCurve;
    if (sc.length < 2) return;
    const minK = sc[0].kmh, maxK = sc[sc.length - 1].kmh;
    const maxLD = Math.max(10, ...sc.map(p => p.LD)) * 1.12;
    const maxP = Math.max(60, ...sc.map(p => p.Pelec)) * 1.12;

    const pad = { l: 32, r: 32, t: 18, b: 22 };
    const pw = W - pad.l - pad.r, ph = H - pad.t - pad.b;
    const xOf = (k) => pad.l + ((k - minK) / Math.max(1, maxK - minK)) * pw;
    const yLD = (v) => pad.t + ph - (v / maxLD) * ph;
    const yP  = (v) => pad.t + ph - (v / maxP) * ph;

    ctx.strokeStyle = 'rgba(148,163,184,0.14)'; ctx.lineWidth = 1;
    for (let i = 0; i <= 4; i++) {
      const y = pad.t + (ph * i) / 4;
      ctx.beginPath(); ctx.moveTo(pad.l, y); ctx.lineTo(pad.l + pw, y); ctx.stroke();
    }

    // L/D Eğrisi (Yeşil)
    ctx.strokeStyle = '#34d399'; ctx.lineWidth = 2; ctx.beginPath();
    sc.forEach((pt, i) => {
      const x = xOf(pt.kmh), y = yLD(pt.LD);
      if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
    });
    ctx.stroke();

    // Güç (W) Eğrisi (Turuncu)
    ctx.strokeStyle = '#fb923c'; ctx.lineWidth = 1.7; ctx.beginPath();
    sc.forEach((pt, i) => {
      const x = xOf(pt.kmh), y = yP(pt.Pelec);
      if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
    });
    ctx.stroke();

    // Seyir hızı (Vcruise) dikey çizgisi
    const vcX = xOf(model.spec.Vcruise * 3.6);
    ctx.strokeStyle = 'rgba(34,211,238,0.5)'; ctx.setLineDash([3, 3]);
    ctx.beginPath(); ctx.moveTo(vcX, pad.t); ctx.lineTo(vcX, pad.t + ph); ctx.stroke();
    ctx.setLineDash([]);

    if (liveSpeedMs !== null && liveSpeedMs * 3.6 >= minK) {
      const lx = xOf(Math.min(maxK, liveSpeedMs * 3.6));
      ctx.strokeStyle = '#ffffff'; ctx.lineWidth = 1.4;
      ctx.beginPath(); ctx.moveTo(lx, pad.t); ctx.lineTo(lx, pad.t + ph); ctx.stroke();
    }

    ctx.fillStyle = '#e2e8f0'; ctx.font = '600 10px ui-monospace, monospace';
    ctx.fillText('L/D (Yeşil) · Güç W (Turuncu) vs Hız', pad.l, 12);
    ctx.fillStyle = '#94a3b8'; ctx.font = '9px ui-monospace, monospace';
    ctx.fillText(Math.round(minK) + '', pad.l - 4, H - 6);
    ctx.fillText(Math.round((minK + maxK) * 0.5) + ' km/s', pad.l + pw * 0.42, H - 6);
    ctx.fillText(Math.round(maxK) + '', pad.l + pw - 14, H - 6);
    ctx.fillStyle = '#34d399'; ctx.fillText(maxLD.toFixed(0), 4, pad.t + 6);
    ctx.fillStyle = '#fb923c'; ctx.fillText(Math.round(maxP) + 'W', W - 30, pad.t + 6);
  }
}

/* ==================== 2) 1:1 MM 2D LAZER / SICAK TEL KESİM SVG ŞABLONU ==================== */
export function exportCutSheetSVG(model) {
  const sp = model.spec;
  const foil = sp.wing.foil || [0.022, 0.40, 0.11];
  const prof = nacaProfile(foil[0], foil[1], foil[2], 32);
  const symProf = nacaProfile(0, 0, 0.09, 24);
  const nacaCode = `${Math.round(foil[0] * 100)}${Math.round(foil[1] * 10)}${String(Math.round(foil[2] * 100)).padStart(2, '0')}`;

  // Çizim birimi: 1 SVG birimi = 1 mm! (A1/A2 kesim paftası: 1180 x 620 mm)
  const W = 1180, H = 620;
  const elems = [];

  elems.push(`<rect x="0" y="0" width="${W}" height="${H}" fill="#ffffff"/>`);
  elems.push(`<rect x="10" y="10" width="${W - 20}" height="${H - 20}" fill="none" stroke="#0f172a" stroke-width="1.2"/>`);

  // Yardımcı: Profil çizici (1:1 mm)
  function drawFoilCard(ox, oy, chordMm, profilePts, title, sparDiaMm = 8) {
    const pts = profilePts.map(([px, py]) => `${(ox + px * chordMm).toFixed(2)},${(oy - py * chordMm).toFixed(2)}`).join(' ');
    elems.push(`<polygon points="${pts}" fill="#f8fafc" stroke="#dc2626" stroke-width="0.9"/>`);
    // Kord çizgisi
    elems.push(`<line x1="${ox - 8}" y1="${oy}" x2="${ox + chordMm + 8}" y2="${oy}" stroke="#94a3b8" stroke-width="0.45" stroke-dasharray="4 3"/>`);
    // Spar deliği (%28 chord)
    const sx = ox + chordMm * 0.28;
    elems.push(`<circle cx="${sx.toFixed(2)}" cy="${oy.toFixed(2)}" r="${(sparDiaMm * 0.5).toFixed(2)}" fill="none" stroke="#0284c7" stroke-width="0.8"/>`);
    // Yardımcı arka spar (%64 chord)
    const sx2 = ox + chordMm * 0.64;
    elems.push(`<circle cx="${sx2.toFixed(2)}" cy="${oy.toFixed(2)}" r="2.2" fill="none" stroke="#0284c7" stroke-width="0.6"/>`);
    // Yazılar
    elems.push(`<text x="${ox}" y="${oy - chordMm * 0.14 - 10}" font-family="Consolas,monospace" font-size="11" font-weight="bold" fill="#0f172a">${title} — Veter: ${chordMm.toFixed(1)} mm (Ölçek 1:1)</text>`);
    elems.push(`<text x="${sx - 12}" y="${oy + chordMm * 0.12 + 12}" font-family="Consolas,monospace" font-size="8.5" fill="#0284c7">Ø${sparDiaMm}mm Spar</text>`);
  }

  const pRoot = wingStation(0.0, sp), pMid = wingStation(0.5, sp), pTip = wingStation(1.0, sp);
  drawFoilCard(40, 105, pRoot.chord * 1000, prof, `KÖK SİNİRİ (NACA ${nacaCode})`, 8);
  drawFoilCard(40, 225, pMid.chord * 1000, prof, `ORTA SİNİRİ (t=50%)`, 8);
  drawFoilCard(40, 330, pTip.chord * 1000, prof, `UÇ SİNİRİ (t=100%)`, 6);
  if (sp.tail) {
    drawFoilCard(40, 425, sp.tail.rootC * 1000, symProf, `KUYRUK PROFİLİ (NACA 0009)`, 4);
  }

  // Sağ Üst: Üstten Yarı-Kanat Planı (Ölçek 1:2, yani 0.5 mm/mm)
  const planOx = 420, planOy = 85, scale = 0.52;
  const lePts = [], tePts = [];
  for (let i = 0; i <= 24; i++) {
    const st = wingStation(i / 24, sp);
    const x = planOx + st.z * 1000 * scale;
    const yLE = planOy + (st.sLE - sp.wing.rootS) * 1000 * scale;
    const yTE = yLE + st.chord * 1000 * scale;
    lePts.push(`${x.toFixed(1)},${yLE.toFixed(1)}`);
    tePts.unshift(`${x.toFixed(1)},${yTE.toFixed(1)}`);
  }
  elems.push(`<polygon points="${lePts.concat(tePts).join(' ')}" fill="#f1f5f9" stroke="#0f172a" stroke-width="1.1"/>`);

  // Rib çizgileri & Spar eksenleri
  const sparPath = [];
  for (let r = 0; r <= 8; r++) {
    const st = wingStation(r / 8, sp);
    const x = planOx + st.z * 1000 * scale;
    const yLE = planOy + (st.sLE - sp.wing.rootS) * 1000 * scale;
    const yTE = yLE + st.chord * 1000 * scale;
    elems.push(`<line x1="${x.toFixed(1)}" y1="${yLE.toFixed(1)}" x2="${x.toFixed(1)}" y2="${yTE.toFixed(1)}" stroke="#94a3b8" stroke-width="0.6" stroke-dasharray="3 2"/>`);
    sparPath.push(`${x.toFixed(1)},${(yLE + st.chord * 0.28 * 1000 * scale).toFixed(1)}`);
  }
  elems.push(`<polyline points="${sparPath.join(' ')}" fill="none" stroke="#0284c7" stroke-width="2.0"/>`);

  // CG ve NP Referans Çizgileri
  const yCG = planOy + (model.mp.cgS - sp.wing.rootS) * 1000 * scale;
  const yNP = planOy + (model.stab.sNP - sp.wing.rootS) * 1000 * scale;
  elems.push(`<line x1="${planOx - 16}" y1="${yCG.toFixed(1)}" x2="${planOx + 160}" y2="${yCG.toFixed(1)}" stroke="#06b6d4" stroke-width="1.3"/>`);
  elems.push(`<text x="${planOx + 164}" y="${yCG + 4}" font-family="Consolas,monospace" font-size="10" font-weight="bold" fill="#0891b2">CG (${(model.mp.cgS * 1000).toFixed(0)} mm)</text>`);
  elems.push(`<line x1="${planOx - 16}" y1="${yNP.toFixed(1)}" x2="${planOx + 160}" y2="${yNP.toFixed(1)}" stroke="#e11d48" stroke-width="1.1" stroke-dasharray="4 2"/>`);
  elems.push(`<text x="${planOx + 164}" y="${yNP + 4}" font-family="Consolas,monospace" font-size="10" font-weight="bold" fill="#e11d48">NP (${(model.stab.sNP * 1000).toFixed(0)} mm · SM %${(model.stab.sm * 100).toFixed(1)})</text>`);

  elems.push(`<text x="${planOx}" y="52" font-family="Consolas,monospace" font-size="12" font-weight="bold" fill="#0f172a">ÜSTTEN YARI KANAT PLANI (ÖLÇEK 1:2) — Yarı Açıklık: ${(sp.wing.halfSpan * 1000).toFixed(0)} mm</text>`);

  // Sağ Alt: TEKNOFEST Mühendislik Antet Kutusu
  const bx = 420, by = 435;
  elems.push(`<rect x="${bx}" y="${by}" width="730" height="155" fill="#f8fafc" stroke="#0f172a" stroke-width="1.2"/>`);
  elems.push(`<rect x="${bx}" y="${by}" width="730" height="28" fill="#0f172a"/>`);
  elems.push(`<text x="${bx + 14}" y="${by + 19}" font-family="Consolas,monospace" font-size="13" font-weight="bold" fill="#f8fafc">TEKNOFEST İHA ÜRETİM &amp; KESİM PAFTASI — ${sp.code || 'TF'} · ${sp.name}</text>`);
  const specsLeft = [
    `Kanat Açıklığı : ${(model.span * 1000).toFixed(0)} mm (${model.span.toFixed(2)} m)`,
    `Kanat Alanı / AR: ${model.Sref.toFixed(3)} m² / AR ${model.arEff.toFixed(1)}`,
    `Profil / Kök-Uç : NACA ${nacaCode} · ${(pRoot.chord * 1000).toFixed(0)} → ${(pTip.chord * 1000).toFixed(0)} mm`,
    `Dihedral / Wash : ${(sp.wing.dihedral / DEG).toFixed(1)}° / ${(sp.wing.washout / DEG).toFixed(1)}°`,
    `Kesim Notu      : Kırmızı=Kesim Çizgisi (1:1 mm) · Mavi=Karbon Spar Deliği`,
  ];
  const specsRight = [
    `Toplam Kütle   : ${model.mp.M.toFixed(2)} kg (Yük: ${(sp.payload.m * 1000).toFixed(0)} g)`,
    `CG / NP / SM%  : ${(model.mp.cgS * 1000).toFixed(0)} mm / ${(model.stab.sNP * 1000).toFixed(0)} mm / %${(model.stab.sm * 100).toFixed(1)}`,
    `Stall / Max Hız: ${(model.stall.Vs * 3.6).toFixed(0)} km/s / ${(model.vMax * 3.6).toFixed(0)} km/s`,
    `L/D & Menzil   : ${model.trim.LD.toFixed(1)} · ~${model.enduranceMin.toFixed(0)} dk`,
    `Batarya Konumu : Burundan ${(model.battS * 1000).toFixed(0)} mm`,
  ];
  specsLeft.forEach((line, i) => elems.push(`<text x="${bx + 14}" y="${by + 52 + i * 21}" font-family="Consolas,monospace" font-size="10.5" fill="#1e293b">${line}</text>`));
  specsRight.forEach((line, i) => elems.push(`<text x="${bx + 390}" y="${by + 52 + i * 21}" font-family="Consolas,monospace" font-size="10.5" fill="#1e293b">${line}</text>`));

  const svg = `<?xml version="1.0" encoding="UTF-8"?>\n<svg xmlns="http://www.w3.org/2000/svg" width="${W}mm" height="${H}mm" viewBox="0 0 ${W} ${H}">\n${elems.join('\n')}\n</svg>`;
  const blob = new Blob([svg], { type: 'image/svg+xml;charset=utf-8' });
  const a = document.createElement('a');
  a.href = URL.createObjectURL(blob);
  a.download = `${sp.id}_1to1_kesim_plani.svg`;
  a.click();
}

/* ==================== 3) YER KONTROL İSTASYONU (GCS) TAKTİK RADARI ==================== */
export function drawRadar(canvas, sim, world, trailPts, windCfg, nextGateIdx, autoModeLabel) {
  if (!canvas) return;
  const ctx = canvas.getContext('2d');
  const W = canvas.width, H = canvas.height;
  const cx = W * 0.5, cy = H * 0.5;
  const rangeM = 460; // Yarıçap 460 m
  const sc = (W * 0.45) / rangeM;

  ctx.clearRect(0, 0, W, H);
  // Radar zemin
  ctx.fillStyle = 'rgba(7,13,20,0.92)';
  ctx.fillRect(0, 0, W, H);

  // Dünya -> Radar koordinatı (Merkez pist ortası x=30, z=-75 olacak şekilde tüm parkur net sığar!)
  const ox = 35, oz = -65;
  const toR = (wx, wz) => [cx + (wx - ox) * sc, cy + (wz - oz) * sc];

  // Mesafe halkaları & artı eksenler
  ctx.strokeStyle = 'rgba(34,211,238,0.14)'; ctx.lineWidth = 1;
  for (const r of [0.33, 0.66, 0.96]) {
    ctx.beginPath(); ctx.arc(cx, cy, W * 0.47 * r, 0, Math.PI * 2); ctx.stroke();
  }
  ctx.beginPath(); ctx.moveTo(cx, 6); ctx.lineTo(cx, H - 6); ctx.moveTo(6, cy); ctx.lineTo(W - 6, cy); ctx.stroke();

  // Termikler (kesikli yeşil halkalar)
  if (world.thermalGroup?.visible && world.thermals) {
    ctx.strokeStyle = 'rgba(52,211,153,0.42)'; ctx.setLineDash([2, 2]);
    for (const th of world.thermals) {
      const [tx, ty] = toR(th.x, th.z);
      ctx.beginPath(); ctx.arc(tx, ty, th.r * sc, 0, Math.PI * 2); ctx.stroke();
    }
    ctx.setLineDash([]);
  }

  // Pist 09-27
  const [rx1, ry1] = toR(-180, 0), [rx2, ry2] = toR(180, 0);
  ctx.strokeStyle = '#94a3b8'; ctx.lineWidth = 4;
  ctx.beginPath(); ctx.moveTo(rx1, ry1); ctx.lineTo(rx2, ry2); ctx.stroke();
  ctx.strokeStyle = '#f8fafc'; ctx.lineWidth = 1; ctx.setLineDash([3, 3]);
  ctx.beginPath(); ctx.moveTo(rx1, ry1); ctx.lineTo(rx2, ry2); ctx.stroke();
  ctx.setLineDash([]);

  // VTOL H-Pad
  const [hx, hy] = toR(-116, -16);
  ctx.fillStyle = '#06b6d4'; ctx.fillRect(hx - 3, hy - 3, 6, 6);

  // Hedef Alanı
  const [tx, ty] = toR(world.targetPos.x, world.targetPos.z);
  ctx.strokeStyle = '#ef4444'; ctx.lineWidth = 1.5;
  ctx.beginPath(); ctx.arc(tx, ty, 5, 0, Math.PI * 2); ctx.stroke();
  ctx.beginPath(); ctx.moveTo(tx - 6, ty); ctx.lineTo(tx + 6, ty); ctx.moveTo(tx, ty - 6); ctx.lineTo(tx, ty + 6); ctx.stroke();

  // Pilon Rota Çizgisi & Pilon Noktaları
  ctx.strokeStyle = 'rgba(245,158,11,0.32)'; ctx.lineWidth = 1; ctx.beginPath();
  world.gates.forEach((gt, i) => {
    const [gx, gy] = toR(gt.pos.x, gt.pos.z);
    if (i === 0) ctx.moveTo(gx, gy); else ctx.lineTo(gx, gy);
  });
  ctx.stroke();

  world.gates.forEach((gt, i) => {
    const [gx, gy] = toR(gt.pos.x, gt.pos.z);
    const isNext = i === nextGateIdx;
    ctx.fillStyle = gt.passed ? '#34d399' : (isNext ? '#22d3ee' : '#f59e0b');
    ctx.beginPath(); ctx.arc(gx, gy, isNext ? 4.5 : 3.0, 0, Math.PI * 2); ctx.fill();
    if (isNext) {
      ctx.strokeStyle = '#22d3ee'; ctx.lineWidth = 1.2;
      ctx.beginPath(); ctx.arc(gx, gy, 7.5, 0, Math.PI * 2); ctx.stroke();
    }
  });

  // Uçuş İzi (Breadcrumb)
  if (trailPts.length > 1) {
    ctx.strokeStyle = 'rgba(56,189,248,0.62)'; ctx.lineWidth = 1.3; ctx.beginPath();
    for (let i = 0; i < trailPts.length; i++) {
      const [px, py] = toR(trailPts[i][0], trailPts[i][1]);
      if (i === 0) ctx.moveTo(px, py); else ctx.lineTo(px, py);
    }
    ctx.stroke();
  }

  // Uçak İkonu (Yönüne göre dönen)
  const S = sim.S;
  const [px, py] = toR(S.p[0], S.p[2]);
  const f = [
    1 - 2 * (S.q[2] * S.q[2] + S.q[3] * S.q[3]),
    2 * (S.q[1] * S.q[3] - S.q[0] * S.q[2]),
  ];
  const ang = Math.atan2(f[1], f[0]);
  ctx.save();
  ctx.translate(Math.max(8, Math.min(W - 8, px)), Math.max(8, Math.min(H - 8, py)));
  ctx.rotate(ang);
  ctx.fillStyle = S.crashed ? '#f43f5e' : '#ffffff';
  ctx.beginPath();
  ctx.moveTo(7, 0); ctx.lineTo(-4, -5); ctx.lineTo(-2, 0); ctx.lineTo(-4, 5); ctx.closePath();
  ctx.fill();
  ctx.restore();

  // Rüzgâr oku (sağ üst)
  if (windCfg && windCfg.speed > 0.1) {
    ctx.save();
    ctx.translate(W - 22, 22);
    ctx.rotate(windCfg.dir || 0.45);
    ctx.strokeStyle = '#38bdf8'; ctx.lineWidth = 1.6;
    ctx.beginPath(); ctx.moveTo(-9, 0); ctx.lineTo(9, 0); ctx.lineTo(4, -4); ctx.moveTo(9, 0); ctx.lineTo(4, 4); ctx.stroke();
    ctx.restore();
    ctx.fillStyle = '#94a3b8'; ctx.font = '600 8.5px ui-monospace, monospace';
    ctx.fillText(windCfg.speed.toFixed(0) + 'm/s', W - 34, 38);
  }

  // Üst/Alt etiketler
  ctx.fillStyle = '#22d3ee'; ctx.font = '700 9.5px ui-monospace, monospace';
  ctx.fillText('GCS RADAR · 900m', 7, 13);
  if (autoModeLabel) {
    ctx.fillStyle = '#f59e0b'; ctx.font = '700 9px ui-monospace, monospace';
    ctx.fillText(autoModeLabel, 7, H - 7);
  }
}
