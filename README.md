# TEKNOFEST İHA Filosu v2.0 PRO — 11 Özgün Model (VTOL Dahil), Parametrik Tasarım Atölyesi & 6-DOF Simülatör

Tarayıcıda çalışan, **şerit teorisi (strip theory)** tabanlı gerçek zamanlı **6 serbestlik dereceli (6-DOF)** sabit kanat & QuadPlane VTOL İHA tasarım stüdyosu ve otonom görev simülatörü.

## Özellikler (v2.0 PRO)
- **11 Özgün ve Üretilebilir İHA Modeli:** ŞAHİN-V, KARAYEL-T, ATMACA-2B, BORA-F, KARTAL-M2, TURNA-K, ALBATROS-G, DELİCE-W, ANKA-U, DOĞAN-STOL ve **11. Model SUNGUR-VTOL (4+1 QuadPlane Hibrit Dikey Kalkış/İniş)**.
- **Canlı Parametrik Tasarım Atölyesi & X-Ray İç Yapı (`U`):** Kanat açıklığı, veter, NACA kambur/kalınlık, dihedral, batarya CG kaydırma, motor itkisi, faydalı yük ve renkleri canlı değiştirip anında 3B modelde, X-Ray iç iskelette (karbon spar, 16 rib, hareketli LiPo pil, Pixhawk) ve 6-DOF fizikte test etme + `localStorage` özel model kaydetme.
- **Gelişmiş Fizik & Otonom TEKNOFEST Görev Modları (`M`):** Tam Manuel, FBWA, **Tam Otonom AUTO** (otonom kalkış/VTOL geçiş → 6 pilon → CCIP otomatik yük bırakma → otomatik iniş) ve **RTL (Eve Dön)**, 3 kademeli **Flap (`N`: 0°/15°/35°)**, canlı **LiPo voltaj/akım/pil tüketimi**, termik yükseliciler + vario sesi, lastik iniş dumanı & kırım parçalanma efektleri.
- **Yer Kontrol İstasyonu (GCS) & Atmosfer:** Canlı **GCS Taktik Radar**, aşağı bakan stabilize **EO Gimbal Görev Kamerası (PiP, `P`)**, **Gündüz / Gün Batımı / Gece (`L`)** (ALS sıralı yaklaşma ışıkları + uçak iniş farı/strobe LED'ler).
- **Aerodinamik Polar Grafikler & 1:1 Üretim Çıktısı:** Canlı `CL/CD vs AoA` ve `L/D-Güç vs Hız` grafikleri, **1:1 mm Lazer / Sıcak Tel Kesim Şablonu (`.SVG`)** ve **3B Model (`.GLB`)** dışa aktarım.

## Çalıştırma
```bash
python -m http.server 8791
```
Tarayıcıda `http://localhost:8791/index.html` adresini açın.
