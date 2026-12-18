# TEKNOFEST İHA Filosu v3.0 ULTRA — 17 Özgün Model (Stealth Delta, Box-Wing, Tilt-Rotor, EDF Jet), Aydınlık Ar-Ge Hangarı & Ultra Gerçekçi 6-DOF Simülatör

Tarayıcıda çalışan, **şerit teorisi (strip theory)** tabanlı gerçek zamanlı **6 serbestlik dereceli (6-DOF)** sabit kanat, VTOL, Tilt-Rotor & EDF Jet İHA tasarım stüdyosu ve uçuş simülatörü.

## Özellikler (v3.0 ULTRA)
- **17 Özgün ve Üretilebilir İHA Modeli:** ŞAHİN-V, KARAYEL-T, ATMACA-2B, BORA-F, KARTAL-M2, TURNA-K, ALBATROS-G, DELİCE-W, ANKA-U, DOĞAN-STOL, SUNGUR-VTOL (4+1 QuadPlane) + **6 Yeni Ultra-Profesyonel Mimari:** `PARS-X` (Stealth Kırık Delta), `KIZILTUĞ-T` (Prandtl Kapalı Kutu-Kanat), `GÖKBÖRÜ-D` (2.48 m Çift Motorlu HALE), `AKINCI-S` (Çift Paralel Gövde), `TULPAR-R` (Canlı 90° Dönen Tilt-Rotor VTOL), `ŞİMŞEK-J` (70 mm 12-Pal EDF Jet, 155+ km/s).
- **Aydınlık 360° TEKNOFEST Ar-Ge Hangarı:** Parlak epoksi zemin, fırçalanmış alüminyum sergi platformu, çelik kafes çatı, tavan LED softbox ışıklar, güneşli açık hangar kapısı, mühendislik tezgâhı, takım arabası ve teknik blueprint panosu.
- **Ultra Gerçekçi Gaz & Düşüş Fiziği:** Varsayılan **Dinamik Yaylı Gaz** (bırakınca yavaşça `%0`'a düşer, `Z` anında keser, `K` ile RC Kilit seçilebilir), motor/EDF devir ataleti (spool), gaz kesilince gerçek pervane frenlemesi (windmilling drag), iniş takımı & çim sürüklemesi, derin stall/spin düşüşü, +9.8G yapısal limit ve göl suyu çarpışması.
- **Canlı Parametrik Tasarım Atölyesi & X-Ray İç Yapı (`U`):** Kanat açıklığı, veter, NACA kambur/kalınlık, dihedral, batarya CG kaydırma, motor itkisi, faydalı yük ve renkleri canlı değiştirip anında 3B modelde, X-Ray iç iskelette (karbon spar, 16 rib, hareketli LiPo pil, Pixhawk) ve 6-DOF fizikte test etme + `localStorage` özel model kaydetme.
- **Gelişmiş Fizik & Otonom TEKNOFEST Görev Modları (`M`):** Tam Manuel, FBWA, **Tam Otonom AUTO** (otonom kalkış/VTOL geçiş → 6 pilon → CCIP otomatik yük bırakma → otomatik iniş) ve **RTL (Eve Dön)**, 3 kademeli **Flap (`N`: 0°/15°/35°)**, canlı **LiPo voltaj/akım/pil tüketimi**, termik yükseliciler + vario sesi, lastik iniş dumanı & kırım parçalanma efektleri.
- **Yer Kontrol İstasyonu (GCS) & Atmosfer:** Canlı **GCS Taktik Radar**, aşağı bakan stabilize **EO Gimbal Görev Kamerası (PiP, `P`)**, **Gündüz / Gün Batımı / Gece (`L`)** (ALS sıralı yaklaşma ışıkları + uçak iniş farı/strobe LED'ler).
- **Aerodinamik Polar Grafikler & 1:1 Üretim Çıktısı:** Canlı `CL/CD vs AoA` ve `L/D-Güç vs Hız` grafikleri, **1:1 mm Lazer / Sıcak Tel Kesim Şablonu (`.SVG`)** ve **3B Model (`.GLB`)** dışa aktarım.

## Çalıştırma
```bash
python -m http.server 8791
```
Tarayıcıda `http://localhost:8791/index.html` adresini açın.
