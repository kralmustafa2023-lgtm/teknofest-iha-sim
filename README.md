# TEKNOFEST Sabit Kanat İHA — 8 Gerçekçi Üretilebilir Tasarım & 6-DOF Uçuş Simülatörü (v4.0)

Lise ve üniversite TEKNOFEST Sabit Kanat İHA yarışma takımları için **atölyede gerçekten üretilebilir 8 özgün tasarım** (sıcak tel XPS/EPP + 3 mm lazer kavak kontrplak + karbon boru) ve bilimsel **6 serbestlik dereceli (6-DOF) şerit teorisi** uçuş simülatörü.

## 8 Gerçekçi & Üretilebilir Sabit Kanat Modeli
1. **T-01 ANKA-EĞİTİM** — Clark-Y (%11.7) yüksek kanat, 4° dihedral, lazer kontrplak kutu gövde, önden çekici.
2. **T-02 BOZDOĞAN-2B** — NACA 2412, çift 10 mm karbon boru, ters-V kuyruk, arka itici motor (burun kamera temiz).
3. **T-03 ŞAHİN-V** — MH-32, tek 12 mm karbon boru, 110° V-kuyruk, hafif damla gövde (4 servo).
4. **T-04 DOĞAN-U** — NACA 4412, çift boru yüksek U-kuyruk, 300 g ağır yük & sıfır CG kayması.
5. **T-05 SÜZÜLEN-T** — Eppler 205, 2.20 m polihedral uzun menzil planör, katlanır pervane, T-kuyruk (60+ dk).
6. **T-06 KARTAL-STOL** — Selig S1223 yüksek kambur + geniş flaplar, 12 m kısa pist kalkışı ve yavaş hassas bırakma.
7. **T-07 ATMACA-W** — MH-45 refleks tek parça EPP uçan kanat, 2 elevon servosu, arka itici motor.
8. **T-08 PUSAT-H** — Selig 3021, çift boru H-kuyruk, 4S 5000 mAh uzun menzil otonom keşif platformu.

## Gerçekçi 6-DOF Fizik & Stüdyo Özellikleri
- **Doğal Seyir Dekalajı (`elev ≈ 0` @ seyir):** Gazı kestiğinde uçak asla yukarı sıçramaz; pervane rüzgâr freniyle hız kaybeder, burun eğip süzülerek alçalır, çekmeye zorlarsan gerçek stall/spinle düşer.
- **Kritik Sönümlü (`ζ = 0.88`) Pist Fiziği:** Zıplamayan iniş takımı + park sürtünmesi (pistte gaz `%0` iken milim kaymaz).
- **Tam Manuel & Dinamik Gaz:** Varsayılan **Dinamik Gaz** (tuşu bırakınca `%0`'a iner, `Z` anında keser, `K` ile RC Kilit seçilebilir).
- **Gerçekçi Kameralar & Ses:** Dinamik FOV'lu Takip, **otomatik zoomlu RC Pilot (pist kenarı)** kamerası, FPV, 2-pal pervane + rüzgâr + pist yuvarlanma sesi.
- **Mühendislik Stüdyosu:** Aydınlık 360° Ar-Ge Hangarı, Canlı Parametrik Tasarım Atölyesi, X-Ray iç yapı (karbon spar, 16 rib, hareketli LiPo, Pixhawk), Polar grafikler, 1:1 mm `.SVG` kesim paftası ve `.GLB` dışa aktarım.

## Çalıştırma
```bash
python -m http.server 8791
```
Tarayıcıda `http://localhost:8791/index.html` adresini açın.
