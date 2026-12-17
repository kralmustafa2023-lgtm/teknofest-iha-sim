# TEKNOFEST İHA Filosu — 10 Özgün Sabit Kanat Modeli & 6-DOF Uçuş Simülatörü

Tarayıcıda çalışan, **şerit teorisi (strip theory)** tabanlı gerçek zamanlı **6 serbestlik dereceli (6-DOF)** sabit kanat İHA tasarım stüdyosu ve uçuş simülatörü.

## Özellikler
- **10 Özgün ve Üretilebilir İHA Modeli:** ŞAHİN-V (Orak Kanat + V-Kuyruk), KARAYEL-T (Polihedral T-Kuyruk), ATMACA-2B (Çift Boru Ters-V İtici), BORA-F (İleri Ok Açılı Savaşan), KARTAL-M2 (Çift Motorlu H-Kuyruk), TURNA-K (Kanard), ALBATROS-G (Ters Martı), DELİCE-W (Uçan Kanat BWB), ANKA-U (Çift Borulu U-Kuyruk), DOĞAN-STOL (Kısa Kalkış).
- **Gerçekçi Tam Manuel Fizik:** Otomatik dengeleme kapalı (isteğe bağlı FBWA açılabilir), gerçek rüzgâr ve türbülans, pervane torku / P-faktörü, ters sapma (adverse yaw), yer etkisi, stall kanat düşmesi ve pilot yunuslama trimi (`T`/`G`).
- **Gerçek USB RC Kumanda & Oyun Kolu Desteği:** Web Gamepad API üzerinden Xbox/PS oyun kolları ve USB RC uçak kumandaları (Mod-2, `%1.5` hassas ölü bölge, seçilebilir expo).
- **TEKNOFEST Görev Sahası:** Pnömatik katapult fırlatma rampası, 360 m asfalt pist, 6 pilonlu AR görev parkuru, dumanlı hedef alanına CCIP nişangâhlı faydalı yük bırakma ve `.GLB` 3B dışa aktarım.

## Çalıştırma
```bash
python -m http.server 8791
```
Tarayıcıda `http://localhost:8791/index.html` adresini açın.
