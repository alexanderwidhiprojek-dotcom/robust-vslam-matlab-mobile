# Panduan Operasional MATLAB Mobile, Arsitektur Matematis, & Batasan Metodologi

Dokumen ini merupakan panduan teknis operasional serta rujukan penulisan laporan akademik (PKL / Tugas Akhir / MathWorks Challenge #213).

---

## Bagian 1: Tiga Strategi Akuisisi Berbasis MATLAB Mobile (Berdasarkan Hasil Uji Hardware Nyata)

Dari pengujian empiris pada perangkat Android **`Infinix SMART 9` + MATLAB R2025b (`ML_ANDROID_SENSORS`)**:
- Sensor **IMU (100,4 Hz)**, **Magnetometer (50,0 Hz)**, dan **GPS** mengalir lancar secara *real-time* melalui MathWorks Cloud (dengan *buffer lag* cloud ~2–3 detik).
- Kamera `camera(m, 'back')` pada aplikasi resmi MATLAB Mobile hanya mendukung HTTP `snapshot()` tunggal dengan latensi rata-rata **2,53 detik/frame (`0,40 FPS`)**.

Oleh karena itu, proyek ini menyediakan **3 jalur akuisisi** yang semuanya berpusat pada **MATLAB Mobile**:

1. **Mode 100% Native MATLAB Mobile (`'matlab_mobile_native'`):**
   - Tanpa aplikasi tambahan apa pun: `demo_live_matlab_mobile('imu_calibration', 60)`, `demo_live_matlab_mobile('outdoor_ekf', 80)`, dan `demo_live_matlab_mobile('indoor_vslam', 25)` (untuk pemindaian statis geser pelan 5–8 cm per frame).
2. **Mode Near-Real-Time Buffered Hybrid (`'hybrid_mobiledev_ipcam'` + `NearRealTimeSyncBuffer`, Delay ≤ 5 Detik):**
   - Sesuai *Step 1* MathWorks Challenge #213: IMU 100 Hz & GPS tetap dari **MATLAB Mobile**, sedangkan video 20–30 FPS kamera bawaan HP dikirim lewat Wi-Fi lokal/USB (`IP Webcam` / `Webcam`).
   - Kelas `NearRealTimeSyncBuffer.m` menahan frame video lokal selama `2,5 detik` (batas keras `<= 5,0 detik`) agar tepat tersinkronisasi dengan kedatangan paket IMU dari MathWorks Cloud:
     `demo_live_matlab_mobile('hybrid_buffered', 150, 'http://192.168.43.1:8080', 2.5);`
3. **Mode 0 Aplikasi Pihak Ketiga — Video Kamera Bawaan HP (`.mp4`) + `sensorlog_*.mat` MATLAB Mobile (`'video_plus_sensorlog'`):**
   - Tekan **Start** pada menu *Sensors* MATLAB Mobile, lalu rekam video 30 FPS menggunakan **aplikasi Kamera bawaan Android**.
   - Fungsi `MobileStreamManager.loadVideoPlusSensorlog()` otomatis menghitung selisih waktu pencet tombol (*button-press offset*) menggunakan *overlap-normalized Pearson cross-correlation* antara *optical flow* video dan sinyal giroskop (`error < 30 ms`), lalu membangun peta 3D `.ply` + peta navigasi 2D A\*:
     `demo_live_matlab_mobile('video_sensorlog', {'rekaman_kamera_hp.mp4', 'sensorlog_1.mat'});`

---

## Bagian 2: Temuan & Perbaikan Rekayasa dari Uji Hardware `Infinix SMART 9`

1. **Deteksi & Penanganan Otomatis *Virtual / Software-Fused Gyroscope*:**
   - Banyak smartphone Android kelas *entry-level* (termasuk `Infinix SMART 9`) tidak memiliki chip MEMS giroskop fisik, melainkan menyintesis kecepatan sudut dari akselerometer + magnetometer (terlihat pada kurva *Allan Deviation* di mana *white noise* sumbu Z >100× lebih tinggi daripada sumbu X/Y).
   - `calibrateMobileIMU.m` otomatis mendeteksi kondisi ini (`IsVirtualGyroSuspected = true`), sehingga:
     - `RobustIndoorVSLAM.m` otomatis menonaktifkan pre-integrasi VIO yang rawan divergen (`VirtualGyroGuard`) dan beralih ke *Visual-Only `monovslam`* yang stabil.
     - `OutdoorEKFFusion.m` otomatis mengaktifkan **Gravity-Tilt Roll/Pitch Lock**, **Ferromagnetic Indoor Anomaly Gating**, **GPS Finite-Difference Velocity Damping**, dan **Anti-Lockout ZUPT** — terbukti menurunkan *drift zig-zag* saat rotasi tangan 3D dari `~194 m` menjadi `~3,1 m` (**-98,4%**).
2. **Intrinsik Kamera Portrait Isotropik (`640×480`):**
   - `MobileStreamManager.adjustIntrinsicsToFrame()` mendeteksi orientasi *portrait* (`640×480` vs *landscape* `480×640`) dan mempertahankan piksel persegi isotropik (`fx == fy`) tanpa distorsi rasio aspek.
3. **Manajemen Siklus Hidup Singleton `mobiledev` & Anti-Crash Timeout:**
   - Destruktor eksplisit `delete(MobileDevObj)` + `onCleanup` mencegah error `"Connection to this device already exists in the workspace"`, sementara *retry* otomatis kamera menahan *timeout* cloud tanpa kehilangan rekaman sesi.

---

## Bagian 3: Metodologi & Batasan Matematis (Penting untuk Laporan Ilmiah)

1. **Kalibrasi IMU 6-Posisi vs 1-Posisi:**
   - Pada kalibrasi **1-posisi statis** (`calibrateMobileIMU.m`), komponen *bias* sumbu X dan Y akselerometer secara matematis tidak dapat dipisahkan dari kemiringan kecil meja ($\approx g \sin\theta$). Oleh karena itu, kalibrasi 1-posisi hanya sah untuk karakterisasi *White Noise Density* & *Bias Random Walk* (**Overlapping Allan Variance**) serta bias giroskop.
   - Untuk memperoleh bias akselerometer 3-sumbu $(b_{ax}, b_{ay}, b_{az})$ dan faktor skala $(s_{ax}, s_{ay}, s_{az})$ yang akurat, gunakan metode **6-posisi (*IEEE Tumble*)** pada `calibrateIMU6Position.m` dengan meletakkan HP diam pada keenam sisi ortogonal ($+X, -X, +Y, -Y, +Z, -Z$).
2. **Ekstrinsik & Time-Offset Kamera–IMU:**
   - Preset orientasi Android di `estimateCamIMUExtrinsics.m` merupakan nilai **nominal** berdasarkan konvensi sumbu Android Sensor API dan perlu diverifikasi/dikalibrasi ulang untuk VIO presisi tinggi pada tipe HP tertentu.
   - Estimasi selisih waktu ($\Delta t$) membutuhkan gerakan eksitasi rotasi yang bervariasi (tidak konstan) agar *cross-correlation* kecepatan sudut optik dan giroskop menghasilkan puncak yang jelas (`TimeOffsetReliable == true`).
3. **Skala Monokular & Outdoor Magnetometer:**
   - Pada mode monokular murni tanpa VIO/GPS, skala metrik 3D tidak terobservasi (*scale ambiguity*), sehingga opsi `AutoMetricScale` di `PointCloudExporter.m` menggunakan asumsi tinggi kamera (default `1,30 m`) sebagai pendekatan kasar.
   - Pada `OutdoorEKFFusion.m`, pembacaan magnetometer mentah di HP dapat dipengaruhi distorsi *hard-iron* dan deklinasi magnetik setempat; modul menyediakan `calibrateMagnetometerHardIron()` (rotasi penuh 360°) dan parameter `MagDeclinationDeg`.
4. **Pemisahan Simulasi vs Data Nyata:**
   - Seluruh metrik benchmark otomatis (`demo_full_pipeline_synthetic.m`, `run_challenge213_workflow.m`) dihasilkan dari simulator sintetis terkontrol **tanpa kebocoran Ground Truth** ke dalam keluaran peta maupun pose. Untuk validasi dunia nyata, gunakan `MobileStreamManager` dengan mode `'matlab_mobile_native'`, `'matlab_mobile_sensorlog'`, `'tum_rgbd_folder'`, atau `'euroc_mav_folder'`.
