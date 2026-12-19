# Panduan Operasional MATLAB Mobile, Arsitektur Matematis, & Batasan Metodologi

Dokumen ini merupakan panduan teknis operasional serta rujukan penulisan laporan akademik (PKL / Tugas Akhir / MathWorks Challenge #213) untuk proyek di `D:\1.KAMPUS\ub\5 non akademik\PKL\SLAM`.

---

## Bagian 1: Setup Resmi dengan Aplikasi MATLAB Mobile di HP Android

1. Install aplikasi resmi **MATLAB Mobile** di HP Android dan login menggunakan akun MathWorks yang sama dengan MATLAB Desktop di laptop (koneksi `mobiledev` berjalan otomatis lewat MathWorks Cloud; tidak perlu `connector on` yang sudah dihentikan di MATLAB modern).
2. Buka menu **Sensors** → **Settings (⚙️)** → pastikan **Stream to = `MATLAB`** dan *Sample Rate* = `100 Hz`, serta berikan izin akses Kamera & Lokasi.
3. Jalankan `startup_project` lalu `RobustVSLAMApp` (atau `demo_live_matlab_mobile('indoor_vslam', 120)`).

> **Catatan Penting Uji Perangkat Keras:** `camera(mobiledev)` bekerja berbasis HTTP snapshot (~1–2 FPS tergantung perangkat & jaringan). Jika saat uji lapangan FPS terlalu lambat sehingga `monovslam` mudah *track lost*, gunakan mode **Hybrid (`MATLAB Mobile + Webcam/IPCam`)** sesuai *Step 1* spesifikasi MathWorks Challenge #213 (install add-on gratis *MATLAB Support Package for USB Webcams* atau *IP Cameras* melalui menu *Add-Ons* di MATLAB).

---

## Bagian 2: Metodologi & Batasan Matematis (Penting untuk Laporan Ilmiah)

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
