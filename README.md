# Robust Visual SLAM Using MATLAB Mobile Sensor Streaming (MathWorks Challenge #213)

Implementasi modular *end-to-end* untuk **MathWorks Excellence in Innovation — Project #213** (*Robust Visual SLAM Using MATLAB Mobile Sensor Streaming*) menggunakan **MATLAB (R2025b)** dan aplikasi resmi **MATLAB Mobile** di HP Android (**0 baris kode di HP**).

---

## Status Verifikasi & Batasan yang Diketahui (Jujur & Transparan)

* **Sudah Terverifikasi (Simulasi Terkontrol di MATLAB R2025b — 11/11 Tes Ketat Lulus):**
  * Kalibrasi IMU 6-posisi (*IEEE Tumble* untuk bias 3-sumbu & faktor skala) + *Overlapping Allan Variance* (`allanvar`).
  * Estimasi *time-offset* Kamera–IMU berbasis *cross-correlation* aliran optik vs giroskop (`< 30 ms` error pada gerakan eksitasi bervariasi).
  * Indoor Robust Visual SLAM (`monovslam` + filter objek bergerak *3D Epipolar RANSAC* + evaluasi ATE eksak pada `viewIds` asli tanpa kebocoran *Ground Truth*).
  * Optimasi `poseGraph3D` + `optimizePoseGraph` (NAV + orientasi SFTT yang dikonversi ke frame kamera) yang terverifikasi menurunkan *drift* kumulatif secara kuantitatif.
  * Penyatuan peta *crowdsourced* dari **dua sesi VSLAM nyata** (`pcregistericp` + `pcmerge`, tanpa mencampur titik *Ground Truth*).
  * Outdoor 15-State Error-State EKF (IMU + GPS + Magnetometer dengan kalibrasi *hard-iron* & deklinasi + ZUPT + *multipath gating*) pada skenario simulasi *GPS outage* 14 detik.
  * Ekspor 3D Point Cloud (`.ply`, `.pcd`, trajektori TUM) + peta navigasi 2D (`occupancyMap` + `plannerAStarGrid`) + *loader* dataset publik **EuRoC MAV** & **TUM RGB-D** serta *timetable* `sensorlog_*.mat` MATLAB Mobile.
* **Sudah Terverifikasi pada Perangkat Keras Nyata (`Infinix SMART 9` + MATLAB R2025b + `ML_ANDROID_SENSORS`):**
  * Koneksi *live* langsung `mobiledev` via MathWorks Cloud (tanpa `connector on` yang sudah dihentikan pada Desktop MATLAB).
  * Pengukuran laju sensor asli: Accelerometer **100,4 Hz** (`||a|| = 9,775 m/s²`), Gyroscope **100,5 Hz**, Magnetometer **50,0 Hz**.
  * Kalibrasi IMU statis 60 detik langsung dari HP (`calibration_data/imu_params_calibrated.mat` + grafik *Allan Deviation* asli di `output/figures/real_infinix_smart9_imu_allan.png`), termasuk identifikasi karakteristik *virtual/software-fused gyroscope*.
  * Pengukuran empiris kamera native `camera(m, 'back')` (`640×480` portrait): latensi rata-rata **2.530,8 ms/frame (`0,40 FPS`)**, yang menjadi bukti kuantitatif pentingnya arsitektur Hybrid (`MATLAB Mobile` IMU/GPS + *IP Camera/Webcam* Wi-Fi/USB) untuk *near-real-time* 20–30 FPS.
* **Tahap Uji Lapangan Berikutnya (Belum Selesai di Hardware Nyata):**
  * Kalibrasi *checkerboard* kamera fisik HP (`captureCalibrationImages`) untuk menghasilkan `calibration_data/mobile_camera_params.mat`.
  * Akuisisi & evaluasi penuh *indoor* VSLAM (mode Hybrid 20–30 FPS atau video bawaan `.mp4` + `sensorlog_*.mat`) serta uji jalan *outdoor* dengan sinyal GPS aktif.
  * Validasi tambahan pada dataset publik dunia nyata (**TUM RGB-D** / **EuRoC MAV**) yang diunduh ke `data/`.

---

## Pemetaan Terhadap Spesifikasi MathWorks Challenge Project #213

| Syarat / Variasi Resmi MathWorks #213 | Implementasi di Repositori Ini |
| :--- | :--- |
| **Step 1:** Streaming data dari **MATLAB Mobile** & **webcam**, independen dari sumber streaming | [`MobileStreamManager.m`](src/streaming/MobileStreamManager.m) — Native `mobiledev` + `camera(m,'back')`, `sensorlog_*.mat` MATLAB Drive, Hybrid `MATLAB Mobile + Webcam/IPCam`, *loader* **EuRoC MAV** & **TUM RGB-D**, Replay `.mat`, & Simulator 3D |
| **Step 2:** Kalibrasi sensor (Kamera + IMU + Time-Sync) | [`captureCalibrationImages.m`](src/calibration/captureCalibrationImages.m), [`calibrateMobileCamera.m`](src/calibration/calibrateMobileCamera.m), [`calibrateIMU6Position.m`](src/calibration/calibrateIMU6Position.m), [`calibrateMobileIMU.m`](src/calibration/calibrateMobileIMU.m), [`estimateCamIMUExtrinsics.m`](src/calibration/estimateCamIMUExtrinsics.m) |
| **Step 3:** Integrasi **CVT + NAV (`optimizePoseGraph`) + SFTT** untuk Robust Visual SLAM | [`RobustIndoorVSLAM.m`](src/vslam_indoor/RobustIndoorVSLAM.m) + [`DynamicObjectFilter.m`](src/vslam_indoor/DynamicObjectFilter.m) (**CVT**), [`MultiSensorPoseGraphSLAM.m`](src/vslam_indoor/MultiSensorPoseGraphSLAM.m) (**NAV `poseGraph3D` + `optimizePoseGraph` + SFTT `imufilter`**), [`OutdoorEKFFusion.m`](src/fusion_outdoor/OutdoorEKFFusion.m) (**15-State ES-EKF + Hard-Iron Mag + ZUPT**) |
| **Step 4:** Ekspor peta hasil ke **3D Point Cloud** | [`PointCloudExporter.m`](src/mapping_nav/PointCloudExporter.m) (`pcdenoise`, pewarnaan elevasi, ekspor `.ply`, `.pcd`, & trajektori TUM) |
| **Step 5:** Workflow lengkap *Map Building* & *Path Planning* | [`run_challenge213_workflow.m`](run_challenge213_workflow.m), [`OccupancyGridNavigator.m`](src/mapping_nav/OccupancyGridNavigator.m) (`occupancyMap` 2D + `plannerAStarGrid`), & GUI [`RobustVSLAMApp.m`](app/RobustVSLAMApp.m) |
| **Variasi #3:** *Crowdsourcing* multi-sesi untuk peta skala besar | `MultiSensorPoseGraphSLAM.mergeCrowdsourcedSessions()` (`pcregistericp` + `pcmerge` dari dua sesi VSLAM berbeda) |

---

## Cara Menjalankan di MATLAB

```matlab
% Buka folder repositori ini sebagai Current Folder di MATLAB, lalu jalankan:
startup_project;

% 1. Buka Aplikasi GUI Dashboard (Default: Native MATLAB Mobile)
RobustVSLAMApp

% 2. Jalankan Seluruh 11 Pengujian Otomatis Ketat
run_all_tests;

% 3. Jalankan Benchmark Simulasi 5-Langkah Challenge #213 (Zero Ground-Truth Leak)
report = run_challenge213_workflow();

% 4. Live Streaming Langsung dari Aplikasi MATLAB Mobile di HP Android
demo_live_matlab_mobile('imu_calibration', 60);
demo_live_matlab_mobile('indoor_vslam', 120);
demo_live_matlab_mobile('outdoor_ekf', 100);

% 5. Uji pada Dataset Publik Dunia Nyata (TUM RGB-D atau EuRoC MAV)
% mgr = MobileStreamManager('tum_rgbd_folder');   mgr.connect('D:\datasets\rgbd_dataset_freiburg1_xyz');
% mgr = MobileStreamManager('euroc_mav_folder');  mgr.connect('D:\datasets\MH_01_easy\mav0');
```
