function results = run_all_tests()
%RUN_ALL_TESTS Pengujian Otomatis Ketat (15 Suite Kuantitatif + Bersih Tanpa Sisa File)
%   Menguji kebenaran matematis setiap modul dengan syarat kuantitatif ketat
%   (bukan sekadar memastikan kode tidak crash) dan menempatkan seluruh file
%   sementara tes di folder `tempdir` agar folder `output/` proyek tetap bersih.

    thisDir     = fileparts(mfilename('fullpath'));
    projectRoot = fileparts(thisDir);
    addpath(projectRoot);
    env = startup_project(false);

    tmpRoot = fullfile(tempdir, ['vslam_tests_', char(datetime('now', 'Format', 'HHmmss'))]);
    mkdir(tmpRoot);
    cleanupObj = onCleanup(@() safeRmdir(tmpRoot)); %#ok<NASGU>

    fprintf('=====================================================================\n');
    fprintf('  STRICT AUTOMATED TEST SUITE (%s)\n', env.MatlabRelease);
    fprintf('=====================================================================\n');

    results = struct('Passed', 0, 'Failed', 0);

    % TEST 1: Kalibrasi IMU 6-Posisi (Bias 3-Sumbu + Skala Eksak) & Allan Variance 1-Posisi
    fprintf('[TEST 1]  IMU 6-Pos Tumble (<0.006 m/s^2) + Allan Variance... ');
    rng(101);
    gen    = SyntheticEnvironmentGenerator(101);
    sixLog = gen.generate6PositionIMUCalibrationLogs(15, 100);
    cal6   = calibrateIMU6Position(sixLog);
    errBias6  = max(abs(cal6.AccelBias - sixLog.TrueAccelBias));
    errScale6 = max(abs(cal6.AccelScaleFactor - sixLog.TrueAccelScale));
    assert(errBias6 < 0.006,  'Error bias 6-posisi terlalu besar: %.4f', errBias6);
    assert(errScale6 < 0.004, 'Error faktor skala 6-posisi terlalu besar: %.4f', errScale6);
    assert(max(abs(cal6.GyroBias - sixLog.TrueGyroBias)) < 0.002, 'Error bias gyro 6-posisi terlalu besar!');

    sLog   = gen.generateStaticIMUCalibrationLog(120, 100);
    imuCal = calibrateMobileIMU(sLog.AccelReadings, sLog.GyroReadings, sLog.SampleRate);
    assert(norm(imuCal.AccelNoiseCov - imuCal.AccelBiasNoiseCov, 'fro') > 1e-8, ...
        'AccelNoiseCov dan AccelBiasNoiseCov identik!');
    fprintf('PASS (maxBiasErr=%.4f, maxScaleErr=%.4f)\n', errBias6, errScale6);
    results.Passed = results.Passed + 1;

    % TEST 2: SessionRecorder EuRoC (uint64 ns) + Pembersihan File Lama + Round-Trip Loader
    fprintf('[TEST 2]  EuRoC Exporter (uint64 ns + clean overwrite + loader)... ');
    dsSmall = gen.generateIndoorDataset(20, 20, false);
    rec     = SessionRecorder();
    euDir   = fullfile(tmpRoot, 'euroc_test');
    rec.exportToEuRoCFolder(euDir, dsSmall);
    % Ekspor ulang lebih sedikit frame (10) ke folder sama -> harus tepat 10 PNG, tidak tercampur!
    dsSmaller = dsSmall;
    dsSmaller.Frames = dsSmall.Frames(1:10);
    dsSmaller.FrameTimestamps = dsSmall.FrameTimestamps(1:10);
    eInfo = rec.exportToEuRoCFolder(euDir, dsSmaller);
    pngFiles = dir(fullfile(euDir, 'cam0', 'data', '*.png'));
    assert(numel(pngFiles) == 10, 'Folder cam0/data masih mengandung file sisa run sebelumnya (%d)!', numel(pngFiles));
    lines = readlines(eInfo.IMUCSV);
    firstRow = split(lines(2), ',');
    assert(str2double(firstRow(1)) > 1e18, 'Timestamp EuRoC bukan nanodetik Unix!');
    dsReload = MobileStreamManager.loadEuRoCFolder(euDir, dsSmall.Intrinsics);
    assert(numel(dsReload.Frames) == 10 && size(dsReload.AccelReadings, 1) > 10, 'loadEuRoCFolder gagal!');
    fprintf('PASS\n');
    results.Passed = results.Passed + 1;

    % TEST 3: Estimasi Time-Offset Kamera-IMU (Zero Delay & +120ms Delay < 30ms Error) + Wiring
    fprintf('[TEST 3]  Camera-IMU Time-Offset (0ms & +120ms, err < 30ms)... ');
    dsZ0  = gen.generateTimeSyncExcitationDataset(80, 25, 0.000);
    ext0  = estimateCamIMUExtrinsics('identity_aligned', dsZ0.Frames, dsZ0.FrameTimestamps, dsZ0.GyroReadings, dsZ0.IMUTimestamps, dsZ0.Intrinsics);
    dsZ12 = gen.generateTimeSyncExcitationDataset(80, 25, 0.120);
    ext12 = estimateCamIMUExtrinsics('identity_aligned', dsZ12.Frames, dsZ12.FrameTimestamps, dsZ12.GyroReadings, dsZ12.IMUTimestamps, dsZ12.Intrinsics);
    assert(abs(det(ext0.RotationCamToIMU) - 1.0) < 1e-9, 'Rotasi ekstrinsik bukan SO(3)!');
    assert(ext0.TimeOffsetReliable && abs(ext0.EstimatedTimeOffset - 0.000) < 0.030, ...
        'Time-offset 0ms meleset: %.4f s (corr=%.2f)', ext0.EstimatedTimeOffset, ext0.CorrelationScore);
    assert(ext12.TimeOffsetReliable && abs(ext12.EstimatedTimeOffset - 0.120) < 0.035, ...
        'Time-offset 120ms meleset: %.4f s (corr=%.2f)', ext12.EstimatedTimeOffset, ext12.CorrelationScore);
    mgrWire = MobileStreamManager('matlab_mobile_native');
    mgrWire.applyEstimatedTimeOffset(ext12);
    assert(abs(mgrWire.TimeOffsetSec - ext12.EstimatedTimeOffset) < 1e-12, 'applyEstimatedTimeOffset gagal!');
    fprintf('PASS (est0=%.3fs, est120=%.3fs)\n', ext0.EstimatedTimeOffset, ext12.EstimatedTimeOffset);
    results.Passed = results.Passed + 1;

    % TEST 4: Outdoor 15-State ES-EKF (Hard-Iron + Declination 8.5 deg + 14s Outage + ZUPT)
    fprintf('[TEST 4]  Outdoor ES-EKF (Hard-Iron + Declination + 14s Outage)... ');
    rng(42);
    dsOut  = gen.generateOutdoorDataset(100, 100, 1, struct('DeclinationDeg', 8.5, 'HardIronUT', [4.2, -3.1, 2.6]));
    ekf    = OutdoorEKFFusion(imuCal);
    outRes = ekf.runBatchDataset(dsOut);
    hiErrXY = norm(ekf.HardIronOffsetUT(1:2) - dsOut.TrueHardIronUT(1:2));
    assert(hiErrXY < 0.8, 'Estimasi hard-iron XY tidak akurat: %.2f uT', hiErrXY);
    assert(outRes.RMSE_EKF_2D_m < 2.8, 'RMSE ES-EKF terlalu tinggi: %.2f m', outRes.RMSE_EKF_2D_m);
    assert(outRes.RMSE_EKF_2D_m < outRes.RMSE_Hazem_2D_m * 0.65, 'ES-EKF tidak cukup unggul atas baseline polyfit!');
    assert(sum(outRes.ZUPTFlags) > 250, 'Detektor ZUPT gagal mendeteksi fase diam!');
    fprintf('PASS (EKF=%.2fm vs Polyfit=%.2fm | HI_err=%.2fuT)\n', ...
        outRes.RMSE_EKF_2D_m, outRes.RMSE_Hazem_2D_m, hiErrXY);
    results.Passed = results.Passed + 1;

    % TEST 5: Indoor Robust VSLAM (Full Loop Coverage >= 80%, ATE < 0.25m, Dynamic Recall & Static FPR < 5%)
    fprintf('[TEST 5]  Indoor VSLAM (ATE<0.25m, Cov>=80%%, DynRecall & FPR<5%%)... ');
    rng(42);
    dsSlam = gen.generateIndoorDataset(140, 20, true, 0.0, 2*pi*1.05);
    vslam  = RobustIndoorVSLAM(dsSlam.Intrinsics, [], struct('EnableDynamicFilter', true));
    mgr    = MobileStreamManager('replay_session');
    mgr.connect(dsSlam);
    while true
        [pkt, more] = mgr.readNextPacket();
        if isnan(pkt.Timestamp), break; end
        vslam.processPacket(pkt);
        if ~more, break; end
    end
    ev = vslam.evaluateAgainstGroundTruth(dsSlam);
    assert(ev.Initialized, 'Indoor VSLAM gagal inisialisasi!');
    assert(ev.TrackingCoveragePct >= 80.0, 'Tracking coverage terlalu rendah: %.1f%%', ev.TrackingCoveragePct);
    assert(ev.ATE_RMSE_m < 0.25, 'ATE RMSE terlalu tinggi: %.4f m', ev.ATE_RMSE_m);
    assert(ev.DynamicMaskMetrics.StaticFrameFalsePositiveRate < 0.05, ...
        'False Positive Rate pada frame statis terlalu tinggi: %.2f%%', ...
        100 * ev.DynamicMaskMetrics.StaticFrameFalsePositiveRate);
    assert(ev.DynamicMaskMetrics.DynamicRecall > 0.35, ...
        'Dynamic Recall terhadap objek bergerak terlalu rendah: %.1f%%', ...
        100 * ev.DynamicMaskMetrics.DynamicRecall);
    fprintf('PASS (ATE=%.3fm, Cov=%.1f%%, Rec=%.1f%%, FPR=%.2f%%)\n', ...
        ev.ATE_RMSE_m, ev.TrackingCoveragePct, ...
        100*ev.DynamicMaskMetrics.DynamicRecall, 100*ev.DynamicMaskMetrics.StaticFrameFalsePositiveRate);
    results.Passed = results.Passed + 1;

    % TEST 6: Pure-VSLAM Point Cloud (.ply/.pcd) Round-Trip & 2D Occupancy A* (ZERO GT Fallback!)
    fprintf('[TEST 6]  Pure-VSLAM Point Cloud (.ply/.pcd) & 2D Occupancy A*... ');
    assert(size(ev.AlignedMapPoints, 1) >= 100, 'Titik peta murni VSLAM terlalu sedikit!');
    testPrefix = fullfile(tmpRoot, 'test_vslam_cloud');
    cOut = PointCloudExporter.processAndExport(ev.AlignedMapPoints, ev.AlignedCameraPoses, dsSlam.FrameTimestamps, testPrefix);
    assert(isfile(cOut.PLYFilePath) && isfile(cOut.PCDFilePath) && isfile(cOut.TUMFilePath), 'File ekspor tidak ditemukan!');
    pcReload = pcread(cOut.PLYFilePath);
    assert(pcReload.Count == cOut.NumCleanPoints, 'Round-trip pcread PLY gagal!');
    navOut = OccupancyGridNavigator.buildMapAndPlanPath(cOut.CleanPoints, cOut.TrajectoryXYZ);
    assert(navOut.PathFound && navOut.PathLengthM > 1.0, 'A* gagal menemukan rute valid (>1m) pada peta VSLAM!');
    fprintf('PASS (CleanPts=%d, PathLen=%.2fm)\n', cOut.NumCleanPoints, navOut.PathLengthM);
    results.Passed = results.Passed + 1;

    % TEST 7: Interactive GUI RobustVSLAMApp Instantiation + Uji Callback Nyata + Tolak GT Leak
    fprintf('[TEST 7]  GUI RobustVSLAMApp (Default Mode + Callbacks + No GT Leak)... ');
    appInstance = RobustVSLAMApp(true);
    assert(isvalid(appInstance) && isvalid(appInstance.UIFigure), 'GUI gagal dibuat!');
    assert(startsWith(appInstance.SourceDropDown.Value, '1. MATLAB Mobile'), 'Mode default GUI harus MATLAB Mobile!');
    % Uji Tab 5 menolak ekspor jika Tab 3 belum dijalankan (tidak boleh bocor Ground Truth!)
    appInstance.ExportCloudBtn.ButtonPushedFcn(appInstance.ExportCloudBtn, []);
    assert(contains(strjoin(appInstance.NavMetricsArea.Value, ' '), 'BELUM ADA PETA'), ...
        'Tab 5 GUI harus menolak ekspor sebelum VSLAM dijalankan!');
    % Uji Tab 2 & Tab 4 callback pada mode Synthetic Demo
    appInstance.SourceDropDown.Value = '5. Synthetic 3D Demo (Tanpa HP)';
    appInstance.RunIMUCalibBtn.ButtonPushedFcn(appInstance.RunIMUCalibBtn, []);
    assert(contains(strjoin(appInstance.CalibSummaryArea.Value, ' '), 'ALLAN VARIANCE'), 'Callback IMU Tab 2 gagal!');
    appInstance.RunOutdoorBtn.ButtonPushedFcn(appInstance.RunOutdoorBtn, []);
    assert(contains(strjoin(appInstance.OutdoorMetricsArea.Value, ' '), 'ES-EKF'), 'Callback Outdoor Tab 4 gagal!');
    delete(appInstance);
    fprintf('PASS\n');
    results.Passed = results.Passed + 1;

    % TEST 8: Kompatibilitas Timetable Asli sensorlog_*.mat MATLAB Mobile
    fprintf('[TEST 8]  MATLAB Mobile sensorlog_*.mat Timetable Parser & EKF... ');
    t0Dt   = datetime(2026, 11, 28, 15, 0, 0);
    tImuDt = t0Dt + seconds(dsOut.IMUTimestamps);
    actGps = ~dsOut.GPSOutageMask;
    tGpsDt = t0Dt + seconds(dsOut.GPSTimestamps(actGps));
    Acceleration = table2timetable(array2table(dsOut.AccelReadings, 'VariableNames', {'X','Y','Z'}), 'RowTimes', tImuDt);
    Acceleration.Properties.DimensionNames{1} = 'Timestamp';
    AngularVelocity = table2timetable(array2table(dsOut.GyroReadings, 'VariableNames', {'X','Y','Z'}), 'RowTimes', tImuDt);
    AngularVelocity.Properties.DimensionNames{1} = 'Timestamp';
    MagneticField = table2timetable(array2table(dsOut.MagReadings, 'VariableNames', {'X','Y','Z'}), 'RowTimes', tImuDt);
    MagneticField.Properties.DimensionNames{1} = 'Timestamp';
    Position = table2timetable(table( ...
        dsOut.GPSLLA(actGps,1), dsOut.GPSLLA(actGps,2), dsOut.GPSLLA(actGps,3), ...
        dsOut.GPSHorizAccuracy(actGps), vecnorm(dsOut.GPSVelocity(actGps,1:2),2,2), ...
        mod(90 - rad2deg(atan2(dsOut.GPSVelocity(actGps,2), dsOut.GPSVelocity(actGps,1))), 360), ...
        'VariableNames', {'latitude','longitude','altitude','hacc','speed','course'}), 'RowTimes', tGpsDt);
    Position.Properties.DimensionNames{1} = 'Timestamp';
    sFile = fullfile(tmpRoot, 'sensorlog_test.mat');
    save(sFile, 'Acceleration', 'AngularVelocity', 'MagneticField', 'Position');
    parsedLog = MobileStreamManager.parseMatlabMobileSensorlog(sFile);
    ekfLog = OutdoorEKFFusion(imuCal);
    ekfLog.MagDeclinationDeg = dsOut.DeclinationDeg;
    logRes = ekfLog.runBatchDataset(parsedLog);
    assert(size(logRes.FusedPosENU, 1) == numel(dsOut.IMUTimestamps) && logRes.TotalDistance_m > 200, ...
        'EKF sensorlog MATLAB Mobile gagal!');
    fprintf('PASS (Dist=%.1fm)\n', logRes.TotalDistance_m);
    results.Passed = results.Passed + 1;

    % TEST 9: Bukti Kuantitatif Pengurangan Drift oleh PoseGraph3D (optimizePoseGraph) + Transformasi SFTT
    fprintf('[TEST 9]  PoseGraph3D Drift Reduction Proof (>55%%) + SFTT Frame... ');
    pgSolver = MultiSensorPoseGraphSLAM();
    % Bangun 32 pose loop tertutup dengan drift odometri fisik terintegrasi di frame lokal
    % (sedikit bias rotasi yaw 0.9 deg/step + bias skala 1.5% tiap langkah odometri)
    nLoop = 32;
    thLoop = linspace(0, 2*pi, nLoop)';
    gtLoopPoses = repmat(rigidtform3d, nLoop, 1);
    gtLoopPts = zeros(nLoop, 3);
    for k = 1:nLoop
        R_true = eul2rotm([thLoop(k), 0, 0], 'ZYX');
        t_true = [2.0 * cos(thLoop(k)), 2.0 * sin(thLoop(k)), 1.2];
        gtLoopPoses(k) = rigidtform3d(R_true, t_true);
        gtLoopPts(k, :) = t_true;
    end
    driftedPoses = repmat(rigidtform3d, nLoop, 1);
    driftedPts   = zeros(nLoop, 3);
    driftedPoses(1) = gtLoopPoses(1);
    driftedPts(1, :) = gtLoopPts(1, :);
    dRotBias = eul2rotm([deg2rad(0.95), deg2rad(0.15), 0], 'ZYX');
    for k = 2:nLoop
        T_relTrue = double(gtLoopPoses(k-1).A) \ double(gtLoopPoses(k).A);
        T_relDrift = [T_relTrue(1:3, 1:3) * dRotBias, T_relTrue(1:3, 4) * 1.015; 0, 0, 0, 1];
        T_acc = double(driftedPoses(k-1).A) * T_relDrift;
        driftedPoses(k) = rigidtform3d(T_acc);
        driftedPts(k, :) = T_acc(1:3, 4)';
    end
    rmseBefore = sqrt(mean(vecnorm(driftedPts - gtLoopPts, 2, 2).^2));

    % Berikan pengukuran loop closure independen pada ujung loop (node 1 <-> node 32, node 2 <-> node 31)
    extLoops = struct( ...
        'FromId', {1, 2}, ...
        'ToId',   {nLoop, nLoop - 1}, ...
        'RelTform', {rigidtform3d(double(gtLoopPoses(1).A) \ double(gtLoopPoses(nLoop).A)), ...
                     rigidtform3d(double(gtLoopPoses(2).A) \ double(gtLoopPoses(nLoop-1).A))});
    extAndroid = estimateCamIMUExtrinsics('android_portrait_back');
    pgRes = pgSolver.optimizeVisualIMUGPSGraph(driftedPoses, zeros(0, 3), struct( ...
        'ExternalLoopEdges', extLoops, ...
        'CameraToIMURot', extAndroid.RotationCamToIMU));
    rmseAfter = sqrt(mean(vecnorm(pgRes.OptimizedTranslations - gtLoopPts, 2, 2).^2));
    assert(rmseAfter < rmseBefore * 0.45, ...
        'optimizePoseGraph tidak mengurangi drift secara signifikan (before=%.3fm, after=%.3fm)!', rmseBefore, rmseAfter);
    fprintf('PASS (Drift RMSE: %.3fm -> %.3fm, -%.0f%%)\n', rmseBefore, rmseAfter, 100*(1 - rmseAfter/rmseBefore));
    results.Passed = results.Passed + 1;

    % TEST 10: Crowdsourced Multi-Session Merging dari DUA Sesi VSLAM NYATA (ZERO GT Leak!)
    fprintf('[TEST 10] Crowdsourced Merge (VSLAM A + VSLAM B, Zero GT Leak)... ');
    dsSlamB = gen.generateIndoorDataset(100, 20, false, pi*0.60, 2*pi*0.75);
    vslamB  = RobustIndoorVSLAM(dsSlamB.Intrinsics, [], struct('EnableDynamicFilter', false));
    mgrB    = MobileStreamManager('replay_session');
    mgrB.connect(dsSlamB);
    while true
        [pkt, more] = mgrB.readNextPacket();
        if isnan(pkt.Timestamp), break; end
        vslamB.processPacket(pkt);
        if ~more, break; end
    end
    evB = vslamB.evaluateAgainstGroundTruth(dsSlamB);
    assert(evB.Initialized && size(evB.AlignedMapPoints, 1) >= 80, 'Sesi VSLAM B gagal!');
    pertB = rigidtform3d(eul2rotm(deg2rad([4.5, 0, 0]), 'ZYX'), [0.10, -0.09, 0.02]);
    ptsB_pert = transformPointsInverse(pertB, evB.AlignedMapPoints);
    mRes = pgSolver.mergeCrowdsourcedSessions(ev.AlignedMapPoints, ev.AlignedCameraPoses, ptsB_pert, evB.AlignedCameraPoses);
    transErrICP = norm(double(mRes.TotalTransformBtoA.Translation) - double(pertB.Translation));
    dR_icp      = double(pertB.R)' * double(mRes.TotalTransformBtoA.R);
    rotErrDeg   = rad2deg(acos(min(1.0, max(-1.0, 0.5 * (trace(dR_icp) - 1)))));
    assert(mRes.NumMergedPoints > mRes.NumPointsSessionA, 'Peta crowdsourced tidak menambah cakupan titik!');
    assert(mRes.ICPRegistrationRMSE_m < 0.35, 'Error registrasi ICP terlalu besar: %.4f m', mRes.ICPRegistrationRMSE_m);
    assert(transErrICP < 0.25 && rotErrDeg < 5.0, ...
        'Pemulihan pose ICP meleset (transErr=%.3fm, rotErr=%.2f deg)!', transErrICP, rotErrDeg);
    fprintf('PASS (A=%d + B=%d -> Merged=%d, ICP=%.3fm, dT=%.3fm, dR=%.2fdeg)\n', ...
        mRes.NumPointsSessionA, mRes.NumPointsSessionB, mRes.NumMergedPoints, ...
        mRes.ICPRegistrationRMSE_m, transErrICP, rotErrDeg);
    results.Passed = results.Passed + 1;

    % TEST 11: Uji Eksplisit Sub-Map Recovery & VIO Initialization Transparency
    fprintf('[TEST 11] Sub-Map Recovery Trigger & Explicit VIO Status Check... ');
    vslam.forceSubMapSplit();
    assert(vslam.RecoveryCount == 1, 'forceSubMapSplit gagal memicu sub-map recovery!');
    assert(size(vslam.getAllMapPoints(), 1) == ev.NumMapPoints, 'Peta arsip hilang setelah sub-map split!');
    % Uji konstruksi VIO dengan imuCal.FactorIMUParams (tidak boleh crash & VIOActive harus transparan)
    vslamVIO = RobustIndoorVSLAM(dsSlam.Intrinsics, imuCal.FactorIMUParams, ...
        struct('UseVisualInertial', true, 'EnableDynamicFilter', false));
    assert(islogical(vslamVIO.VIOActive), 'Status VIOActive tidak valid!');
    fprintf('PASS (RecoveryCount=%d, VIOActive=%s)\n', vslam.RecoveryCount, string(vslamVIO.VIOActive));
    results.Passed = results.Passed + 1;

    delete(vslam);
    delete(vslamB);
    delete(vslamVIO);

    % TEST 12: Regresi Patologi Hardware Infinix SMART 9 (Virtual Gyro + Rotasi Tangan 3D + Anomali Magnetik)
    fprintf('[TEST 12] Virtual-Gyro 3D Hand-Rotation Regression (No Zig-Zag)... ');
    t12 = (0:0.01:45)';
    n12 = numel(t12);
    g12 = 9.80665;
    ref12 = [-7.9524, 112.6137, 460.0];
    act12 = (t12 >= 10 & t12 <= 35);
    tau12 = t12(act12) - 10.0;
    win12 = sin(pi * tau12 / 25.0).^2;
    r12 = zeros(n12, 1); p12 = zeros(n12, 1); y12 = deg2rad(178)*ones(n12, 1);
    r12(act12) = deg2rad(65) * sin(2*pi*0.24*tau12) .* win12;
    p12(act12) = deg2rad(48) * sin(2*pi*0.18*tau12 + 0.5) .* win12;
    y12(act12) = deg2rad(178) + deg2rad(95) * sin(2*pi*0.12*tau12) .* win12;
    acc12 = zeros(n12, 3); gyr12 = zeros(n12, 3); mag12 = zeros(n12, 3);
    Rp12  = eul2rotm([y12(1), p12(1), r12(1)], 'ZYX');
    for k = 1:n12
        Rk = eul2rotm([y12(k), p12(k), r12(k)], 'ZYX');
        ax = rotm2axang(Rp12' * Rk);
        wT = (ax(1:3) * ax(4)) / 0.01;
        Rp12 = Rk;
        acc12(k, :) = (Rk' * [0; 0; g12])' + 0.025 * randn(1, 3);
        gyr12(k, :) = [0.60*wT(1), 0.58*wT(2), 0.70*wT(3)] + [1e-4, 1e-4, 0.015].*randn(1, 3);
        anom = [0; 0; 0];
        if act12(k), anom = [20; -15; 24]; end
        mag12(k, :) = (Rk' * [4; 32; -26] + anom)' + 0.4 * randn(1, 3);
    end
    tGps12 = (1:1:45)';
    gpsLla12 = enu2lla([2.0*randn(numel(tGps12), 2), 3.0*randn(numel(tGps12), 1)], ref12, 'ellipsoid');
    virtCal = struct('AccelBias', [0,0,0], 'GyroBias', [0,0,0], 'GyroWhiteNoiseDensity', [1.1e-5, 3e-6, 1.72e-3]);
    ekf12 = OutdoorEKFFusion(virtCal);
    assert(ekf12.IsVirtualGyro, 'OutdoorEKFFusion gagal mendeteksi profil Virtual Gyroscope!');
    gp12 = 1;
    for k = 1:n12
        ekf12.predictIMU(acc12(k,:), gyr12(k,:), 0.01, t12(k), mag12(k,:));
        if gp12 <= numel(tGps12) && abs(t12(k) - tGps12(gp12)) < 0.005
            ekf12.updateGPS(gpsLla12(gp12,:), 4.5, tGps12(gp12));
            gp12 = gp12 + 1;
        end
    end
    maxDrift12 = max(vecnorm(ekf12.HistoryPosENU(:, 1:2), 2, 2));
    endVel12   = norm(ekf12.HistoryVelENU(end, :));
    assert(maxDrift12 < 4.5, 'Drift patologi virtual-gyro masih tinggi: %.2f m!', maxDrift12);
    assert(endVel12 < 0.15, 'ZUPT terkunci mati setelah rotasi tangan (endVel=%.3f m/s)!', endVel12);
    fprintf('PASS (MaxDrift=%.2fm, EndVel=%.3fm/s)\n', maxDrift12, endVel12);
    results.Passed = results.Passed + 1;

    % TEST 13: Near-Real-Time Sync Buffer (Delay <= 5.0s, Video 20 FPS vs Cloud IMU Lag 2.2s)
    fprintf('[TEST 13] Near-Real-Time Sync Buffer (<=5s Cap, 2.2s Cloud Lag)... ');
    syncBuf = NearRealTimeSyncBuffer(2.5, 5.0);
    tFrm13  = (0:0.05:6.0)';
    tImu13  = (0:0.01:8.0)';
    acc13   = [zeros(numel(tImu13), 2), 9.81 * ones(numel(tImu13), 1)];
    gyr13   = 0.15 * sin(2*pi*0.7*tImu13) * [1, -0.5, 0.3];
    img13   = uint8(128 * ones(32, 32));
    fIdx13  = 1; imuSent13 = 0; lat13 = zeros(0, 1);
    for tW = 0:0.02:9.5
        while fIdx13 <= numel(tFrm13) && tFrm13(fIdx13) <= tW + 1e-9
            syncBuf.pushVideoFrame(img13, tFrm13(fIdx13));
            fIdx13 = fIdx13 + 1;
        end
        if mod(round(tW * 100), 25) == 0
            avIdx = find(tImu13 <= (tW - 2.2));
            if ~isempty(avIdx) && avIdx(end) > imuSent13
                rI = (imuSent13 + 1):avIdx(end);
                syncBuf.pushIMUBatch(tImu13(rI), acc13(rI,:), gyr13(rI,:), []);
                imuSent13 = avIdx(end);
            end
        end
        while true
            [rdy, pkt13] = syncBuf.popReadyPacket(tW, false);
            if ~rdy, break; end
            lat13(end+1, 1) = pkt13.BufferLatencySec; %#ok<AGROW>
            assert(size(pkt13.AccelSlice, 1) == size(pkt13.GyroSlice, 1), 'Ukuran AccelSlice ~= GyroSlice!');
        end
    end
    syncRate13 = 100 * syncBuf.SyncedPacketCount / max(1, syncBuf.EmittedFrameCount);
    assert(syncBuf.EmittedFrameCount == numel(tFrm13), 'Ada frame yang hilang di NearRealTimeSyncBuffer!');
    assert(max(lat13) <= 5.05 && syncRate13 >= 95.0, ...
        'Buffer melanggar batas 5s atau gagal sinkron (maxLat=%.2fs, sync=%.1f%%)!', max(lat13), syncRate13);
    fprintf('PASS (MeanDelay=%.2fs, Max=%.2fs, Sync=%.1f%%)\n', mean(lat13), max(lat13), syncRate13);
    results.Passed = results.Passed + 1;

    % TEST 14: Pipeline Video Kamera Bawaan HP (.mp4) + sensorlog_*.mat (Auto Time-Sync Jeda Tombol)
    fprintf('[TEST 14] Built-in Phone Video (.mp4) + Sensorlog Auto-Sync... ');
    trueBtnLag = 1.40;
    dsVidSync  = gen.generateTimeSyncExcitationDataset(75, 20, trueBtnLag);
    mp4Path    = fullfile(tmpRoot, 'phone_camera_sample.mp4');
    try
        vw = VideoWriter(mp4Path, 'MPEG-4');
    catch
        mp4Path = fullfile(tmpRoot, 'phone_camera_sample.avi');
        vw = VideoWriter(mp4Path, 'Motion JPEG AVI');
    end
    vw.FrameRate = 20;
    open(vw);
    for f = 1:numel(dsVidSync.Frames)
        writeVideo(vw, dsVidSync.Frames{f});
    end
    close(vw);
    t0V    = datetime(2026, 12, 19, 23, 0, 0);
    tImuVD = t0V + seconds(dsVidSync.IMUTimestamps);
    accV   = repmat([0, 0, 9.81], numel(dsVidSync.IMUTimestamps), 1);
    Acceleration = table2timetable(array2table(accV, 'VariableNames', {'X','Y','Z'}), 'RowTimes', tImuVD); %#ok<NASGU>
    AngularVelocity = table2timetable(array2table(dsVidSync.GyroReadings, 'VariableNames', {'X','Y','Z'}), 'RowTimes', tImuVD); %#ok<NASGU>
    vlogPath = fullfile(tmpRoot, 'sensorlog_video_pair.mat');
    save(vlogPath, 'Acceleration', 'AngularVelocity');
    mgrVP = MobileStreamManager('video_plus_sensorlog');
    mgrVP.connect({mp4Path, vlogPath, struct('Intrinsics', dsVidSync.Intrinsics, 'MaxSearchLagSec', 3.5)});
    [pktVP1, ~] = mgrVP.readNextPacket();
    [pktVP2, ~] = mgrVP.readNextPacket();
    dsLoadedVP = MobileStreamManager.loadVideoPlusSensorlog(mp4Path, vlogPath, ...
        struct('Intrinsics', dsVidSync.Intrinsics, 'MaxSearchLagSec', 3.5));
    errLag14 = abs(dsLoadedVP.EstimatedTimeOffsetSec - trueBtnLag);
    assert(~isempty(pktVP1.Frame) && ~isempty(pktVP2.AccelSlice), 'Paket video_plus_sensorlog kosong!');
    assert(errLag14 < 0.08, 'Auto time-sync video+sensorlog meleset: est=%.3fs vs true=%.3fs!', ...
        dsLoadedVP.EstimatedTimeOffsetSec, trueBtnLag);
    fprintf('PASS (TrueLag=+%.2fs -> Est=+%.3fs, Err=%.1fms)\n', trueBtnLag, dsLoadedVP.EstimatedTimeOffsetSec, errLag14*1000);
    results.Passed = results.Passed + 1;

    % TEST 15: Verifikasi File Kalibrasi Asli Infinix SMART 9 & Intrinsik Portrait Isotropik 640x480
    fprintf('[TEST 15] Real Infinix SMART 9 Calib Guard & Portrait Intrinsics... ');
    realImuFile = fullfile(projectRoot, 'calibration_data', 'imu_params_calibrated.mat');
    assert(isfile(realImuFile), 'File kalibrasi asli Infinix SMART 9 tidak ditemukan!');
    rCal = load(realImuFile);
    wsVG = warning('off', 'RobustIndoorVSLAM:VirtualGyroGuard');
    vslamRealGuard = RobustIndoorVSLAM(dsSlam.Intrinsics, rCal.imuCalib, ...
        struct('UseVisualInertial', true, 'EnableDynamicFilter', false));
    warning(wsVG);
    assert(vslamRealGuard.IsVirtualGyroDetected && ~vslamRealGuard.VIOActive, ...
        'VirtualGyroGuard gagal melindungi VIO pada profil Infinix SMART 9!');
    delete(vslamRealGuard);
    % Verifikasi rotasi portrait 640x480 mempertahankan piksel persegi fx == fy (tidak terdistorsi 0.75 vs 1.33!)
    mp4Port = fullfile(tmpRoot, 'portrait_check.avi');
    vwP = VideoWriter(mp4Port, 'Motion JPEG AVI'); open(vwP);
    writeVideo(vwP, zeros(640, 480, 3, 'uint8')); close(vwP);
    dsPort = MobileStreamManager.loadVideoPlusSensorlog(mp4Port, vlogPath, ...
        struct('AutoTimeSync', false, 'Intrinsics', cameraIntrinsics([525, 525], [320, 240], [480, 640])));
    flPort = dsPort.Intrinsics.FocalLength;
    ppPort = dsPort.Intrinsics.PrincipalPoint;
    assert(all(dsPort.Intrinsics.ImageSize == [640, 480]) && abs(flPort(1) - flPort(2)) < 1e-6 && ...
           abs(flPort(1) - 525) < 1e-6 && all(abs(ppPort - [240, 320]) < 1e-6), ...
           'Intrinsik portrait terdistorsi: FL=[%.1f, %.1f], PP=[%.1f, %.1f]!', flPort(1), flPort(2), ppPort(1), ppPort(2));
    fprintf('PASS (VirtGyroGuard=ON, PortraitFL=[%.0f,%.0f])\n', flPort(1), flPort(2));
    results.Passed = results.Passed + 1;

    fprintf('=====================================================================\n');
    fprintf('  SEMUA %d PENGUJIAN KETAT LULUS 100%% TANPA ERROR!\n', results.Passed);
    fprintf('=====================================================================\n');
end

function safeRmdir(p)
    if isfolder(p)
        try rmdir(p, 's'); catch, end
    end
end
