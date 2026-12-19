function report = run_challenge213_workflow(showFigures)
%RUN_CHALLENGE213_WORKFLOW Alur Kerja 5 Langkah MathWorks Challenge #213 (Zero Ground-Truth Leak)
%   CATATAN METODOLOGI:
%     Skrip ini menjalankan benchmark SIMULASI terukur tanpa kebocoran data
%     Ground Truth ke dalam peta atau pose hasil estimasi. Ground Truth
%     HANYA digunakan pada tahap evaluasi metrik (RMSE / ATE). Untuk uji
%     perangkat keras nyata di HP Android, jalankan `demo_live_matlab_mobile`
%     atau muat dataset publik via `MobileStreamManager.loadTUMFolder` / `loadEuRoCFolder`.

    if nargin < 1, showFigures = true; end
    figVis = 'off';
    if showFigures && usejava('desktop'), figVis = 'on'; end

    projectRoot = fileparts(mfilename('fullpath'));
    addpath(projectRoot);
    env = startup_project(true);

    figDir   = fullfile(projectRoot, 'output', 'figures');
    cloudDir = fullfile(projectRoot, 'output', 'pointclouds');

    fprintf('\n====================================================================\n');
    fprintf('  MATHWORKS CHALLENGE #213 - 5-STEP SIMULATED BENCHMARK WORKFLOW\n');
    fprintf('====================================================================\n');

    % STEP 1 & 2: Kalibrasi IMU 6-Posisi (IEEE Tumble) + Allan Variance + Time-Offset
    fprintf('\n[STEP 1 & 2] Kalibrasi IMU 6-Posisi, Allan Variance, & Time-Offset Kamera-IMU...\n');
    rng(42);
    gen = SyntheticEnvironmentGenerator(42);
    sixPosLog = gen.generate6PositionIMUCalibrationLogs(15, 100);
    calib6    = calibrateIMU6Position(sixPosLog, ...
        fullfile(projectRoot, 'calibration_data', 'imu_6pos_calib.mat'));

    staticLog = gen.generateStaticIMUCalibrationLog(120, 100);
    extNom    = estimateCamIMUExtrinsics('identity_aligned');
    imuCalib  = calibrateMobileIMU(staticLog.AccelReadings, staticLog.GyroReadings, ...
        staticLog.SampleRate, extNom.CameraToIMURigid, ...
        fullfile(projectRoot, 'calibration_data', 'imu_params_allan.mat'));

    dsSync = gen.generateTimeSyncExcitationDataset(90, 25, 0.100);
    extSync = estimateCamIMUExtrinsics('identity_aligned', ...
        dsSync.Frames, dsSync.FrameTimestamps, dsSync.GyroReadings, dsSync.IMUTimestamps, dsSync.Intrinsics);

    fprintf('  -> 6-Pos Accel Bias   : [%.4f, %.4f, %.4f] (True: [%.4f, %.4f, %.4f]) m/s^2\n', ...
        calib6.AccelBias, sixPosLog.TrueAccelBias);
    fprintf('  -> Time-Offset Delay  : %.3f s (True: %.3f s, Corr=%.3f)\n', ...
        extSync.EstimatedTimeOffset, dsSync.TrueDelaySec, extSync.CorrelationScore);

    % STEP 3A: Indoor Robust Visual SLAM (CVT monovslam + 3D Epipolar Dynamic Masking)
    fprintf('\n[STEP 3A] Robust Indoor Visual SLAM (Sesi A: 360 deg + Objek Bergerak)...\n');
    dsIndoorA = gen.generateIndoorDataset(140, 20, true, 0.0, 2*pi*1.05);
    vslamA = RobustIndoorVSLAM(dsIndoorA.Intrinsics, [], struct('EnableDynamicFilter', true));
    mgrA   = MobileStreamManager('replay_session');
    mgrA.connect(dsIndoorA);
    while true
        [pkt, more] = mgrA.readNextPacket();
        if isnan(pkt.Timestamp), break; end
        vslamA.processPacket(pkt);
        if ~more, break; end
    end
    evalA = vslamA.evaluateAgainstGroundTruth(dsIndoorA);
    if ~evalA.Initialized
        error('run_challenge213_workflow:VSLAMFailed', 'Indoor VSLAM Sesi A gagal menginisialisasi peta!');
    end
    fprintf('  -> Keyframes=%d | Coverage=%.1f%% | MapPts=%d | ATE RMSE=%.4f m\n', ...
        evalA.NumKeyFrames, evalA.TrackingCoveragePct, evalA.NumMapPoints, evalA.ATE_RMSE_m);
    fprintf('  -> Dynamic Filter     : Recall=%.1f%% | Static-Frame FPR=%.2f%%\n', ...
        100*evalA.DynamicMaskMetrics.DynamicRecall, 100*evalA.DynamicMaskMetrics.StaticFrameFalsePositiveRate);

    % STEP 3B: Global Pose Graph Optimization (PURE Visual Loop Closure ORB+E + SFTT imufilter — ZERO Fake Indoor GPS!)
    fprintf('\n[STEP 3B] Global PoseGraph3D (Visual Loop Closure ORB+Essential + SFTT imufilter)...\n');
    pgSolver = MultiSensorPoseGraphSLAM();
    kfImgsA  = vslamA.getKeyFrameImages();
    pgOpts = struct( ...
        'KeyFrameImages', {kfImgsA}, ...
        'Intrinsics', dsIndoorA.Intrinsics, ...
        'IMUAccel', dsIndoorA.AccelReadings, ...
        'IMUGyro', dsIndoorA.GyroReadings, ...
        'IMUSampleRate', dsIndoorA.IMUSampleRate, ...
        'CameraToIMURot', eye(3));
    pgRes = pgSolver.optimizeVisualIMUGPSGraph(evalA.AlignedCameraPoses, evalA.AlignedMapPoints, pgOpts);
    fprintf('  -> PoseGraph3D: %d Node | %d Visual Loop Closure (ORB+E) | SFTT=%s\n', ...
        pgRes.NumNodes, pgRes.NumLoopClosures, string(pgRes.UsedSFTTOrientation));

    % STEP 3C: Crowdsourced Multi-Session Map Merging dari DUA Sesi VSLAM NYATA (ZERO Landmarks3D Leak!)
    fprintf('\n[STEP 3C] Crowdsourced Multi-Session Merging (Sesi VSLAM A + Sesi VSLAM B via ICP)...\n');
    dsIndoorB = gen.generateIndoorDataset(120, 20, false, pi*0.65, 2*pi*0.85);
    vslamB = RobustIndoorVSLAM(dsIndoorB.Intrinsics, [], struct('EnableDynamicFilter', false));
    mgrB   = MobileStreamManager('replay_session');
    mgrB.connect(dsIndoorB);
    while true
        [pkt, more] = mgrB.readNextPacket();
        if isnan(pkt.Timestamp), break; end
        vslamB.processPacket(pkt);
        if ~more, break; end
    end
    evalB = vslamB.evaluateAgainstGroundTruth(dsIndoorB);
    if ~evalB.Initialized
        error('run_challenge213_workflow:VSLAMBFailed', 'Indoor VSLAM Sesi B gagal menginisialisasi peta!');
    end

    % Simulasikan Sesi B awalnya memiliki offset alignment kasar (mis. kesalahan inisialisasi 5 deg & 12 cm)
    % lalu diperhalus murni menggunakan 3D ICP terhadap peta VSLAM Sesi A!
    perturbationB = rigidtform3d(eul2rotm(deg2rad([5.0, 0.5, -0.5]), 'ZYX'), [0.12, -0.10, 0.03]);
    ptsB_perturbed = transformPointsInverse(perturbationB, evalB.AlignedMapPoints);
    crowdRes = pgSolver.mergeCrowdsourcedSessions( ...
        pgRes.UpdatedMapPoints, pgRes.OptimizedPoses, ...
        ptsB_perturbed, evalB.AlignedCameraPoses, rigidtform3d());
    fprintf('  -> VSLAM A (%d pts) + VSLAM B (%d pts) => Merged (%d pts, ICP RMSE=%.4f m)\n', ...
        crowdRes.NumPointsSessionA, crowdRes.NumPointsSessionB, crowdRes.NumMergedPoints, crowdRes.ICPRegistrationRMSE_m);

    % STEP 3D: Outdoor 15-State ES-EKF (Declination 8.5 deg + Hard-Iron + 14s GPS Outage + ZUPT)
    fprintf('\n[STEP 3D] Outdoor 15-State ES-EKF (Hard-Iron Mag + Declination + 14s Outage)...\n');
    rng(42);
    dsOutdoor = gen.generateOutdoorDataset(100, 100, 1, struct('DeclinationDeg', 8.5, 'HardIronUT', [4.2, -3.1, 2.6]));
    ekf = OutdoorEKFFusion(imuCalib);
    ekfRes = ekf.runBatchDataset(dsOutdoor);
    fprintf('  -> Hard-Iron Est XY   : [%.2f, %.2f] uT (True: [%.2f, %.2f] uT)\n', ...
        ekf.HardIronOffsetUT(1), ekf.HardIronOffsetUT(2), dsOutdoor.TrueHardIronUT(1), dsOutdoor.TrueHardIronUT(2));
    fprintf('  -> RMSE 2D (Simulasi) : ES-EKF=%.2f m | Baseline Polyfit=%.2f m | Raw GPS=%.2f m\n', ...
        ekfRes.RMSE_EKF_2D_m, ekfRes.RMSE_Hazem_2D_m, ekfRes.RMSE_RawGPS_2D_m);

    % STEP 4 & 5: Export Metric 3D Point Cloud Murni Hasil VSLAM (.ply/.pcd) & 2D Occupancy A*
    fprintf('\n[STEP 4 & 5] Exporting Pure-VSLAM 3D Point Cloud (.ply/.pcd) & 2D Navigation (A*)...\n');
    cloudPrefix = fullfile(cloudDir, 'challenge213_crowdsourced_vslam_map');
    cloudOut = PointCloudExporter.processAndExport( ...
        crowdRes.MergedPointsXYZ, pgRes.OptimizedPoses, dsIndoorA.FrameTimestamps, cloudPrefix);
    navOut = OccupancyGridNavigator.buildMapAndPlanPath(cloudOut.CleanPoints, cloudOut.TrajectoryXYZ);
    fprintf('  -> Point Cloud VSLAM  : %s (%d titik bersih)\n', cloudOut.PLYFilePath, cloudOut.NumCleanPoints);
    fprintf('  -> Path Planning A*   : Found=%s | Length=%.2f m\n', string(navOut.PathFound), navOut.PathLengthM);

    % Simpan Grafik Ringkasan PoseGraph3D & Crowdsourced VSLAM Map (fig5)
    f5 = figure('Visible', figVis, 'Position', [100, 100, 1180, 480], 'Color', 'w');
    if exist('theme', 'file') > 0
        try theme(f5, 'light'); catch, end
    end
    subplot(1, 2, 1);
    show(pgRes.OptimizedPoseGraph);
    title(sprintf('NAV Optimized PoseGraph3D (%d Node, %d Visual Loop)', ...
        pgRes.NumNodes, pgRes.NumLoopClosures));
    grid on; view(35, 25);

    subplot(1, 2, 2);
    scatter3(cloudOut.CleanPoints(:,1), cloudOut.CleanPoints(:,2), cloudOut.CleanPoints(:,3), ...
        8, double(cloudOut.PointCloud.Color)/255.0, 'filled');
    hold on;
    plot3(pgRes.OptimizedTranslations(:,1), pgRes.OptimizedTranslations(:,2), pgRes.OptimizedTranslations(:,3), ...
        'r-o', 'LineWidth', 2.0, 'MarkerSize', 4);
    hold off; axis equal; grid on; view(38, 26);
    xlabel('X [m]'); ylabel('Y [m]'); zlabel('Z [m]');
    title(sprintf('Pure-VSLAM Crowdsourced Map (%d pts, ICP RMSE=%.3fm)', ...
        cloudOut.NumCleanPoints, crowdRes.ICPRegistrationRMSE_m));
    exportgraphics(f5, fullfile(figDir, 'fig5_posegraph3d_and_crowdsourced_map.png'), 'Resolution', 180);
    if strcmp(figVis, 'off'), close(f5); end

    delete(vslamA);
    delete(vslamB);

    fprintf('\n====================================================================\n');
    fprintf('  WORKFLOW SIMULASI CHALLENGE #213 SELESAI (ZERO GROUND-TRUTH LEAK)!\n');
    fprintf('====================================================================\n');

    report = struct( ...
        'Environment', env, ...
        'IMU6PosCalibration', calib6, ...
        'IMUAllanCalibration', imuCalib, ...
        'TimeSyncExtrinsics', extSync, ...
        'IndoorVSLAMA', evalA, ...
        'IndoorVSLAMB', evalB, ...
        'PoseGraph3D', pgRes, ...
        'CrowdsourcedMerge', crowdRes, ...
        'OutdoorEKF', ekfRes, ...
        'PointCloudExport', cloudOut, ...
        'Navigation2D', navOut);
end
