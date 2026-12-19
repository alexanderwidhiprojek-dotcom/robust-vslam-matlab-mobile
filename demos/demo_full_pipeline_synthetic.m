function summary = demo_full_pipeline_synthetic(showFigures)
%DEMO_FULL_PIPELINE_SYNTHETIC Benchmark Simulasi Terkontrol End-to-End (Zero Ground-Truth Leak)
%   Menghasilkan 4 grafik evaluasi jujur di folder output/figures/ (semua hasil
%   peta & trajektori murni berasal dari algoritma SLAM/EKF tanpa fallback ke
%   data Ground Truth).

    if nargin < 1, showFigures = true; end
    figVis = 'off';
    if showFigures && usejava('desktop'), figVis = 'on'; end

    thisDir     = fileparts(mfilename('fullpath'));
    projectRoot = fileparts(thisDir);
    addpath(projectRoot);
    env = startup_project(true);

    figDir   = fullfile(projectRoot, 'output', 'figures');
    cloudDir = fullfile(projectRoot, 'output', 'pointclouds');
    eurocDir = fullfile(projectRoot, 'output', 'euroc_sample');

    fprintf('[1/5] Kalibrasi IMU (6-Posisi IEEE Tumble + Allan Variance)...\n');
    rng(42);
    gen = SyntheticEnvironmentGenerator(42);
    sixPosLog = gen.generate6PositionIMUCalibrationLogs(15, 100);
    calib6    = calibrateIMU6Position(sixPosLog);

    staticLog = gen.generateStaticIMUCalibrationLog(120, 100);
    ext = estimateCamIMUExtrinsics('identity_aligned');
    imuSavePath = fullfile(projectRoot, 'calibration_data', 'imu_params_calibrated.mat');
    imuCalib = calibrateMobileIMU(staticLog.AccelReadings, staticLog.GyroReadings, ...
        staticLog.SampleRate, ext.CameraToIMURigid, imuSavePath);

    fprintf('      True Accel Bias       : [%.4f, %.4f, %.4f] m/s^2\n', sixPosLog.TrueAccelBias);
    fprintf('      Kalibrasi 6-Posisi    : [%.4f, %.4f, %.4f] m/s^2 (Scale: [%.3f, %.3f, %.3f])\n', ...
        calib6.AccelBias, calib6.AccelScaleFactor);
    fprintf('      Allan 1-Posisi Tilt   : Roll=%.2f, Pitch=%.2f deg\n\n', ...
        imuCalib.EstimatedTiltDeg(1), imuCalib.EstimatedTiltDeg(2));

    f1 = createLightFigure(figVis, [100, 100, 1050, 440]);
    subplot(1, 2, 1);
    loglog(imuCalib.AllanTauAccel, imuCalib.AllanDevAccel, '-o', 'LineWidth', 1.5, 'MarkerSize', 4);
    grid on; xlabel('Cluster Time \tau [s]'); ylabel('\sigma_a(\tau) [m/s^2]');
    title('Accelerometer Allan Deviation (Simulasi)'); legend({'X', 'Y', 'Z'}, 'Location', 'best');
    subplot(1, 2, 2);
    loglog(imuCalib.AllanTauGyro, imuCalib.AllanDevGyro, '-s', 'LineWidth', 1.5, 'MarkerSize', 4);
    grid on; xlabel('Cluster Time \tau [s]'); ylabel('\sigma_\omega(\tau) [rad/s]');
    title('Gyroscope Allan Deviation (Simulasi)'); legend({'X', 'Y', 'Z'}, 'Location', 'best');
    exportgraphics(f1, fullfile(figDir, 'fig1_imu_allan_calibration.png'), 'Resolution', 180);
    if strcmp(figVis, 'off'), close(f1); end

    % -------------------------------------------------------------------------
    fprintf('[2/5] Eksperimen A/B Indoor VSLAM (360 deg + Objek Bergerak)...\n');
    dsIndoor = gen.generateIndoorDataset(140, 20, true, 0.0, 2*pi*1.05);

    rec = SessionRecorder();
    dsSmall = dsIndoor;
    dsSmall.Frames = dsIndoor.Frames(1:25);
    dsSmall.FrameTimestamps = dsIndoor.FrameTimestamps(1:25);
    rec.exportToEuRoCFolder(eurocDir, dsSmall);

    % A: VSLAM Standar Tanpa Dynamic Object Filtering
    vslamBaseline = RobustIndoorVSLAM(dsIndoor.Intrinsics, [], ...
        struct('EnableDynamicFilter', false, 'UseVisualInertial', false));
    mgrA = MobileStreamManager('replay_session');
    mgrA.connect(dsIndoor);
    while true
        [pkt, more] = mgrA.readNextPacket();
        if isnan(pkt.Timestamp), break; end
        vslamBaseline.processPacket(pkt);
        if ~more, break; end
    end
    evalBaseline = vslamBaseline.evaluateAgainstGroundTruth(dsIndoor);

    % B: Robust VSLAM DENGAN Dynamic Object Filtering
    vslamRobust = RobustIndoorVSLAM(dsIndoor.Intrinsics, [], ...
        struct('EnableDynamicFilter', true, 'UseVisualInertial', false));
    mgrB = MobileStreamManager('replay_session');
    mgrB.connect(dsIndoor);
    sampleOverlayRGB = [];
    bestRejCount     = -1;
    while true
        [pkt, more] = mgrB.readNextPacket();
        if isnan(pkt.Timestamp), break; end
        infoB = vslamRobust.processPacket(pkt);
        if ~isempty(pkt.DynamicGTBBox) && infoB.NumRejectedFeatures > bestRejCount
            bestRejCount     = infoB.NumRejectedFeatures;
            sampleOverlayRGB = infoB.OverlayRGB;
        end
        if ~more, break; end
    end
    evalRobust = vslamRobust.evaluateAgainstGroundTruth(dsIndoor);

    fprintf('      Tanpa Filter : ATE RMSE=%.4f m | Coverage=%.1f%% | Keyframes=%d\n', ...
        evalBaseline.ATE_RMSE_m, evalBaseline.TrackingCoveragePct, evalBaseline.NumKeyFrames);
    fprintf('      Robust Filter: ATE RMSE=%.4f m | Coverage=%.1f%% | Recall=%.1f%% | Static FPR=%.2f%%\n\n', ...
        evalRobust.ATE_RMSE_m, evalRobust.TrackingCoveragePct, ...
        100*evalRobust.DynamicMaskMetrics.DynamicRecall, 100*evalRobust.DynamicMaskMetrics.StaticFrameFalsePositiveRate);

    f2 = createLightFigure(figVis, [100, 100, 1150, 480]);
    subplot(1, 2, 1);
    if ~isempty(sampleOverlayRGB), imshow(sampleOverlayRGB); end
    title('Dynamic Object Masking (Hijau=Statis, Merah=Ditolak)');
    subplot(1, 2, 2);
    hold on;
    plot3(dsIndoor.GroundTruthPos(:,1), dsIndoor.GroundTruthPos(:,2), dsIndoor.GroundTruthPos(:,3), ...
        'k-', 'LineWidth', 2.2, 'DisplayName', 'Ground Truth (360 deg)');
    if evalBaseline.Initialized
        plot3(evalBaseline.AlignedTrajectory(:,1), evalBaseline.AlignedTrajectory(:,2), evalBaseline.AlignedTrajectory(:,3), ...
            'r--', 'LineWidth', 1.6, 'DisplayName', sprintf('VSLAM Standar (ATE=%.3fm)', evalBaseline.ATE_RMSE_m));
    end
    if evalRobust.Initialized
        plot3(evalRobust.AlignedTrajectory(:,1), evalRobust.AlignedTrajectory(:,2), evalRobust.AlignedTrajectory(:,3), ...
            'b-o', 'LineWidth', 1.8, 'MarkerSize', 4, 'DisplayName', sprintf('Robust VSLAM (ATE=%.3fm)', evalRobust.ATE_RMSE_m));
    end
    hold off; grid on; axis equal; view(35, 28);
    xlabel('X [m]'); ylabel('Y [m]'); zlabel('Z [m]');
    title('Trajektori Keyframe Indoor VSLAM (Sim3 pada viewIds Asli)');
    legend('Location', 'best');
    exportgraphics(f2, fullfile(figDir, 'fig2_indoor_vslam_ab_comparison.png'), 'Resolution', 180);
    if strcmp(figVis, 'off'), close(f2); end

    % -------------------------------------------------------------------------
    fprintf('[3/5] Mengekspor 3D Point Cloud MURNI Hasil VSLAM & Peta Navigasi 2D A*...\n');
    if ~evalRobust.Initialized || size(evalRobust.AlignedMapPoints, 1) < 30
        error('demo_full_pipeline_synthetic:VSLAMNotInitialized', ...
            'VSLAM tidak menghasilkan cukup titik peta (tidak boleh fallback ke Ground Truth!).');
    end

    cloudPrefix = fullfile(cloudDir, 'ruangan_indoor_vslam');
    cloudOut = PointCloudExporter.processAndExport( ...
        evalRobust.AlignedMapPoints, evalRobust.AlignedCameraPoses, dsIndoor.FrameTimestamps, cloudPrefix, ...
        struct('AutoMetricScale', false));
    navOut = OccupancyGridNavigator.buildMapAndPlanPath(cloudOut.CleanPoints, cloudOut.TrajectoryXYZ, ...
        struct('ResolutionCellsPerM', 10, 'RobotRadiusM', 0.22));

    fprintf('      Point Cloud VSLAM     : %d titik (-%d outlier) -> %s\n', ...
        cloudOut.NumCleanPoints, cloudOut.NumOutliersRemoved, cloudOut.PLYFilePath);
    fprintf('      Rute Navigasi 2D A*   : Ditemukan=%s | Panjang=%.2f m\n\n', ...
        string(navOut.PathFound), navOut.PathLengthM);

    f3 = createLightFigure(figVis, [100, 100, 1150, 480]);
    subplot(1, 2, 1);
    scatter3(cloudOut.CleanPoints(:,1), cloudOut.CleanPoints(:,2), cloudOut.CleanPoints(:,3), ...
        10, double(cloudOut.PointCloud.Color)/255.0, 'filled');
    hold on;
    plot3(cloudOut.TrajectoryXYZ(:,1), cloudOut.TrajectoryXYZ(:,2), cloudOut.TrajectoryXYZ(:,3), 'r-', 'LineWidth', 2.0);
    hold off; axis equal; grid on; view(38, 26);
    xlabel('X [m]'); ylabel('Y [m]'); zlabel('Z [m]');
    title(sprintf('Pure-VSLAM 3D Point Cloud (%d titik)', cloudOut.NumCleanPoints));

    ax2 = subplot(1, 2, 2);
    show(navOut.OccupancyMap, 'Parent', ax2);
    hold(ax2, 'on');
    plot(ax2, cloudOut.TrajectoryXYZ(:,1), cloudOut.TrajectoryXYZ(:,2), 'c--', 'LineWidth', 1.3, 'DisplayName', 'Lintasan Keyframe');
    plot(ax2, navOut.StartWorldXY(1), navOut.StartWorldXY(2), 'go', 'MarkerSize', 9, 'MarkerFaceColor', 'g', 'DisplayName', 'Start');
    plot(ax2, navOut.GoalWorldXY(1), navOut.GoalWorldXY(2), 'rp', 'MarkerSize', 11, 'MarkerFaceColor', 'r', 'DisplayName', 'Goal');
    if navOut.PathFound
        plot(ax2, navOut.PathWorldXY(:,1), navOut.PathWorldXY(:,2), 'b-', 'LineWidth', 2.5, 'DisplayName', 'Rute Optimal A*');
    end
    hold(ax2, 'off');
    title(ax2, sprintf('2D Occupancy Grid & Path Planning A* (%.2f m)', navOut.PathLengthM));
    legend(ax2, 'Location', 'best');
    exportgraphics(f3, fullfile(figDir, 'fig3_pointcloud_and_2d_astar_nav.png'), 'Resolution', 180);
    if strcmp(figVis, 'off'), close(f3); end

    % -------------------------------------------------------------------------
    fprintf('[4/5] Outdoor 15-State ES-EKF (Declination + Hard-Iron + 14s GPS Outage)...\n');
    rng(42);
    dsOutdoor = gen.generateOutdoorDataset(100, 100, 1, struct('DeclinationDeg', 8.5, 'HardIronUT', [4.2, -3.1, 2.6]));
    ekf = OutdoorEKFFusion(imuCalib);
    ekfRes = ekf.runBatchDataset(dsOutdoor);

    fprintf('      RMSE Raw GPS 2D            : %.2f m\n', ekfRes.RMSE_RawGPS_2D_m);
    fprintf('      RMSE Baseline Polyfit 2D   : %.2f m (replikasi gaya Hazem)\n', ekfRes.RMSE_Hazem_2D_m);
    fprintf('      RMSE ES-EKF 2D (Simulasi)  : %.2f m (3D: %.2f m)\n\n', ekfRes.RMSE_EKF_2D_m, ekfRes.RMSE_EKF_3D_m);

    f4 = createLightFigure(figVis, [100, 100, 1150, 480]);
    subplot(1, 2, 1);
    hold on;
    plot(ekfRes.GroundTruthENU(:,1), ekfRes.GroundTruthENU(:,2), 'k-', 'LineWidth', 2.2, 'DisplayName', 'Ground Truth');
    scatter(ekfRes.RawGPSENU(:,1), ekfRes.RawGPSENU(:,2), 18, [0.85, 0.35, 0.20], 'filled', 'MarkerFaceAlpha', 0.5, ...
        'DisplayName', sprintf('Raw GPS (RMSE=%.2fm)', ekfRes.RMSE_RawGPS_2D_m));
    plot(ekfRes.HazemBaselineENU(:,1), ekfRes.HazemBaselineENU(:,2), 'm--', 'LineWidth', 1.4, ...
        'DisplayName', sprintf('Simulasi Polyfit (RMSE=%.2fm)', ekfRes.RMSE_Hazem_2D_m));
    plot(ekfRes.FusedPosENU(:,1), ekfRes.FusedPosENU(:,2), 'b-', 'LineWidth', 2.2, ...
        'DisplayName', sprintf('15-State ES-EKF (RMSE=%.2fm)', ekfRes.RMSE_EKF_2D_m));
    hold off; axis equal; grid on;
    xlabel('East [m]'); ylabel('North [m]');
    title('Simulasi Outdoor EKF (Hard-Iron + Declination + 14s Outage)');
    legend('Location', 'best');

    subplot(1, 2, 2);
    errHazemT = vecnorm(ekfRes.HazemBaselineENU(:,1:2) - ekfRes.GroundTruthENU(:,1:2), 2, 2);
    errEkfT   = vecnorm(ekfRes.FusedPosENU(:,1:2) - ekfRes.GroundTruthENU(:,1:2), 2, 2);
    plot(ekfRes.Timestamps, errHazemT, 'm--', 'LineWidth', 1.3, 'DisplayName', 'Error Simulasi Polyfit');
    hold on;
    plot(ekfRes.Timestamps, errEkfT, 'b-', 'LineWidth', 1.8, 'DisplayName', 'Error 15-State ES-EKF');
    yl = ylim;
    patch([62 76 76 62], [0 0 yl(2) yl(2)], [1 0.85 0.85], ...
        'FaceAlpha', 0.3, 'EdgeColor', 'none', 'DisplayName', 'Zona GPS Hilang (14s Outage)');
    hold off; grid on;
    xlabel('Waktu [detik]'); ylabel('Error Posisi 2D [m]');
    title('Error Posisi Sepanjang Waktu (Simulasi)');
    legend('Location', 'best');
    exportgraphics(f4, fullfile(figDir, 'fig4_outdoor_ekf_vs_hazem.png'), 'Resolution', 180);
    if strcmp(figVis, 'off'), close(f4); end

    fprintf('[5/5] Benchmark simulasi selesai! Grafik tersimpan di:\n      %s\n', figDir);

    delete(vslamBaseline);
    delete(vslamRobust);

    summary = struct( ...
        'Environment', env, ...
        'IMU6PosCalibration', calib6, ...
        'IMUCalibration', imuCalib, ...
        'IndoorBaselineEval', evalBaseline, ...
        'IndoorRobustEval', evalRobust, ...
        'PointCloudExport', cloudOut, ...
        'NavigationResult', navOut, ...
        'OutdoorEKFResult', ekfRes);
end

function fig = createLightFigure(figVis, pos)
    fig = figure('Visible', figVis, 'Position', pos, 'Color', 'w');
    if exist('theme', 'file') > 0
        try theme(fig, 'light'); catch, end
    end
end
