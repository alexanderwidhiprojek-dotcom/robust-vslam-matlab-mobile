function report = demo_hardware_fixes_and_innovations()
%DEMO_HARDWARE_FIXES_AND_INNOVATIONS Pembuktian Kuantitatif Perbaikan Hardware & Inovasi Buffer <= 5s
%   Menghasilkan grafik bukti publikasi (output/figures/fig6_hardware_fixes_and_buffer.png):
%     1. Before vs After pada Patologi Virtual-Gyro + Rotasi Tangan Indoor (kasus nyata Infinix SMART 9):
%        Membuktikan hilangnya drift zig-zag ratusan meter berkat Gravity-Tilt Lock + 1D Heading Mag + Anti-Lockout ZUPT.
%     2. Near-Real-Time Sync Buffer (delay <= 5 detik): menyelaraskan video 20 FPS lokal dengan
%        IMU 100 Hz MATLAB Mobile yang terlambat 2.2 detik dari MathWorks Cloud.
%     3. Auto Time-Sync Video Kamera Bawaan (.mp4) + sensorlog_*.mat MATLAB Mobile pada jeda tombol +1.65 detik.

    thisDir     = fileparts(mfilename('fullpath'));
    projectRoot = fileparts(thisDir);
    addpath(projectRoot);
    startup_project(false);

    rng(2026);
    fprintf('=== BENCHMARK PERBAIKAN REAL-HARDWARE & INOVASI NEAR-REAL-TIME ===\n');

    % ---------------------------------------------------------------------
    % 1. Simulasi Patologi Nyata Infinix SMART 9 (60s: Diam -> Putar 3D di Tangan -> Diam)
    % ---------------------------------------------------------------------
    fs  = 100;
    dt  = 1.0 / fs;
    t   = (0:dt:60)';
    N   = numel(t);
    g0  = 9.80665;
    refLLA = [-7.9524, 112.6137, 460.0];

    % Orientasi fisik sebenarnya: diam 0-20s, putar ekstrem 3D di tangan 20-50s, letakkan kembali 50-60s
    rollTrue  = zeros(N, 1);
    pitchTrue = zeros(N, 1);
    yawTrue   = deg2rad(178.0) * ones(N, 1);
    activeRot = (t >= 20 & t <= 50);
    tau       = t(activeRot) - 20.0;
    win       = sin(pi * tau / 30.0).^2;
    rollTrue(activeRot)  = deg2rad(65.0) * sin(2*pi*0.22*tau) .* win;
    pitchTrue(activeRot) = deg2rad(48.0) * sin(2*pi*0.17*tau + 0.6) .* win;
    yawTrue(activeRot)   = deg2rad(178.0) + deg2rad(110.0) * sin(2*pi*0.11*tau) .* win;

    accMeas = zeros(N, 3);
    gyrVirt = zeros(N, 3);
    magDist = zeros(N, 3);
    mWorld0 = [4.0; 32.0; -26.0]; % Vektor magnetik bumi lokal [uT]

    R_prev = eul2rotm([yawTrue(1), pitchTrue(1), rollTrue(1)], 'ZYX');
    for k = 1:N
        R_k = eul2rotm([yawTrue(k), pitchTrue(k), rollTrue(k)], 'ZYX');
        dR  = R_prev' * R_k;
        ax  = rotm2axang(dR);
        wTrue = (ax(1:3) * ax(4)) / dt;
        R_prev = R_k;

        % Akselerometer fisik: gravitasi + getaran tangan kecil saat diangkat
        handJitter = [0, 0, 0];
        if activeRot(k)
            handJitter = 0.22 * sin(2*pi*1.8*t(k)) * [1, -0.7, 0.5];
        end
        accMeas(k, :) = (R_k' * ([0; 0; g0] + handJitter'))' + 0.025 * randn(1, 3);

        % Virtual Gyroscope entry-level: skala teredam/lag 38% pada rotasi cepat + noise Z tinggi
        gyrVirt(k, :) = [0.62 * wTrue(1), 0.58 * wTrue(2), 0.70 * wTrue(3)] + ...
                        [1e-4, 1e-4, 0.018] .* randn(1, 3);

        % Gangguan magnetik besi meja/laptop saat HP diangkat (+28 uT spike)
        deskAnomaly = [0; 0; 0];
        if activeRot(k)
            deskAnomaly = [18.0 * sin(0.5*t(k)); -14.0; 22.0 * cos(0.4*t(k))];
        end
        magDist(k, :) = (R_k' * mWorld0 + deskAnomaly)' + 0.4 * randn(1, 3);
    end

    % GPS indoor jitter sekitar titik diam [0, 0, 0] setiap 1 detik (tanpa Doppler velocity)
    tGps   = (1:1:60)';
    gpsENU = [2.2 * randn(numel(tGps), 2), 3.5 * randn(numel(tGps), 1)];
    gpsLLA = enu2lla(gpsENU, refLLA, 'ellipsoid');
    gpsHacc = 4.5 + 1.5 * rand(numel(tGps), 1);

    % Muat profil kalibrasi asli Infinix SMART 9 jika tersedia
    realCalFile = fullfile(projectRoot, 'calibration_data', 'imu_params_calibrated.mat');
    if isfile(realCalFile)
        cData = load(realCalFile);
        imuCal = cData.imuCalib;
    else
        imuCal = struct('AccelBias', [0,0,0], 'GyroBias', [0,0,0], ...
            'GyroWhiteNoiseDensity', [1.1e-5, 3.0e-6, 1.72e-3]);
    end
    imuCal.AccelBias = [0, 0, 0];
    imuCal.GyroBias  = [0, 0, 0];

    % (a) Simulasi Perilaku LAMA (Tanpa Gravity-Tilt Update, Tanpa FD-Velocity, GyroNoise kecil)
    ekfLegacy = OutdoorEKFFusion();
    ekfLegacy.EnableGravityTiltUpdate = false;
    ekfLegacy.IsVirtualGyro = false;
    ekfLegacy.GyroNoiseStd  = 0.004;

    % (b) Perilaku BARU (Gravity-Locked ES-EKF + Virtual-Gyro Auto-Guard + 1D Mag + Anti-Lockout ZUPT)
    ekfFixed = OutdoorEKFFusion(imuCal);

    gPtr = 1;
    for k = 1:N
        % Pada model lama, hanya update posisi GPS tanpa pseudo-velocity (mereplikasi sawtooth lama)
        ekfLegacy.predictIMU(accMeas(k, :), gyrVirt(k, :), dt, t(k), magDist(k, :));
        ekfFixed.predictIMU(accMeas(k, :), gyrVirt(k, :), dt, t(k), magDist(k, :));
        if gPtr <= numel(tGps) && abs(t(k) - tGps(gPtr)) < 0.5 * dt
            % Untuk legacy: panggil tanpa timestamp agar FD-velocity baru tidak aktif (murni perilaku lama)
            ekfLegacy.updateGPS(gpsLLA(gPtr, :), gpsHacc(gPtr), []);
            ekfFixed.updateGPS(gpsLLA(gPtr, :), gpsHacc(gPtr), tGps(gPtr));
            gPtr = gPtr + 1;
        end
    end

    maxDriftLegacy = max(vecnorm(ekfLegacy.HistoryPosENU(:, 1:2), 2, 2));
    maxDriftFixed  = max(vecnorm(ekfFixed.HistoryPosENU(:, 1:2), 2, 2));
    distLegacy     = ekfLegacy.TotalDistanceM;
    distFixed      = ekfFixed.TotalDistanceM;
    fprintf('[1] Patologi Virtual-Gyro: Drift Maks Lama = %.1f m (Jarak %.1f m) -> Baru = %.2f m (Jarak %.1f m)\n', ...
        maxDriftLegacy, distLegacy, maxDriftFixed, distFixed);

    % ---------------------------------------------------------------------
    % 2. Simulasi Near-Real-Time Sync Buffer (Video 20 FPS vs Cloud IMU Lag 2.2s, Cap <= 5.0s)
    % ---------------------------------------------------------------------
    buf = NearRealTimeSyncBuffer(2.5, 5.0);
    fpsSim = 20;
    tFrames = (0:(1/fpsSim):10.0)';
    cloudLagSec = 2.2;
    latencies = zeros(0, 1);
    imuCounts = zeros(0, 1);
    dummyImg  = zeros(64, 64, 'uint8');

    imuSentIdx = 0;
    tImuStream = (0:0.01:12.5)';
    accStream  = [zeros(numel(tImuStream), 2), g0 * ones(numel(tImuStream), 1)];
    gyrStream  = 0.1 * sin(2*pi*0.5*tImuStream) * [1, 0.5, 0.2];

    fPtr = 1;
    for tWall = 0:0.02:13.5
        while fPtr <= numel(tFrames) && tFrames(fPtr) <= tWall + 1e-9
            buf.pushVideoFrame(dummyImg, tFrames(fPtr));
            fPtr = fPtr + 1;
        end
        % Cloud IMU tiba terlambat 2.2 detik dalam paket burst tiap 0.25 detik
        if mod(round(tWall * 100), 25) == 0
            availImuTime = tWall - cloudLagSec;
            newMask = find(tImuStream <= availImuTime);
            if ~isempty(newMask) && newMask(end) > imuSentIdx
                rngIdx = (imuSentIdx + 1):newMask(end);
                buf.pushIMUBatch(tImuStream(rngIdx), accStream(rngIdx, :), gyrStream(rngIdx, :), []);
                imuSentIdx = newMask(end);
            end
        end
        while true
            [okPkt, pktOut] = buf.popReadyPacket(tWall, false);
            if ~okPkt, break; end
            latencies(end+1, 1) = pktOut.BufferLatencySec; %#ok<AGROW>
            imuCounts(end+1, 1) = size(pktOut.AccelSlice, 1); %#ok<AGROW>
        end
    end
    syncPct = 100.0 * buf.SyncedPacketCount / max(1, buf.EmittedFrameCount);
    fprintf('[2] Near-Real-Time Buffer: %d/%d frame keluar | Mean Delay = %.2f s (Max = %.2f s <= 5s) | Sync = %.1f%%\n', ...
        buf.EmittedFrameCount, numel(tFrames), mean(latencies), max(latencies), syncPct);

    % ---------------------------------------------------------------------
    % 3. Auto Time-Sync Video (.mp4) + MATLAB Mobile Sensorlog (Jeda Tombol +1.65s)
    % ---------------------------------------------------------------------
    gen = SyntheticEnvironmentGenerator(77);
    trueButtonLag = 1.65;
    dsSync = gen.generateTimeSyncExcitationDataset(90, 20, trueButtonLag);
    extEst = estimateCamIMUExtrinsics('identity_aligned', dsSync.Frames, dsSync.FrameTimestamps, ...
        dsSync.GyroReadings, dsSync.IMUTimestamps, dsSync.Intrinsics, 4.0);
    syncErrMS = abs(extEst.EstimatedTimeOffset - trueButtonLag) * 1000.0;
    fprintf('[3] Auto Video+Sensorlog Sync: True = +%.3f s -> Estimasi = +%.3f s (Error = %.1f ms, Corr = %.2f)\n', ...
        trueButtonLag, extEst.EstimatedTimeOffset, syncErrMS, extEst.CorrelationScore);

    % ---------------------------------------------------------------------
    % Plot Publikasi 3-Panel
    % ---------------------------------------------------------------------
    fig = figure('Visible', 'off', 'Position', [60, 60, 1420, 440], 'Color', 'w');
    if exist('theme', 'file') > 0, try theme(fig, 'light'); catch, end, end

    ax1 = subplot(1, 3, 1, 'Parent', fig);
    hold(ax1, 'on');
    plot(ax1, ekfLegacy.HistoryPosENU(:,1), ekfLegacy.HistoryPosENU(:,2), 'r-', 'LineWidth', 1.3, ...
        'DisplayName', sprintf('Sebelum Fix (Zig-Zag %.0f m)', maxDriftLegacy));
    scatter(ax1, gpsENU(:,1), gpsENU(:,2), 20, [0.2 0.65 0.2], 'filled', 'DisplayName', 'Raw GPS Indoor');
    plot(ax1, ekfFixed.HistoryPosENU(:,1), ekfFixed.HistoryPosENU(:,2), 'b-', 'LineWidth', 2.3, ...
        'DisplayName', sprintf('Sesudah Fix (Gravity-Locked %.2f m)', maxDriftFixed));
    hold(ax1, 'off'); grid(ax1, 'on'); axis(ax1, 'equal');
    xlabel(ax1, 'East [m]'); ylabel(ax1, 'North [m]');
    title(ax1, 'Fix Patologi Virtual-Gyro (Rotasi Tangan 3D)');
    legend(ax1, 'Location', 'best');

    ax2 = subplot(1, 3, 2, 'Parent', fig);
    yyaxis(ax2, 'left');
    plot(ax2, 1:numel(latencies), latencies, 'b-', 'LineWidth', 1.8);
    yline(ax2, 5.0, 'r--', 'Batas Near-Real-Time 5.0 s', 'LineWidth', 1.2);
    ylabel(ax2, 'Latensi Buffer [detik]'); ylim(ax2, [0, 5.6]);
    yyaxis(ax2, 'right');
    plot(ax2, 1:numel(imuCounts), imuCounts, 'Color', [0.15 0.65 0.3], 'LineWidth', 1.2);
    ylabel(ax2, 'Sampel IMU / Frame (100 Hz / 20 FPS)'); ylim(ax2, [0, 10]);
    grid(ax2, 'on'); xlabel(ax2, 'Indeks Frame Video (20 FPS)');
    title(ax2, sprintf('Near-Real-Time Sync Buffer (Sync %.0f%%)', syncPct));

    ax3 = subplot(1, 3, 3, 'Parent', fig);
    bar(ax3, [trueButtonLag, extEst.EstimatedTimeOffset], 0.5, 'FaceColor', [0.20, 0.48, 0.82]);
    set(ax3, 'XTickLabel', {'True (+1.650s)', sprintf('Auto (+%.3fs)', extEst.EstimatedTimeOffset)}, ...
        'XTickLabelRotation', 0);
    ylim(ax3, [0, max(2.0, trueButtonLag * 1.25)]);
    ylabel(ax3, 'Offset Waktu dt = t_{imu} - t_{cam} [detik]');
    grid(ax3, 'on');
    title(ax3, sprintf('Auto-Sync Video .mp4 + Sensorlog (Err %.1f ms)', syncErrMS));

    figPath = fullfile(projectRoot, 'output', 'figures', 'fig6_hardware_fixes_and_buffer.png');
    exportgraphics(fig, figPath, 'Resolution', 180);
    close(fig);
    fprintf('Grafik publikasi disimpan ke: %s\n', figPath);

    report = struct( ...
        'LegacyMaxDriftM', maxDriftLegacy, ...
        'FixedMaxDriftM', maxDriftFixed, ...
        'BufferMeanLatencySec', mean(latencies), ...
        'BufferMaxLatencySec', max(latencies), ...
        'BufferSyncPct', syncPct, ...
        'VideoSensorlogSyncErrMS', syncErrMS, ...
        'FigurePath', figPath);
end
