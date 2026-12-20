function demo_live_matlab_mobile(operationMode, numStepsOrDuration, extraArg1, extraArg2)
%DEMO_LIVE_MATLAB_MOBILE Skrip Utama Akuisisi & Pemetaan Live Berbasis MATLAB Mobile
%   Mendukung 5 Mode Operasi:
%     1. 'indoor_vslam'    : 100% Native MATLAB Mobile (camera + mobiledev) -> VSLAM -> .ply & A*
%     2. 'outdoor_ekf'     : 100% Native MATLAB Mobile (GPS + IMU + Kompas) -> Gravity-Locked 15-State ES-EKF
%     3. 'imu_calibration' : Kalibrasi Live IMU 60s (Allan Variance + Virtual-Gyro Detector)
%     4. 'hybrid_buffered' : Live Near-Real-Time 20-30 FPS (MATLAB Mobile IMU/GPS + Wi-Fi/USB Cam + Buffer <= 5s)
%     5. 'video_sensorlog' : 0 App Tambahan! Video Kamera Bawaan HP (.mp4) + sensorlog_*.mat MATLAB Mobile
%
%   Contoh pemanggilan di MATLAB Command Window:
%     demo_live_matlab_mobile('imu_calibration', 60);
%     demo_live_matlab_mobile('outdoor_ekf', 80);
%     demo_live_matlab_mobile('indoor_vslam', 25);
%     demo_live_matlab_mobile('hybrid_buffered', 150, 'http://192.168.43.1:8080', 2.5);
%     demo_live_matlab_mobile('video_sensorlog', {'D:\rekaman.mp4', 'D:\sensorlog_1.mat'});

    if nargin < 1 || isempty(operationMode)
        operationMode = 'indoor_vslam';
    end
    if nargin < 2 || isempty(numStepsOrDuration)
        numStepsOrDuration = 100;
    end
    if nargin < 3
        extraArg1 = [];
    end
    if nargin < 4
        extraArg2 = [];
    end

    thisDir     = fileparts(mfilename('fullpath'));
    projectRoot = fileparts(thisDir);
    addpath(projectRoot);
    startup_project(false);

    switch lower(char(operationMode))
        case 'imu_calibration'
            fprintf('=== KALIBRASI LIVE IMU DARI MATLAB MOBILE ===\n');
            fprintf('Letakkan HP Android diam di permukaan meja selama %d detik...\n', numStepsOrDuration);
            mgr = MobileStreamManager('matlab_mobile_native', struct('EnableMobileCamera', false));
            mgr.connect();
            cleanupMgr = onCleanup(@() mgr.disconnect()); %#ok<NASGU>
            [acc, gyr, fs] = mgr.recordStaticIMUFromMatlabMobile(numStepsOrDuration);
            mgr.disconnect();

            ext = estimateCamIMUExtrinsics('android_portrait_back');
            savePath = fullfile(projectRoot, 'calibration_data', 'imu_params_calibrated.mat');
            imuCalib = calibrateMobileIMU(acc, gyr, fs, ext.CameraToIMURigid, savePath);
            fprintf('Kalibrasi selesai! Bias Accel = [%.4f, %.4f, %.4f] m/s^2 | Disimpan ke: %s\n', ...
                imuCalib.AccelBias, savePath);

        case 'indoor_vslam'
            fprintf('=== LIVE INDOOR ROBUST VSLAM MENGGUNAKAN MATLAB MOBILE ===\n');
            mgr = MobileStreamManager('matlab_mobile_native', struct( ...
                'EnableMobileCamera', true, ...
                'TargetResolution', '640x480'));
            mgr.connect();
            cleanupMgr = onCleanup(@() mgr.disconnect()); %#ok<NASGU>
            fprintf('%s\n', mgr.StatusMessage);

            camArg = mgr.Intrinsics;
            camCalibFile = fullfile(projectRoot, 'calibration_data', 'mobile_camera_params.mat');
            if isfile(camCalibFile)
                cLoaded = load(camCalibFile);
                if isfield(cLoaded, 'cameraParams'), camArg = cLoaded.cameraParams; end
            end

            imuArg = [];
            imuCalibFile = fullfile(projectRoot, 'calibration_data', 'imu_params_calibrated.mat');
            if isfile(imuCalibFile)
                iLoaded = load(imuCalibFile);
                if isfield(iLoaded, 'imuParams'), imuArg = iLoaded.imuParams; end
            end

            recorder = SessionRecorder();
            recorder.startRecording(mgr.Intrinsics);

            % Pada mode Native MATLAB Mobile (~0.4 FPS snapshot, jeda 2.5s/frame),
            % gunakan Visual-Only monovslam agar tidak gagal pada pre-integrasi IMU panjang,
            % sambil tetap merekam IMU 100 Hz secara paralel ke file sesi .mat.
            vslam = RobustIndoorVSLAM(camArg, [], struct( ...
                'EnableDynamicFilter', false, ...
                'UseVisualInertial', false));

            fig = figure('Name', 'MATLAB Mobile - Live Robust VSLAM', 'Position', [80, 80, 1180, 500], 'Color', 'w');
            if exist('theme', 'file') > 0, try theme(fig, 'light'); catch, end, end
            axCam = subplot(1, 2, 1, 'Parent', fig);
            axMap = subplot(1, 2, 2, 'Parent', fig);

            fprintf('Tips: Pastikan layar HP TETAP MENYALA, arahkan ke area bertekstur, geser pelan 5-8 cm tiap frame!\n');
            consecutiveTimeouts = 0;
            for k = 1:numStepsOrDuration
                if ~ishandle(fig), break; end
                tFrameTic = tic;
                [pkt, ~] = mgr.readNextPacket();
                if isempty(pkt.Frame)
                    consecutiveTimeouts = consecutiveTimeouts + 1;
                    fprintf('  [Frame %2d/%2d] Dilewati (timeout kamera HP #%d/3)\n', ...
                        k, numStepsOrDuration, consecutiveTimeouts);
                    if consecutiveTimeouts >= 3
                        fprintf('  Berhenti aman setelah 3 timeout berturut-turut. Menyimpan hasil yang sudah masuk...\n');
                        break;
                    end
                    continue;
                end
                consecutiveTimeouts = 0;
                recorder.appendPacket(pkt);
                info = vslam.processPacket(pkt);

                pts   = vslam.getAllMapPoints();
                poses = vslam.getAllCameraPoses();
                fprintf('  [Frame %2d/%2d] %.2fs | Status: %-18s | KF: %2d | MapPts: %d\n', ...
                    k, numStepsOrDuration, toc(tFrameTic), info.Status, info.NumKeyFrames, size(pts, 1));

                imshow(info.OverlayRGB, 'Parent', axCam);
                title(axCam, sprintf('Frame %d/%d | %s | Geser HP pelan 5-8 cm', ...
                    k, numStepsOrDuration, info.Status));

                cla(axMap); hold(axMap, 'on');
                if ~isempty(pts)
                    scatter3(axMap, pts(:,1), pts(:,2), pts(:,3), 10, pts(:,3), 'filled');
                end
                if ~isempty(poses)
                    tr = vertcat(poses.Translation);
                    plot3(axMap, tr(:,1), tr(:,2), tr(:,3), 'r-o', 'LineWidth', 1.8, 'MarkerSize', 5);
                end
                hold(axMap, 'off'); grid(axMap, 'on'); axis(axMap, 'equal'); view(axMap, 35, 25);
                title(axMap, sprintf('3D Map (%d titik, %d keyframe)', size(pts, 1), info.NumKeyFrames));
                drawnow;
            end

            mgr.disconnect();
            vslam.finishProcessing();
            recorder.stopRecording();

            ts = char(datetime('now', 'Format', 'yyyyMMdd_HHmmss'));
            matPath = fullfile(projectRoot, 'data', 'sessions', ['matlab_mobile_vslam_', ts, '.mat']);
            recorder.saveSession(matPath);
            fprintf('Rekaman sesi MATLAB Mobile disimpan ke: %s\n', matPath);

            ptsFinal   = vslam.getAllMapPoints();
            posesFinal = vslam.getAllCameraPoses();
            fprintf('Ringkasan Live VSLAM: %d frame | %d keyframe | %d titik peta 3D | Status akhir: %s\n', ...
                vslam.FrameCount, numel(posesFinal), size(ptsFinal, 1), vslam.SystemStatus);
            if ishandle(fig)
                figOut = fullfile(projectRoot, 'output', 'figures', ['live_indoor_vslam_', ts, '.png']);
                try exportgraphics(fig, figOut, 'Resolution', 160); fprintf('Tangkapan layar VSLAM disimpan ke: %s\n', figOut); catch, end
            end
            if size(ptsFinal, 1) >= 20
                prefix = fullfile(projectRoot, 'output', 'pointclouds', ['matlab_mobile_scan_', ts]);
                cOut = PointCloudExporter.processAndExport(ptsFinal, posesFinal, vslam.FrameTimestamps, prefix, ...
                    struct('AutoMetricScale', true, 'AssumedCamHeightM', 1.30));
                fprintf('3D Point Cloud (.ply) diekspor ke: %s\n', cOut.PLYFilePath);
                navOut = OccupancyGridNavigator.buildMapAndPlanPath(cOut.CleanPoints, cOut.TrajectoryXYZ);
                fprintf('Peta 2D Occupancy & Rute A* (%.2f m) berhasil dibuat!\n', navOut.PathLengthM);
            else
                fprintf('Catatan: Titik 3D masih < 20 (inisialisasi belum cukup paralaks). Coba geser HP menyamping 5-8 cm ke objek bertekstur lalu ulangi.\n');
            end
            delete(vslam);

        case 'outdoor_ekf'
            fprintf('=== LIVE OUTDOOR 15-STATE ES-EKF MENGGUNAKAN MATLAB MOBILE ===\n');
            mgr = MobileStreamManager('matlab_mobile_native', struct('EnableMobileCamera', false));
            mgr.connect();
            cleanupMgr = onCleanup(@() mgr.disconnect()); %#ok<NASGU>
            fprintf('Terhubung! Menunggu buffer awal IMU cloud (~3-4 detik), lalu gerakkan HP...\n');

            ekf = OutdoorEKFFusion();
            imuCalibFile = fullfile(projectRoot, 'calibration_data', 'imu_params_calibrated.mat');
            if isfile(imuCalibFile)
                iLoaded = load(imuCalibFile);
                if isfield(iLoaded, 'imuCalib'), ekf.applyIMUCalibration(iLoaded.imuCalib); end
            end

            fig = figure('Name', 'MATLAB Mobile - Live Outdoor ES-EKF', 'Position', [80, 80, 1150, 480], 'Color', 'w');
            if exist('theme', 'file') > 0, try theme(fig, 'light'); catch, end, end
            axTraj = subplot(1, 2, 1, 'Parent', fig);
            axAtt  = subplot(1, 2, 2, 'Parent', fig);

            lastGpsTs = -Inf;
            prevImuTs = NaN;
            recorder  = SessionRecorder();
            recorder.startRecording(mgr.Intrinsics);

            for step = 1:numStepsOrDuration
                if ~ishandle(fig), break; end
                pause(0.25);
                [pkt, ~] = mgr.readNextPacket();
                recorder.appendPacket(pkt);

                nImu = size(pkt.AccelSlice, 1);
                for j = 1:nImu
                    if j == 1
                        if isfinite(prevImuTs)
                            dt = min(0.25, max(1e-3, pkt.IMUTimestamps(1) - prevImuTs));
                        else
                            dt = 0.01;
                        end
                    else
                        dt = min(0.25, max(1e-3, pkt.IMUTimestamps(j) - pkt.IMUTimestamps(j-1)));
                    end
                    prevImuTs = pkt.IMUTimestamps(j);
                    magArg = [];
                    if size(pkt.MagSlice, 1) >= 1
                        magArg = pkt.MagSlice(min(j, size(pkt.MagSlice, 1)), :);
                    end
                    ekf.predictIMU(pkt.AccelSlice(j, :), pkt.GyroSlice(j, :), dt, pkt.IMUTimestamps(j), magArg);
                end

                if ~isempty(pkt.LatestGPS) && pkt.LatestGPS.Timestamp > lastGpsTs
                    g = pkt.LatestGPS;
                    velG = [];
                    if isfield(g, 'VelocityENU'), velG = g.VelocityENU; end
                    ekf.updateGPS([g.Latitude, g.Longitude, g.Altitude], g.HorizAccuracy, g.Timestamp, velG);
                    lastGpsTs = g.Timestamp;
                end

                if ~isempty(ekf.HistoryPosENU)
                    cla(axTraj); hold(axTraj, 'on');
                    if ~isempty(ekf.HistoryRawGPSENU)
                        scatter(axTraj, ekf.HistoryRawGPSENU(:,1), ekf.HistoryRawGPSENU(:,2), 24, 'r', 'filled', 'DisplayName', 'Raw GPS MATLAB Mobile');
                    end
                    plot(axTraj, ekf.HistoryPosENU(:,1), ekf.HistoryPosENU(:,2), 'b-', 'LineWidth', 2.2, 'DisplayName', '15-State ES-EKF');
                    hold(axTraj, 'off'); grid(axTraj, 'on'); axis(axTraj, 'equal');
                    xlabel(axTraj, 'East [m]'); ylabel(axTraj, 'North [m]');
                    poseNow = ekf.getCurrentPose();
                    title(axTraj, sprintf('Jarak: %.1f m | Heading: %.1f deg | VirtGyro: %d', ...
                        poseNow.TotalDistanceM, poseNow.HeadingNorthDeg, ekf.IsVirtualGyro));
                    legend(axTraj, 'Location', 'best');

                    % Putuskan garis loncatan wrap +/-180 derajat dengan NaN agar grafik bersih tanpa garis vertikal palsu
                    eulPlot = ekf.HistoryEulerDeg;
                    for col = 1:3
                        jumps = find(abs(diff(eulPlot(:, col))) > 180.0);
                        eulPlot(jumps, col) = NaN;
                    end
                    plot(axAtt, ekf.HistoryTime, eulPlot, 'LineWidth', 1.3);
                    ylim(axAtt, [-190, 190]);
                    grid(axAtt, 'on'); xlabel(axAtt, 'Waktu [s]'); ylabel(axAtt, 'Derajat');
                    title(axAtt, 'Orientasi 3D (Yaw, Pitch, Roll)');
                    legend(axAtt, {'Yaw', 'Pitch', 'Roll'}, 'Location', 'best');
                    drawnow limitrate;
                end
            end
            recorder.stopRecording();
            ts = char(datetime('now', 'Format', 'yyyyMMdd_HHmmss'));
            if ~isempty(recorder.IMUTimestamps)
                recOut = fullfile(projectRoot, 'data', 'sessions', ['matlab_mobile_ekf_', ts, '.mat']);
                recorder.saveSession(recOut);
                fprintf('Rekaman sensor sesi EKF disimpan ke: %s\n', recOut);
            end
            if ishandle(fig) && ~isempty(ekf.HistoryPosENU)
                figOut = fullfile(projectRoot, 'output', 'figures', ['live_outdoor_ekf_', ts, '.png']);
                try exportgraphics(fig, figOut, 'Resolution', 160); fprintf('Grafik Live ES-EKF disimpan ke: %s\n', figOut); catch, end
            end
            mgr.disconnect();

        case 'hybrid_buffered'
            camSource = 'webcam';
            if ~isempty(extraArg1), camSource = char(extraArg1); end
            bufDelay  = 2.5;
            if ~isempty(extraArg2), bufDelay = min(5.0, max(0.0, double(extraArg2))); end
            fprintf('=== LIVE NEAR-REAL-TIME BUFFERED VSLAM (BUFFER %.1f DETIK <= 5s) ===\n', bufDelay);

            mgr = MobileStreamManager('hybrid_mobiledev_ipcam', struct( ...
                'BufferDelaySec', bufDelay, ...
                'MaxBufferDelaySec', 5.0));
            mgr.connect(camSource);
            cleanupMgr = onCleanup(@() mgr.disconnect()); %#ok<NASGU>
            fprintf('%s\n', mgr.StatusMessage);

            vslam = RobustIndoorVSLAM(mgr.Intrinsics, [], struct('EnableDynamicFilter', true, 'UseVisualInertial', false));
            fig = figure('Name', 'Near-Real-Time Buffered VSLAM (<= 5s Delay)', 'Position', [80, 80, 1180, 500], 'Color', 'w');
            if exist('theme', 'file') > 0, try theme(fig, 'light'); catch, end, end
            axCam = subplot(1, 2, 1, 'Parent', fig);
            axMap = subplot(1, 2, 2, 'Parent', fig);

            for k = 1:numStepsOrDuration
                if ~ishandle(fig), break; end
                [pkt, ~] = mgr.readNextPacket();
                if isempty(pkt.Frame), continue; end
                info = vslam.processPacket(pkt);
                latSec = 0.0;
                if isfield(pkt, 'BufferLatencySec'), latSec = pkt.BufferLatencySec; end

                imshow(info.OverlayRGB, 'Parent', axCam);
                title(axCam, sprintf('Frame %d/%d | %s | Delay Buffer: %.2f s', k, numStepsOrDuration, info.Status, latSec));

                pts = vslam.getAllMapPoints();
                poses = vslam.getAllCameraPoses();
                cla(axMap); hold(axMap, 'on');
                if ~isempty(pts), scatter3(axMap, pts(:,1), pts(:,2), pts(:,3), 10, pts(:,3), 'filled'); end
                if ~isempty(poses)
                    tr = vertcat(poses.Translation);
                    plot3(axMap, tr(:,1), tr(:,2), tr(:,3), 'r-', 'LineWidth', 1.8);
                end
                hold(axMap, 'off'); grid(axMap, 'on'); axis(axMap, 'equal'); view(axMap, 35, 25);
                title(axMap, sprintf('3D Map (%d titik, %d KF)', size(pts, 1), info.NumKeyFrames));
                drawnow limitrate;
            end
            vslam.finishProcessing();
            ptsFinal = vslam.getAllMapPoints();
            posesFinal = vslam.getAllCameraPoses();
            if size(ptsFinal, 1) >= 20
                ts = char(datetime('now', 'Format', 'yyyyMMdd_HHmmss'));
                prefix = fullfile(projectRoot, 'output', 'pointclouds', ['hybrid_buffered_scan_', ts]);
                cOut = PointCloudExporter.processAndExport(ptsFinal, posesFinal, vslam.FrameTimestamps, prefix, ...
                    struct('AutoMetricScale', true, 'AssumedCamHeightM', 1.30));
                fprintf('3D Point Cloud (.ply) diekspor ke: %s\n', cOut.PLYFilePath);
            end
            delete(vslam);

        case 'video_sensorlog'
            pairArg = numStepsOrDuration;
            if ~isempty(extraArg1) && (ischar(numStepsOrDuration) || isstring(numStepsOrDuration))
                pairArg = {char(numStepsOrDuration), extraArg1};
            end
            fprintf('=== VSLAM DARI VIDEO KAMERA BAWAAN HP (.mp4) + SENSORLOG MATLAB MOBILE ===\n');
            mgr = MobileStreamManager('video_plus_sensorlog');
            mgr.connect(pairArg);
            fprintf('%s\n', mgr.StatusMessage);

            vslam = RobustIndoorVSLAM(mgr.Intrinsics, [], struct('EnableDynamicFilter', true, 'UseVisualInertial', false));
            while true
                [pkt, more] = mgr.readNextPacket();
                if isnan(pkt.Timestamp), break; end
                vslam.processPacket(pkt);
                if ~more, break; end
            end
            vslam.finishProcessing();
            ptsFinal = vslam.getAllMapPoints();
            posesFinal = vslam.getAllCameraPoses();
            fprintf('Selesai! %d frame | %d keyframe | %d titik 3D.\n', ...
                vslam.FrameCount, numel(posesFinal), size(ptsFinal, 1));
            if size(ptsFinal, 1) >= 20
                ts = char(datetime('now', 'Format', 'yyyyMMdd_HHmmss'));
                prefix = fullfile(projectRoot, 'output', 'pointclouds', ['phone_video_vslam_', ts]);
                cOut = PointCloudExporter.processAndExport(ptsFinal, posesFinal, vslam.FrameTimestamps, prefix, ...
                    struct('AutoMetricScale', true, 'AssumedCamHeightM', 1.30));
                navOut = OccupancyGridNavigator.buildMapAndPlanPath(cOut.CleanPoints, cOut.TrajectoryXYZ);
                fprintf('PLY: %s | Rute A*: %.2f m\n', cOut.PLYFilePath, navOut.PathLengthM);
            end
            delete(vslam);

        otherwise
            error('Mode tidak dikenali: %s (gunakan indoor_vslam, outdoor_ekf, imu_calibration, hybrid_buffered, atau video_sensorlog)', operationMode);
    end
end
