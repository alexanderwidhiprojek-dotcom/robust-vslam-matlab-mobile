classdef RobustVSLAMApp < matlab.apps.AppBase
%ROBUSTVSLAMAPP Aplikasi GUI Dashboard Terpadu Robust VSLAM & Sensor Fusion
%   Mengintegrasikan Bidang Kerja 1 (Streaming Multi-Sensor Android, Recorder,
%   Kalibrasi Kamera & Allan Variance IMU, Outdoor 15-State Error-State EKF)
%   dan Bidang Kerja 2 (Robust Indoor VSLAM + Dynamic Object Masking, Ekspor
%   3D Point Cloud .ply/.pcd, dan Peta 2D Occupancy Grid + Path Planning A*).
%
%   Cara menjalankan di Command Window MATLAB:
%       startup_project;
%       app = RobustVSLAMApp;

    properties (Access = public)
        UIFigure                matlab.ui.Figure
        MainGrid                matlab.ui.container.GridLayout
        HeaderPanel             matlab.ui.container.Panel
        TitleLabel              matlab.ui.control.Label
        GlobalStatusLabel       matlab.ui.control.Label
        StatusLamp              matlab.ui.control.Lamp
        TabGroup                matlab.ui.container.TabGroup

        % Tab 1: Streaming & Recorder
        TabStream               matlab.ui.container.Tab
        SourceDropDown          matlab.ui.control.DropDown
        IPURLEdit               matlab.ui.control.EditField
        ReplayFileEdit          matlab.ui.control.EditField
        BufferDelayField        matlab.ui.control.NumericEditField
        ConnectBtn              matlab.ui.control.Button
        PreviewStepBtn          matlab.ui.control.Button
        RecordStartBtn          matlab.ui.control.Button
        RecordSaveBtn           matlab.ui.control.Button
        ExportEuRoCBtn          matlab.ui.control.Button
        AxStreamCam             matlab.ui.control.UIAxes
        AxStreamAcc             matlab.ui.control.UIAxes
        AxStreamGyr             matlab.ui.control.UIAxes

        % Tab 2: Kalibrasi Kamera & Allan Variance IMU
        TabCalib                matlab.ui.container.Tab
        CheckerFolderEdit       matlab.ui.control.EditField
        SquareSizeField         matlab.ui.control.NumericEditField
        RunCamCalibBtn          matlab.ui.control.Button
        ExtrinsicDropDown       matlab.ui.control.DropDown
        IMUCalibDurField        matlab.ui.control.NumericEditField
        RunIMUCalibBtn          matlab.ui.control.Button
        CalibSummaryArea        matlab.ui.control.TextArea
        AxAllanAcc              matlab.ui.control.UIAxes
        AxAllanGyr              matlab.ui.control.UIAxes

        % Tab 3: Indoor Robust VSLAM + Dynamic Masking
        TabVSLAM                matlab.ui.container.Tab
        DynFilterCheck          matlab.ui.control.CheckBox
        VIOCheck                matlab.ui.control.CheckBox
        RunVSLAMBtn             matlab.ui.control.Button
        StopVSLAMBtn            matlab.ui.control.Button
        VSLAMMetricsArea        matlab.ui.control.TextArea
        AxVSLAMOverlay          matlab.ui.control.UIAxes
        AxVSLAMMap3D            matlab.ui.control.UIAxes

        % Tab 4: Outdoor 15-State ES-EKF Fusion
        TabOutdoor              matlab.ui.container.Tab
        ZUPTCheck               matlab.ui.control.CheckBox
        RobustGPSCheck          matlab.ui.control.CheckBox
        MagCheck                matlab.ui.control.CheckBox
        RunOutdoorBtn           matlab.ui.control.Button
        OutdoorMetricsArea      matlab.ui.control.TextArea
        AxOutdoorTraj           matlab.ui.control.UIAxes
        AxOutdoorAttitude       matlab.ui.control.UIAxes

        % Tab 5: 3D Point Cloud & 2D Occupancy A* Navigation
        TabMapNav               matlab.ui.container.Tab
        RobotRadiusField        matlab.ui.control.NumericEditField
        GridResField            matlab.ui.control.NumericEditField
        ExportCloudBtn          matlab.ui.control.Button
        PoseGraphCrowdBtn       matlab.ui.control.Button
        PlanPathBtn             matlab.ui.control.Button
        NavMetricsArea          matlab.ui.control.TextArea
        AxPointCloud3D          matlab.ui.control.UIAxes
        AxOccupancy2D           matlab.ui.control.UIAxes
    end

    properties (Access = private)
        ProjectRoot char
        StreamMgr               % MobileStreamManager
        Recorder                % SessionRecorder
        CameraCalibResult = []
        IMUCalibResult = []
        VSLAMEngine = []        % RobustIndoorVSLAM
        OutdoorEKF = []         % OutdoorEKFFusion
        LastIndoorEval = []
        LastCloudExport = []
        LastNavResult = []
        IsVSLAMRunning logical = false
    end

    methods (Access = public)
        function app = RobustVSLAMApp(headlessTestMode)
            if nargin < 1
                headlessTestMode = false;
            end

            % Pastikan path proyek aktif
            thisDir = fileparts(mfilename('fullpath'));
            app.ProjectRoot = fileparts(thisDir);
            if exist('startup_project', 'file') == 0
                addpath(app.ProjectRoot);
            end
            startup_project(false);

            app.StreamMgr  = MobileStreamManager('matlab_mobile_native');
            app.Recorder   = SessionRecorder();
            app.OutdoorEKF = OutdoorEKFFusion();

            app.createComponents(headlessTestMode);
            registerApp(app, app.UIFigure);

            if nargout == 0
                clear app
            end
        end

        function delete(app)
            app.IsVSLAMRunning = false;
            if ~isempty(app.StreamMgr) && isvalid(app.StreamMgr)
                app.StreamMgr.disconnect();
            end
            if ~isempty(app.VSLAMEngine) && isvalid(app.VSLAMEngine)
                delete(app.VSLAMEngine);
            end
            if ~isempty(app.UIFigure) && isvalid(app.UIFigure)
                delete(app.UIFigure);
            end
        end
    end

    methods (Access = private)
        function setStatus(app, msg, colorRGB)
            app.GlobalStatusLabel.Text = msg;
            if nargin >= 3
                app.StatusLamp.Color = colorRGB;
            end
            drawnow limitrate;
        end

        % ================= TAB 1 CALLBACKS =================
        function onConnectPushed(app, ~, ~)
            sel = app.SourceDropDown.Value;
            try
                app.setStatus('Menghubungkan ke sumber sensor MATLAB Mobile...', [0.95, 0.70, 0.15]);
                switch sel
                    case '1. MATLAB Mobile (100% Native mobiledev)'
                        app.StreamMgr.SourceMode = 'matlab_mobile_native';
                        app.StreamMgr.EnableMobileCamera = true;
                        app.StreamMgr.connect();
                    case '2. MATLAB Mobile Sensorlog (.mat MATLAB Drive)'
                        app.StreamMgr.SourceMode = 'matlab_mobile_sensorlog';
                        app.StreamMgr.connect(app.ReplayFileEdit.Value);
                    case '3. Hybrid: MATLAB Mobile + Webcam/IPCam'
                        app.StreamMgr.SourceMode = 'hybrid_mobiledev_ipcam';
                        app.StreamMgr.BufferDelaySec = app.BufferDelayField.Value;
                        app.StreamMgr.MaxBufferDelaySec = 5.0;
                        app.StreamMgr.connect(app.IPURLEdit.Value);
                    case '4. Replay Rekaman Sesi (.mat)'
                        app.StreamMgr.SourceMode = 'replay_session';
                        app.StreamMgr.connect(app.ReplayFileEdit.Value);
                    case '5. Synthetic 3D Demo (Tanpa HP)'
                        app.StreamMgr.SourceMode = 'synthetic_demo';
                        app.StreamMgr.SyntheticScenario = 'indoor';
                        app.StreamMgr.connect();
                    case '6. Video Kamera HP (.mp4) + Sensorlog (.mat)'
                        app.StreamMgr.SourceMode = 'video_plus_sensorlog';
                        app.StreamMgr.connect(app.ReplayFileEdit.Value);
                end
                app.setStatus(app.StreamMgr.StatusMessage, [0.18, 0.80, 0.44]);
                app.onPreviewFramesPushed();
            catch ME
                app.setStatus(['Gagal Koneksi: ', ME.message], [0.90, 0.25, 0.25]);
            end
        end

        function onPreviewFramesPushed(app, ~, ~)
            if ~app.StreamMgr.IsConnected
                app.onConnectPushed();
            end
            tHist = [];
            accHist = zeros(0, 3);
            gyrHist = zeros(0, 3);

            for k = 1:min(10, 15)
                [pkt, hasMore] = app.StreamMgr.readNextPacket();
                if isnan(pkt.Timestamp), break; end
                if app.Recorder.IsRecording
                    app.Recorder.appendPacket(pkt);
                end
                if ~isempty(pkt.Frame)
                    imshow(pkt.Frame, 'Parent', app.AxStreamCam);
                    title(app.AxStreamCam, sprintf('Live Frame #%d (t = %.2f s)', app.StreamMgr.FrameCount, pkt.Timestamp));
                end
                if ~isempty(pkt.IMUTimestamps)
                    tHist   = [tHist; pkt.IMUTimestamps(:)]; %#ok<AGROW>
                    accHist = [accHist; pkt.AccelSlice]; %#ok<AGROW>
                    gyrHist = [gyrHist; pkt.GyroSlice]; %#ok<AGROW>
                end
                if ~hasMore, break; end
            end

            if ~isempty(tHist)
                plot(app.AxStreamAcc, tHist, accHist, 'LineWidth', 1.2);
                title(app.AxStreamAcc, 'Accelerometer [m/s^2]');
                legend(app.AxStreamAcc, {'Ax', 'Ay', 'Az'}, 'Location', 'best');
                grid(app.AxStreamAcc, 'on');

                plot(app.AxStreamGyr, tHist, gyrHist, 'LineWidth', 1.2);
                title(app.AxStreamGyr, 'Gyroscope [rad/s]');
                legend(app.AxStreamGyr, {'Wx', 'Wy', 'Wz'}, 'Location', 'best');
                grid(app.AxStreamGyr, 'on');
            end
            drawnow;
        end

        function onRecordStartPushed(app, ~, ~)
            app.Recorder.startRecording(app.StreamMgr.Intrinsics);
            app.setStatus('Perekaman sesi aktif! Jalankan Preview atau VSLAM untuk merekam paket.', [0.95, 0.55, 0.15]);
        end

        function onRecordSavePushed(app, ~, ~)
            app.Recorder.stopRecording();
            tsStr = char(datetime('now', 'Format', 'yyyyMMdd_HHmmss'));
            outMat = fullfile(app.ProjectRoot, 'data', 'sessions', ['session_', tsStr, '.mat']);
            app.Recorder.saveSession(outMat);
            app.ReplayFileEdit.Value = outMat;
            app.setStatus(['Sesi disimpan ke: ', outMat], [0.18, 0.80, 0.44]);
        end

        function onExportEuRoCPushed(app, ~, ~)
            tsStr = char(datetime('now', 'Format', 'yyyyMMdd_HHmmss'));
            outDir = fullfile(app.ProjectRoot, 'output', ['EuRoC_', tsStr]);
            if isempty(app.Recorder.Frames)
                gen = SyntheticEnvironmentGenerator(42);
                ds  = gen.generateIndoorDataset(30, 15, true);
                info = app.Recorder.exportToEuRoCFolder(outDir, ds);
            else
                info = app.Recorder.exportToEuRoCFolder(outDir);
            end
            app.setStatus(sprintf('Dataset EuRoC (%d frame, %d sampel IMU ns) diekspor ke: %s', ...
                info.NumFrames, info.NumIMUSamples, info.RootFolder), [0.18, 0.80, 0.44]);
        end

        % ================= TAB 2 CALLBACKS =================
        function onRunCamCalibPushed(app, ~, ~)
            folder = strtrim(app.CheckerFolderEdit.Value);
            try
                app.setStatus('Menjalankan kalibrasi kamera...', [0.95, 0.70, 0.15]);
                savePath = fullfile(app.ProjectRoot, 'calibration_data', 'mobile_camera_params.mat');
                opts = struct('MaxReprojErrorPx', 0.85, 'SaveFilePath', savePath);
                res = calibrateMobileCamera(folder, app.SquareSizeField.Value, opts);
                app.CameraCalibResult = res;
                app.StreamMgr.setIntrinsics(res.Intrinsics);
                app.CalibSummaryArea.Value = {
                    sprintf('=== KALIBRASI KAMERA BERHASIL ===');
                    sprintf('Foto Diterima / Ditolak : %d / %d', res.NumImagesAccepted, res.NumImagesRejected);
                    sprintf('Mean Reprojection Error : %.4f px', res.MeanReprojErrorPx);
                    sprintf('Focal Length [fx, fy]   : [%.2f, %.2f] px', res.Intrinsics.FocalLength(1), res.Intrinsics.FocalLength(2));
                    sprintf('Principal Point [cx,cy] : [%.2f, %.2f] px', res.Intrinsics.PrincipalPoint(1), res.Intrinsics.PrincipalPoint(2));
                    sprintf('Disimpan ke             : %s', savePath)
                };
                app.setStatus('Kalibrasi kamera selesai dan aktif.', [0.18, 0.80, 0.44]);
            catch ME
                app.setStatus(['Kalibrasi Kamera Gagal: ', ME.message], [0.90, 0.25, 0.25]);
            end
        end

        function onRunIMUCalibPushed(app, ~, ~)
            try
                app.setStatus('Menganalisis Allan Variance & kompensasi gravitasi 3D IMU...', [0.95, 0.70, 0.15]);
                dur = app.IMUCalibDurField.Value;
                ext = estimateCamIMUExtrinsics(app.ExtrinsicDropDown.Value);
                sel = app.SourceDropDown.Value;

                if startsWith(sel, '1. MATLAB Mobile')
                    app.setStatus(sprintf('Merekam IMU statis live dari MATLAB Mobile selama %d detik...', round(dur)), [0.95, 0.70, 0.15]);
                    [accRaw, gyrRaw, fsRaw] = app.StreamMgr.recordStaticIMUFromMatlabMobile(dur);
                elseif startsWith(sel, '2. MATLAB Mobile Sensorlog')
                    if ~isfile(app.ReplayFileEdit.Value)
                        error('RobustVSLAMApp:MissingFile', 'File sensorlog_*.mat belum diisi di Tab 1!');
                    end
                    dsLog  = MobileStreamManager.parseMatlabMobileSensorlog(app.ReplayFileEdit.Value);
                    accRaw = dsLog.AccelReadings;
                    gyrRaw = dsLog.GyroReadings;
                    fsRaw  = dsLog.IMUSampleRate;
                elseif startsWith(sel, '5. Synthetic 3D Demo')
                    gen = SyntheticEnvironmentGenerator(77);
                    staticLog = gen.generateStaticIMUCalibrationLog(dur, 100);
                    accRaw = staticLog.AccelReadings;
                    gyrRaw = staticLog.GyroReadings;
                    fsRaw  = staticLog.SampleRate;
                else
                    error('RobustVSLAMApp:InvalidCalibSource', ...
                        'Pilih Mode 1 (MATLAB Mobile), Mode 2 (Sensorlog), atau Mode 5 (Synthetic Demo) di Tab 1 untuk kalibrasi IMU.');
                end

                savePath = fullfile(app.ProjectRoot, 'calibration_data', 'imu_params_allan.mat');
                imuCalib = calibrateMobileIMU(accRaw, gyrRaw, ...
                    fsRaw, ext.CameraToIMURigid, savePath);
                app.IMUCalibResult = imuCalib;
                app.OutdoorEKF.applyIMUCalibration(imuCalib);

                % Plot Log-Log Allan Deviation
                loglog(app.AxAllanAcc, imuCalib.AllanTauAccel, imuCalib.AllanDevAccel, '-o', 'LineWidth', 1.4, 'MarkerSize', 4);
                title(app.AxAllanAcc, 'Accelerometer Allan Deviation \sigma(\tau)');
                xlabel(app.AxAllanAcc, 'Cluster Time \tau [s]');
                ylabel(app.AxAllanAcc, '\sigma_a(\tau) [m/s^2]');
                legend(app.AxAllanAcc, {'X', 'Y', 'Z'}, 'Location', 'best');
                grid(app.AxAllanAcc, 'on');

                loglog(app.AxAllanGyr, imuCalib.AllanTauGyro, imuCalib.AllanDevGyro, '-s', 'LineWidth', 1.4, 'MarkerSize', 4);
                title(app.AxAllanGyr, 'Gyroscope Allan Deviation \sigma(\tau)');
                xlabel(app.AxAllanGyr, 'Cluster Time \tau [s]');
                ylabel(app.AxAllanGyr, '\sigma_\omega(\tau) [rad/s]');
                legend(app.AxAllanGyr, {'X', 'Y', 'Z'}, 'Location', 'best');
                grid(app.AxAllanGyr, 'on');

                app.CalibSummaryArea.Value = {
                    '=== HASIL KALIBRASI IMU (ALLAN VARIANCE + 3D GRAVITY REMOVAL) ===';
                    sprintf('Preset Ekstrinsik       : %s', ext.Preset);
                    sprintf('Estimasi Miring Meja    : Roll = %.2f deg, Pitch = %.2f deg', ...
                        imuCalib.EstimatedTiltDeg(1), imuCalib.EstimatedTiltDeg(2));
                    sprintf('Bias Accel (tanpa g!)   : [%.4f, %.4f, %.4f] m/s^2', imuCalib.AccelBias);
                    sprintf('Bias Gyro               : [%.5f, %.5f, %.5f] rad/s', imuCalib.GyroBias);
                    sprintf('Accel White Noise (1s)  : [%.4f, %.4f, %.4f] m/s^2/sqrt(Hz)', imuCalib.AccelWhiteNoiseDensity);
                    sprintf('Gyro White Noise (1s)   : [%.5f, %.5f, %.5f] rad/s/sqrt(Hz)', imuCalib.GyroWhiteNoiseDensity);
                    sprintf('Bias Instability Gyro   : [%.6f, %.6f, %.6f] rad/s', imuCalib.GyroBiasInstability);
                    sprintf('Disimpan ke             : %s', savePath)
                };
                app.setStatus('Kalibrasi IMU Allan Variance berhasil.', [0.18, 0.80, 0.44]);
            catch ME
                app.setStatus(['Kalibrasi IMU Gagal: ', ME.message], [0.90, 0.25, 0.25]);
            end
        end

        % ================= TAB 3 CALLBACKS =================
        function onRunVSLAMPushed(app, ~, ~)
            app.IsVSLAMRunning = true;
            try
                app.setStatus('Menjalankan Robust Indoor VSLAM...', [0.95, 0.70, 0.15]);
                isLiveAndroid = startsWith(app.SourceDropDown.Value, '1. MATLAB Mobile') || ...
                                startsWith(app.SourceDropDown.Value, '3. Hybrid');
                isReplayFile  = startsWith(app.SourceDropDown.Value, '4. Replay') && isfile(app.ReplayFileEdit.Value);

                if isLiveAndroid || isReplayFile
                    if ~app.StreamMgr.IsConnected
                        app.onConnectPushed();
                    end
                    intr = app.StreamMgr.Intrinsics;
                    ds   = [];
                else
                    gen  = SyntheticEnvironmentGenerator(42);
                    ds   = gen.generateIndoorDataset(140, 20, true);
                    intr = ds.Intrinsics;
                    app.StreamMgr.SourceMode = 'replay_session';
                    app.StreamMgr.connect(ds);
                end

                imuP = [];
                if ~isempty(app.IMUCalibResult)
                    imuP = app.IMUCalibResult.FactorIMUParams;
                end

                opts = struct( ...
                    'EnableDynamicFilter', app.DynFilterCheck.Value, ...
                    'UseVisualInertial', app.VIOCheck.Value && ~isempty(imuP));

                if ~isempty(app.VSLAMEngine) && isvalid(app.VSLAMEngine)
                    delete(app.VSLAMEngine);
                end
                app.VSLAMEngine = RobustIndoorVSLAM(intr, imuP, opts);

                maxSteps = 500;
                stepIdx  = 0;
                while app.IsVSLAMRunning && stepIdx < maxSteps
                    [pkt, hasMore] = app.StreamMgr.readNextPacket();
                    if isnan(pkt.Timestamp) || isempty(pkt.Frame)
                        break;
                    end
                    stepIdx = stepIdx + 1;
                    info = app.VSLAMEngine.processPacket(pkt);

                    if mod(stepIdx, 3) == 0 || ~hasMore
                        imshow(info.OverlayRGB, 'Parent', app.AxVSLAMOverlay);
                        title(app.AxVSLAMOverlay, sprintf('Frame #%d | Statis: %d (Hijau) | Ditolak Dinamis: %d (Merah)', ...
                            info.FrameIndex, info.NumStaticFeatures, info.NumRejectedFeatures));

                        pts3D = app.VSLAMEngine.getAllMapPoints();
                        poses3D = app.VSLAMEngine.getAllCameraPoses();
                        cla(app.AxVSLAMMap3D);
                        hold(app.AxVSLAMMap3D, 'on');
                        if ~isempty(pts3D)
                            scatter3(app.AxVSLAMMap3D, pts3D(:,1), pts3D(:,2), pts3D(:,3), 8, pts3D(:,3), 'filled');
                        end
                        if ~isempty(poses3D)
                            tr = vertcat(poses3D.Translation);
                            plot3(app.AxVSLAMMap3D, tr(:,1), tr(:,2), tr(:,3), 'r-o', 'LineWidth', 2, 'MarkerSize', 4);
                        end
                        hold(app.AxVSLAMMap3D, 'off');
                        grid(app.AxVSLAMMap3D, 'on');
                        axis(app.AxVSLAMMap3D, 'equal');
                        view(app.AxVSLAMMap3D, 35, 25);
                        title(app.AxVSLAMMap3D, sprintf('3D Map (%d Landmark, %d Keyframe)', size(pts3D,1), info.NumKeyFrames));
                        drawnow limitrate;
                    end

                    if ~hasMore
                        break;
                    end
                end

                app.VSLAMEngine.finishProcessing();
                if ~isempty(ds)
                    ev = app.VSLAMEngine.evaluateAgainstGroundTruth(ds);
                    app.LastIndoorEval = ev;
                    app.VSLAMMetricsArea.Value = {
                        '=== HASIL ROBUST INDOOR VSLAM ===';
                        sprintf('Status Akhir             : %s', app.VSLAMEngine.SystemStatus);
                        sprintf('Dynamic Object Masking   : %s', string(app.DynFilterCheck.Value));
                        sprintf('Total Keyframe / Titik   : %d / %d', ev.NumKeyFrames, ev.NumMapPoints);
                        sprintf('Fitur Dinamis Ditolak    : %d titik', ev.TotalRejectedDynamicFeatures);
                        sprintf('Kecepatan Rata-rata      : %.1f FPS', ev.MeanFPS);
                        sprintf('ATE RMSE (Sim3 vs GT)    : %.4f meter', ev.ATE_RMSE_m);
                        sprintf('ATE Max Error            : %.4f meter', ev.ATE_Max_m)
                    };
                else
                    pts3D = app.VSLAMEngine.getAllMapPoints();
                    app.VSLAMMetricsArea.Value = {
                        '=== HASIL LIVE INDOOR VSLAM ===';
                        sprintf('Frame Diproses           : %d', app.VSLAMEngine.FrameCount);
                        sprintf('Total Keyframe / Titik   : %d / %d', app.VSLAMEngine.KeyFrameCount, size(pts3D, 1));
                        sprintf('Fitur Dinamis Ditolak    : %d titik', sum(app.VSLAMEngine.RejectedFeatureCounts))
                    };
                end
                app.IsVSLAMRunning = false;
                app.setStatus('Indoor VSLAM selesai! Lanjutkan ke Tab 5 untuk ekspor .ply & Peta Navigasi 2D.', [0.18, 0.80, 0.44]);
            catch ME
                app.IsVSLAMRunning = false;
                app.setStatus(['Error VSLAM: ', ME.message], [0.90, 0.25, 0.25]);
            end
        end

        function onStopVSLAMPushed(app, ~, ~)
            app.IsVSLAMRunning = false;
            app.setStatus('VSLAM dihentikan oleh pengguna.', [0.95, 0.55, 0.15]);
        end

        % ================= TAB 4 CALLBACKS =================
        function onRunOutdoorPushed(app, ~, ~)
            try
                app.setStatus('Menjalankan 15-State Error-State EKF Outdoor (GPS + IMU + Mag + ZUPT)...', [0.95, 0.70, 0.15]);
                if startsWith(app.SourceDropDown.Value, '2. MATLAB Mobile Sensorlog') && isfile(app.ReplayFileEdit.Value)
                    ds = MobileStreamManager.parseMatlabMobileSensorlog(app.ReplayFileEdit.Value);
                else
                    gen = SyntheticEnvironmentGenerator(42);
                    ds  = gen.generateOutdoorDataset(100, 100, 1);
                end

                app.OutdoorEKF.EnableZUPT            = app.ZUPTCheck.Value;
                app.OutdoorEKF.EnableRobustGPSGating = app.RobustGPSCheck.Value;
                app.OutdoorEKF.EnableMagUpdate       = app.MagCheck.Value;

                res = app.OutdoorEKF.runBatchDataset(ds);

                cla(app.AxOutdoorTraj);
                hold(app.AxOutdoorTraj, 'on');
                if res.HasGroundTruth
                    plot(app.AxOutdoorTraj, res.GroundTruthENU(:,1), res.GroundTruthENU(:,2), 'k-', 'LineWidth', 2.2, 'DisplayName', 'Ground Truth');
                end
                scatter(app.AxOutdoorTraj, res.RawGPSENU(:,1), res.RawGPSENU(:,2), 20, [0.85, 0.35, 0.20], 'filled', 'MarkerFaceAlpha', 0.55, 'DisplayName', 'Raw GPS MATLAB Mobile');
                plot(app.AxOutdoorTraj, res.HazemBaselineENU(:,1), res.HazemBaselineENU(:,2), 'm--', 'LineWidth', 1.4, 'DisplayName', 'Baseline Repo Hazem (Polyfit)');
                plot(app.AxOutdoorTraj, res.FusedPosENU(:,1), res.FusedPosENU(:,2), 'b-', 'LineWidth', 2.2, 'DisplayName', '15-State ES-EKF Kita');
                hold(app.AxOutdoorTraj, 'off');
                axis(app.AxOutdoorTraj, 'equal');
                grid(app.AxOutdoorTraj, 'on');
                xlabel(app.AxOutdoorTraj, 'East [m]');
                ylabel(app.AxOutdoorTraj, 'North [m]');
                title(app.AxOutdoorTraj, 'Trajektori Outdoor ENU (MATLAB Mobile GPS + IMU + Mag)');
                legend(app.AxOutdoorTraj, 'Location', 'best');

                cla(app.AxOutdoorAttitude);
                plot(app.AxOutdoorAttitude, res.Timestamps, res.FusedEulerDeg, 'LineWidth', 1.3);
                grid(app.AxOutdoorAttitude, 'on');
                xlabel(app.AxOutdoorAttitude, 'Waktu [s]');
                ylabel(app.AxOutdoorAttitude, 'Sudut Orientasi [deg]');
                title(app.AxOutdoorAttitude, 'Estimasi Orientasi 3D (Yaw, Pitch, Roll) dari ES-EKF');
                legend(app.AxOutdoorAttitude, {'Yaw (ENU)', 'Pitch', 'Roll'}, 'Location', 'best');

                if res.HasGroundTruth
                    improvementPct = 100 * (1 - res.RMSE_EKF_2D_m / max(1e-6, res.RMSE_Hazem_2D_m));
                    app.OutdoorMetricsArea.Value = {
                        '=== PERBANDINGAN AKURASI OUTDOOR POSE ESTIMATION ===';
                        sprintf('RMSE Raw GPS 2D          : %.2f meter', res.RMSE_RawGPS_2D_m);
                        sprintf('RMSE Metode Hazem Polyfit: %.2f meter', res.RMSE_Hazem_2D_m);
                        sprintf('RMSE 15-State ES-EKF Kita: %.2f meter (3D: %.2f m)', res.RMSE_EKF_2D_m, res.RMSE_EKF_3D_m);
                        sprintf('Peningkatan Akurasi      : +%.1f%% lebih akurat vs Hazem!', improvementPct);
                        sprintf('Total Jarak Tempuh       : %.1f meter', res.TotalDistance_m);
                        sprintf('Sampel ZUPT Terdeteksi   : %d sampel diam', sum(res.ZUPTFlags))
                    };
                else
                    app.OutdoorMetricsArea.Value = {
                        '=== HASIL OUTDOOR ES-EKF (SENSORLOG MATLAB MOBILE) ===';
                        sprintf('Total Sampel IMU / GPS   : %d / %d', numel(res.Timestamps), size(res.RawGPSENU, 1));
                        sprintf('Total Jarak Tempuh       : %.1f meter', res.TotalDistance_m);
                        sprintf('Sampel ZUPT Terdeteksi   : %d sampel diam', sum(res.ZUPTFlags))
                    };
                end
                app.setStatus('Outdoor 15-State ES-EKF selesai diproses.', [0.18, 0.80, 0.44]);
            catch ME
                app.setStatus(['Error Outdoor EKF: ', ME.message], [0.90, 0.25, 0.25]);
            end
        end

        % ================= TAB 5 CALLBACKS =================
        function onExportCloudPushed(app, ~, ~)
            try
                app.setStatus('Membersihkan outlier & mengekspor 3D Point Cloud (.ply / .pcd)...', [0.95, 0.70, 0.15]);
                if ~isempty(app.LastIndoorEval) && app.LastIndoorEval.Initialized && size(app.LastIndoorEval.AlignedMapPoints, 1) >= 20
                    rawPts = app.LastIndoorEval.AlignedMapPoints;
                    poses  = app.LastIndoorEval.AlignedCameraPoses;
                    tVec   = app.VSLAMEngine.FrameTimestamps;
                    autoScale = false;
                elseif ~isempty(app.VSLAMEngine) && size(app.VSLAMEngine.getAllMapPoints(), 1) >= 20
                    rawPts = app.VSLAMEngine.getAllMapPoints();
                    [poses, ~] = app.VSLAMEngine.getAllCameraPoses();
                    tVec   = app.VSLAMEngine.FrameTimestamps;
                    autoScale = ~app.VSLAMEngine.VIOActive;
                else
                    app.NavMetricsArea.Value = {
                        'BELUM ADA PETA VSLAM YANG TERSEDIA.';
                        'Jalankan pemetaan di Tab 3 (Indoor Robust VSLAM) terlebih dahulu';
                        'sebelum mengekspor 3D Point Cloud (tidak ada fallback ke Ground Truth).'
                    };
                    app.setStatus('Jalankan VSLAM di Tab 3 terlebih dahulu sebelum ekspor Point Cloud.', [0.95, 0.55, 0.15]);
                    return;
                end

                prefix = fullfile(app.ProjectRoot, 'output', 'pointclouds', 'indoor_vslam_map');
                opts   = struct('AutoMetricScale', autoScale, 'AssumedCamHeightM', 1.30);
                cloudOut = PointCloudExporter.processAndExport(rawPts, poses, tVec, prefix, opts);
                app.LastCloudExport = cloudOut;

                cla(app.AxPointCloud3D);
                scatter3(app.AxPointCloud3D, cloudOut.CleanPoints(:,1), cloudOut.CleanPoints(:,2), cloudOut.CleanPoints(:,3), ...
                    10, double(cloudOut.PointCloud.Color)/255.0, 'filled');
                hold(app.AxPointCloud3D, 'on');
                if ~isempty(cloudOut.TrajectoryXYZ)
                    plot3(app.AxPointCloud3D, cloudOut.TrajectoryXYZ(:,1), cloudOut.TrajectoryXYZ(:,2), cloudOut.TrajectoryXYZ(:,3), ...
                        'r-', 'LineWidth', 2.2);
                end
                hold(app.AxPointCloud3D, 'off');
                axis(app.AxPointCloud3D, 'equal');
                grid(app.AxPointCloud3D, 'on');
                view(app.AxPointCloud3D, 38, 28);
                title(app.AxPointCloud3D, sprintf('Cleaned 3D Point Cloud (%d titik, %d outlier dibuang)', ...
                    cloudOut.NumCleanPoints, cloudOut.NumOutliersRemoved));

                app.NavMetricsArea.Value = {
                    '=== EKSPOR 3D POINT CLOUD BERHASIL ===';
                    sprintf('Titik Mentah / Bersih : %d / %d (-%d outlier)', ...
                        cloudOut.NumRawPoints, cloudOut.NumCleanPoints, cloudOut.NumOutliersRemoved);
                    sprintf('File PLY              : %s', cloudOut.PLYFilePath);
                    sprintf('File PCD              : %s', cloudOut.PCDFilePath);
                    sprintf('Trajektori TUM        : %s', cloudOut.TUMFilePath)
                };
                app.setStatus('Point Cloud .ply & .pcd berhasil diekspor!', [0.18, 0.80, 0.44]);
            catch ME
                app.setStatus(['Gagal Ekspor Point Cloud: ', ME.message], [0.90, 0.25, 0.25]);
            end
        end

        function onPoseGraphCrowdPushed(app, ~, ~)
            try
                if isempty(app.VSLAMEngine) || size(app.VSLAMEngine.getAllMapPoints(), 1) < 20
                    app.NavMetricsArea.Value = {
                        'BELUM ADA SESI VSLAM AKTIF.';
                        'Jalankan pemetaan di Tab 3 terlebih dahulu untuk mengoptimalkan PoseGraph3D.'
                    };
                    app.setStatus('Jalankan VSLAM di Tab 3 terlebih dahulu.', [0.95, 0.55, 0.15]);
                    return;
                end
                app.setStatus('Menjalankan Global PoseGraph3D (Visual Loop Closure ORB+E)...', [0.95, 0.70, 0.15]);

                if ~isempty(app.LastIndoorEval) && app.LastIndoorEval.Initialized
                    posesUse = app.LastIndoorEval.AlignedCameraPoses;
                    ptsUse   = app.LastIndoorEval.AlignedMapPoints;
                else
                    [posesUse, ~] = app.VSLAMEngine.getAllCameraPoses();
                    ptsUse        = app.VSLAMEngine.getAllMapPoints();
                end

                pgSolver = MultiSensorPoseGraphSLAM();
                pgOpts   = struct( ...
                    'KeyFrameImages', {app.VSLAMEngine.getKeyFrameImages()}, ...
                    'Intrinsics', app.VSLAMEngine.Intrinsics);
                pgRes = pgSolver.optimizeVisualIMUGPSGraph(posesUse, ptsUse, pgOpts);

                prefix = fullfile(app.ProjectRoot, 'output', 'pointclouds', 'posegraph_optimized_map');
                app.LastCloudExport = PointCloudExporter.processAndExport( ...
                    pgRes.UpdatedMapPoints, pgRes.OptimizedPoses, app.VSLAMEngine.FrameTimestamps, prefix);

                cla(app.AxPointCloud3D);
                scatter3(app.AxPointCloud3D, app.LastCloudExport.CleanPoints(:,1), ...
                    app.LastCloudExport.CleanPoints(:,2), app.LastCloudExport.CleanPoints(:,3), ...
                    10, double(app.LastCloudExport.PointCloud.Color)/255.0, 'filled');
                hold(app.AxPointCloud3D, 'on');
                plot3(app.AxPointCloud3D, pgRes.OptimizedTranslations(:,1), ...
                    pgRes.OptimizedTranslations(:,2), pgRes.OptimizedTranslations(:,3), 'r-o', 'LineWidth', 2);
                hold(app.AxPointCloud3D, 'off');
                axis(app.AxPointCloud3D, 'equal'); grid(app.AxPointCloud3D, 'on'); view(app.AxPointCloud3D, 38, 28);
                title(app.AxPointCloud3D, sprintf('PoseGraph3D Optimized VSLAM Map (%d titik)', app.LastCloudExport.NumCleanPoints));

                app.NavMetricsArea.Value = {
                    '=== OPTIMASI POSEGRAPH3D MURNI HASIL VSLAM ===';
                    sprintf('Node / Visual Loops   : %d / %d', pgRes.NumNodes, pgRes.NumLoopClosures);
                    sprintf('Titik Bersih          : %d titik', app.LastCloudExport.NumCleanPoints);
                    sprintf('File PLY Tersimpan    : %s', app.LastCloudExport.PLYFilePath)
                };
                app.setStatus('Optimasi PoseGraph3D selesai!', [0.18, 0.80, 0.44]);
            catch ME
                app.setStatus(['Gagal PoseGraph3D: ', ME.message], [0.90, 0.25, 0.25]);
            end
        end

        function onPlanPathPushed(app, ~, ~)
            try
                if isempty(app.LastCloudExport)
                    app.onExportCloudPushed();
                end
                app.setStatus('Membangun 2D Occupancy Map via Raycasting & mencari rute A*...', [0.95, 0.70, 0.15]);

                opts = struct( ...
                    'ResolutionCellsPerM', app.GridResField.Value, ...
                    'RobotRadiusM', app.RobotRadiusField.Value);
                navRes = OccupancyGridNavigator.buildMapAndPlanPath( ...
                    app.LastCloudExport.CleanPoints, app.LastCloudExport.TrajectoryXYZ, opts);
                app.LastNavResult = navRes;

                cla(app.AxOccupancy2D);
                show(navRes.OccupancyMap, 'Parent', app.AxOccupancy2D);
                hold(app.AxOccupancy2D, 'on');
                if ~isempty(app.LastCloudExport.TrajectoryXYZ)
                    plot(app.AxOccupancy2D, app.LastCloudExport.TrajectoryXYZ(:,1), app.LastCloudExport.TrajectoryXYZ(:,2), ...
                        'c--', 'LineWidth', 1.4, 'DisplayName', 'Jalur Scan Kamera');
                end
                plot(app.AxOccupancy2D, navRes.StartWorldXY(1), navRes.StartWorldXY(2), ...
                    'go', 'MarkerSize', 10, 'MarkerFaceColor', 'g', 'DisplayName', 'Start');
                plot(app.AxOccupancy2D, navRes.GoalWorldXY(1), navRes.GoalWorldXY(2), ...
                    'rp', 'MarkerSize', 12, 'MarkerFaceColor', 'r', 'DisplayName', 'Goal');
                if navRes.PathFound
                    plot(app.AxOccupancy2D, navRes.PathWorldXY(:,1), navRes.PathWorldXY(:,2), ...
                        'b-', 'LineWidth', 2.6, 'DisplayName', 'Rute Optimal A*');
                end
                hold(app.AxOccupancy2D, 'off');
                legend(app.AxOccupancy2D, 'Location', 'best');
                title(app.AxOccupancy2D, sprintf('2D Occupancy Grid & Rute Navigasi A* (Panjang: %.2f m)', navRes.PathLengthM));

                prevLines = app.NavMetricsArea.Value;
                app.NavMetricsArea.Value = [prevLines(:); {
                    '--- NAVIGASI 2D OCCUPANCY & A* ---';
                    sprintf('Resolusi Grid / Radius: %d sel/m | %.2f m', app.GridResField.Value, app.RobotRadiusField.Value);
                    sprintf('Status Rute A*        : %s', string(navRes.PathFound));
                    sprintf('Panjang Rute Optimal  : %.2f meter (%d waypoint)', navRes.PathLengthM, size(navRes.PathWorldXY, 1))
                }];
                app.setStatus('Peta 2D Occupancy Grid & Rute A* selesai dibuat!', [0.18, 0.80, 0.44]);
            catch ME
                app.setStatus(['Gagal Path Planning: ', ME.message], [0.90, 0.25, 0.25]);
            end
        end

        % ================= UI CONSTRUCTION =================
        function createComponents(app, headlessTestMode)
            visState = 'on';
            if headlessTestMode
                visState = 'off';
            end

            app.UIFigure = uifigure('Visible', visState, ...
                'Name', 'Robust VSLAM & Multi-Sensor Fusion Suite (MATLAB + Android)', ...
                'Position', [70, 60, 1260, 760]);

            app.MainGrid = uigridlayout(app.UIFigure, [2, 1]);
            app.MainGrid.RowHeight = {64, '1x'};
            app.MainGrid.Padding   = [10, 10, 10, 10];

            % Header
            app.HeaderPanel = uipanel(app.MainGrid, 'BackgroundColor', [0.11, 0.16, 0.24]);
            hGrid = uigridlayout(app.HeaderPanel, [1, 3]);
            hGrid.ColumnWidth = {'1.3x', '1x', 36};
            hGrid.Padding = [14, 6, 14, 6];

            app.TitleLabel = uilabel(hGrid, ...
                'Text', 'ROBUST VISUAL SLAM & SENSOR FUSION SUITE (ANDROID + MATLAB)', ...
                'FontSize', 16, 'FontWeight', 'bold', 'FontColor', [1, 1, 1]);
            app.GlobalStatusLabel = uilabel(hGrid, ...
                'Text', 'Siap. Pilih sumber data atau langsung jalankan simulasi di setiap Tab.', ...
                'HorizontalAlignment', 'right', 'FontColor', [0.82, 0.90, 1.0]);
            app.StatusLamp = uilamp(hGrid, 'Color', [0.18, 0.80, 0.44]);

            % Tab Group
            app.TabGroup = uitabgroup(app.MainGrid);

            % ---- TAB 1: KONEKSI & RECORDER ----
            app.TabStream = uitab(app.TabGroup, 'Title', '1. MATLAB Mobile Streaming & Recorder');
            g1 = uigridlayout(app.TabStream, [2, 3]);
            g1.ColumnWidth = {340, '1x', '1x'};
            g1.RowHeight   = {'1x', '1x'};

            p1 = uipanel(g1, 'Title', 'Koneksi MATLAB Mobile & Perekam Sesi');
            p1.Layout.Row = [1, 2]; p1.Layout.Column = 1;
            pg1 = uigridlayout(p1, [13, 1]);
            pg1.RowHeight = {20, 28, 20, 26, 20, 26, 20, 26, 32, 32, 32, 32, 32};

            uilabel(pg1, 'Text', 'Pilih Mode Sumber (Utama: MATLAB Mobile):', 'FontWeight', 'bold');
            app.SourceDropDown = uidropdown(pg1, 'Items', { ...
                '1. MATLAB Mobile (100% Native mobiledev)', ...
                '2. MATLAB Mobile Sensorlog (.mat MATLAB Drive)', ...
                '3. Hybrid: MATLAB Mobile + Webcam/IPCam', ...
                '4. Replay Rekaman Sesi (.mat)', ...
                '5. Synthetic 3D Demo (Tanpa HP)', ...
                '6. Video Kamera HP (.mp4) + Sensorlog (.mat)'});
            uilabel(pg1, 'Text', 'Sensorlog / Replay (.mat) atau "video.mp4;sensorlog.mat":');
            app.ReplayFileEdit = uieditfield(pg1, 'text', 'Value', '', 'Placeholder', 'Contoh: video.mp4;sensorlog_1.mat');
            uilabel(pg1, 'Text', 'Opsional Hybrid Webcam / URL IPCam:');
            app.IPURLEdit = uieditfield(pg1, 'text', 'Value', 'webcam');
            uilabel(pg1, 'Text', 'Buffer Near-Real-Time Hybrid [0 - 5 detik]:');
            app.BufferDelayField = uieditfield(pg1, 'numeric', 'Value', 2.5, 'Limits', [0, 5.0]);

            app.ConnectBtn     = uibutton(pg1, 'push', 'Text', 'Connect & Preview Stream', 'ButtonPushedFcn', @app.onConnectPushed, 'BackgroundColor', [0.15, 0.48, 0.85], 'FontColor', [1 1 1], 'FontWeight', 'bold');
            app.PreviewStepBtn = uibutton(pg1, 'push', 'Text', 'Ambil 10 Paket Berikutnya', 'ButtonPushedFcn', @app.onPreviewFramesPushed);
            app.RecordStartBtn = uibutton(pg1, 'push', 'Text', 'Mulai Rekam Sesi (Record)', 'ButtonPushedFcn', @app.onRecordStartPushed);
            app.RecordSaveBtn  = uibutton(pg1, 'push', 'Text', 'Stop & Simpan Sesi (.mat)', 'ButtonPushedFcn', @app.onRecordSavePushed);
            app.ExportEuRoCBtn = uibutton(pg1, 'push', 'Text', 'Ekspor Format EuRoC MAV (ns)', 'ButtonPushedFcn', @app.onExportEuRoCPushed);

            app.AxStreamCam = uiaxes(g1);
            app.AxStreamCam.Layout.Row = [1, 2]; app.AxStreamCam.Layout.Column = 2;
            title(app.AxStreamCam, 'Live Camera Preview');

            app.AxStreamAcc = uiaxes(g1);
            app.AxStreamAcc.Layout.Row = 1; app.AxStreamAcc.Layout.Column = 3;
            title(app.AxStreamAcc, 'Accelerometer [m/s^2]');

            app.AxStreamGyr = uiaxes(g1);
            app.AxStreamGyr.Layout.Row = 2; app.AxStreamGyr.Layout.Column = 3;
            title(app.AxStreamGyr, 'Gyroscope [rad/s]');

            % ---- TAB 2: KALIBRASI ----
            app.TabCalib = uitab(app.TabGroup, 'Title', '2. Kalibrasi Kamera & Allan Variance IMU');
            g2 = uigridlayout(app.TabCalib, [2, 2]);
            g2.ColumnWidth = {360, '1x'};
            g2.RowHeight   = {'1x', '1x'};

            p2 = uipanel(g2, 'Title', 'Parameter Kalibrasi Kamera & IMU');
            p2.Layout.Row = [1, 2]; p2.Layout.Column = 1;
            pg2 = uigridlayout(p2, [11, 1]);
            pg2.RowHeight = {22, 28, 22, 28, 34, 22, 28, 22, 28, 36, '1x'};

            uilabel(pg2, 'Text', 'Folder Foto Papan Catur Kamera:');
            app.CheckerFolderEdit = uieditfield(pg2, 'text', 'Value', fullfile(app.ProjectRoot, 'calibration_data'));
            uilabel(pg2, 'Text', 'Ukuran Kotak Papan Catur [mm]:');
            app.SquareSizeField = uieditfield(pg2, 'numeric', 'Value', 25.0);
            app.RunCamCalibBtn  = uibutton(pg2, 'push', 'Text', 'Jalankan Kalibrasi Kamera (Radial+Tangential)', 'ButtonPushedFcn', @app.onRunCamCalibPushed);

            uilabel(pg2, 'Text', 'Orientasi Ekstrinsik Kamera-ke-IMU Android:');
            app.ExtrinsicDropDown = uidropdown(pg2, 'Items', { ...
                'android_portrait_back', 'android_landscape_left_back', 'android_landscape_right_back', 'identity_aligned'});
            uilabel(pg2, 'Text', 'Durasi Data Statis IMU [detik]:');
            app.IMUCalibDurField = uieditfield(pg2, 'numeric', 'Value', 120);
            app.RunIMUCalibBtn   = uibutton(pg2, 'push', 'Text', 'Kalibrasi IMU (Allan Variance + Gravity Comp)', 'ButtonPushedFcn', @app.onRunIMUCalibPushed, 'BackgroundColor', [0.15, 0.48, 0.85], 'FontColor', [1 1 1], 'FontWeight', 'bold');
            app.CalibSummaryArea = uitextarea(pg2, 'Editable', 'off', 'FontName', 'Consolas', 'Value', {'Klik tombol Kalibrasi IMU untuk menjalankan analisis Allan Variance.'});

            app.AxAllanAcc = uiaxes(g2);
            app.AxAllanAcc.Layout.Row = 1; app.AxAllanAcc.Layout.Column = 2;
            title(app.AxAllanAcc, 'Accelerometer Allan Deviation');

            app.AxAllanGyr = uiaxes(g2);
            app.AxAllanGyr.Layout.Row = 2; app.AxAllanGyr.Layout.Column = 2;
            title(app.AxAllanGyr, 'Gyroscope Allan Deviation');

            % ---- TAB 3: INDOOR ROBUST VSLAM ----
            app.TabVSLAM = uitab(app.TabGroup, 'Title', '3. Indoor Robust VSLAM + Dynamic Mask');
            g3 = uigridlayout(app.TabVSLAM, [1, 3]);
            g3.ColumnWidth = {310, '1x', '1x'};

            p3 = uipanel(g3, 'Title', 'Kontrol & Telemetri Indoor VSLAM');
            pg3 = uigridlayout(p3, [6, 1]);
            pg3.RowHeight = {28, 28, 38, 34, 24, '1x'};

            app.DynFilterCheck = uicheckbox(pg3, 'Text', 'Aktifkan Dynamic Object Filtering', 'Value', true);
            app.VIOCheck       = uicheckbox(pg3, 'Text', 'Gunakan Fusi IMU (VIO jika terkalibrasi)', 'Value', false);
            app.RunVSLAMBtn    = uibutton(pg3, 'push', 'Text', 'Jalankan Robust Indoor VSLAM', 'ButtonPushedFcn', @app.onRunVSLAMPushed, 'BackgroundColor', [0.14, 0.62, 0.36], 'FontColor', [1 1 1], 'FontWeight', 'bold');
            app.StopVSLAMBtn   = uibutton(pg3, 'push', 'Text', 'Stop VSLAM', 'ButtonPushedFcn', @app.onStopVSLAMPushed);
            uilabel(pg3, 'Text', 'Metrik & Evaluasi Real-Time:', 'FontWeight', 'bold');
            app.VSLAMMetricsArea = uitextarea(pg3, 'Editable', 'off', 'FontName', 'Consolas');

            app.AxVSLAMOverlay = uiaxes(g3);
            title(app.AxVSLAMOverlay, 'Fitur ORB Statis (Hijau) vs Objek Bergerak Ditolak (Merah)');
            app.AxVSLAMMap3D   = uiaxes(g3);
            title(app.AxVSLAMMap3D, '3D Landmark Map & Camera Trajectory');

            % ---- TAB 4: OUTDOOR ES-EKF ----
            app.TabOutdoor = uitab(app.TabGroup, 'Title', '4. Outdoor Pose Estimation (15-State EKF)');
            g4 = uigridlayout(app.TabOutdoor, [1, 3]);
            g4.ColumnWidth = {310, '1x', '1x'};

            p4 = uipanel(g4, 'Title', 'Kontrol Sensor Fusion Outdoor');
            pg4 = uigridlayout(p4, [6, 1]);
            pg4.RowHeight = {28, 28, 28, 38, 24, '1x'};

            app.ZUPTCheck      = uicheckbox(pg4, 'Text', 'Zero-Velocity Update (ZUPT) saat Diam', 'Value', true);
            app.RobustGPSCheck = uicheckbox(pg4, 'Text', 'Mahalanobis GPS Multipath Gating', 'Value', true);
            app.MagCheck       = uicheckbox(pg4, 'Text', 'Tilt-Compensated Magnetometer Heading', 'Value', true);
            app.RunOutdoorBtn  = uibutton(pg4, 'push', 'Text', 'Jalankan Outdoor ES-EKF vs Hazem', 'ButtonPushedFcn', @app.onRunOutdoorPushed, 'BackgroundColor', [0.15, 0.48, 0.85], 'FontColor', [1 1 1], 'FontWeight', 'bold');
            uilabel(pg4, 'Text', 'Perbandingan Kuantitatif RMSE:', 'FontWeight', 'bold');
            app.OutdoorMetricsArea = uitextarea(pg4, 'Editable', 'off', 'FontName', 'Consolas');

            app.AxOutdoorTraj     = uiaxes(g4);
            title(app.AxOutdoorTraj, 'Trajektori Outdoor ENU');
            app.AxOutdoorAttitude = uiaxes(g4);
            title(app.AxOutdoorAttitude, 'Orientasi 3D (Yaw, Pitch, Roll)');

            % ---- TAB 5: POINT CLOUD & 2D NAVIGATION ----
            app.TabMapNav = uitab(app.TabGroup, 'Title', '5. Point Cloud (.ply) & Navigasi 2D A*');
            g5 = uigridlayout(app.TabMapNav, [1, 3]);
            g5.ColumnWidth = {310, '1x', '1x'};

            p5 = uipanel(g5, 'Title', 'Ekspor Point Cloud, PoseGraph3D & Path Planning A*');
            pg5 = uigridlayout(p5, [8, 1]);
            pg5.RowHeight = {36, 36, 22, 28, 22, 28, 36, '1x'};

            app.ExportCloudBtn    = uibutton(pg5, 'push', 'Text', '1. Denoise & Ekspor Point Cloud (.ply/.pcd)', 'ButtonPushedFcn', @app.onExportCloudPushed, 'BackgroundColor', [0.15, 0.48, 0.85], 'FontColor', [1 1 1], 'FontWeight', 'bold');
            app.PoseGraphCrowdBtn = uibutton(pg5, 'push', 'Text', '2. PoseGraph3D (NAV+SFTT) & Crowdsourced Merge', 'ButtonPushedFcn', @app.onPoseGraphCrowdPushed, 'BackgroundColor', [0.45, 0.25, 0.72], 'FontColor', [1 1 1], 'FontWeight', 'bold');
            uilabel(pg5, 'Text', 'Resolusi Peta 2D [sel / meter]:');
            app.GridResField      = uieditfield(pg5, 'numeric', 'Value', 10);
            uilabel(pg5, 'Text', 'Radius Aman Robot [meter]:');
            app.RobotRadiusField  = uieditfield(pg5, 'numeric', 'Value', 0.22);
            app.PlanPathBtn       = uibutton(pg5, 'push', 'Text', '3. Bangun Occupancy Map & Rute A*', 'ButtonPushedFcn', @app.onPlanPathPushed, 'BackgroundColor', [0.14, 0.62, 0.36], 'FontColor', [1 1 1], 'FontWeight', 'bold');
            app.NavMetricsArea    = uitextarea(pg5, 'Editable', 'off', 'FontName', 'Consolas');

            app.AxPointCloud3D = uiaxes(g5);
            title(app.AxPointCloud3D, '3D Point Cloud (.ply)');
            app.AxOccupancy2D  = uiaxes(g5);
            title(app.AxOccupancy2D, '2D Occupancy Grid & Optimal A* Path');
        end
    end
end
