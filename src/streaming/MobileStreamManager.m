classdef MobileStreamManager < handle
%MOBILESTREAMMANAGER Manajer Akuisisi Multi-Sensor Berbasis MATLAB Mobile
%   Dirancang khusus sesuai spesifikasi MathWorks Challenge #213
%   ("Robust Visual SLAM Using MATLAB Mobile Sensor Streaming"):
%
%   Mode Utama (MATLAB Mobile):
%     1. 'matlab_mobile_native'    : [UTAMA] 100% Aplikasi Resmi MATLAB Mobile!
%                                    Menggunakan mobiledev + camera(m,'back')
%                                    (Autofocus='off', resolusi 640x480, single-snapshot
%                                    bebas double-polling, & kompensasi skew jam PC-HP)
%     2. 'matlab_mobile_sensorlog' : Memuat langsung file sensorlog_*.mat asli
%                                    hasil rekaman MATLAB Mobile dari MATLAB Drive
%                                    (Timetable Acceleration, AngularVelocity,
%                                    MagneticField, Position)
%     3. 'hybrid_mobiledev_ipcam'  : Variasi Resmi Step 1 MathWorks #213:
%                                    Sensor IMU/GPS dari MATLAB Mobile (mobiledev) +
%                                    Video FPS tinggi dari Webcam / IP Camera
%     4. 'replay_session'          : Memutar ulang rekaman sesi (.mat)
%     5. 'synthetic_demo'          : Simulator 3D Indoor/Outdoor terintegrasi
%     6. 'ipwebcam_lan_only'       : Opsi cadangan LAN lokal tanpa internet cloud

    properties
        SourceMode char = 'matlab_mobile_native'
        CameraLocation char = 'back'        % 'back' atau 'front' pada camera(mobiledev)
        TargetResolution char = '640x480'   % Resolusi optimal VSLAM pada camera(mobiledev)
        EnableMobileCamera logical = true   % Set false untuk mode Outdoor GPS+IMU murni 100 Hz
        IPWebcamBaseURL char = 'http://192.168.43.1:8080'
        TimeOffsetSec double = 0.0          % Offset waktu dt = t_imu - t_cam (detik)
        BufferDelaySec double = 2.5         % Jeda buffer near-real-time Hybrid (0 = langsung, <= 5.0 s)
        MaxBufferDelaySec double = 5.0      % Batas maksimum latensi buffer near-real-time (detik)
        MaxIMUBufferSamples double = 12000  % Ring-buffer terbatas (~2 menit @ 100 Hz)
        SyntheticIncludeDynamic logical = true
        SyntheticScenario char = 'indoor'   % 'indoor' atau 'outdoor'
    end

    properties (SetAccess = private)
        IsConnected logical = false
        FrameCount double = 0
        LastFrameTimestamp double = NaN
        Intrinsics                          % cameraIntrinsics aktif
        StatusMessage char = 'Disconnected'
    end

    properties (Access = private)
        MobileDevObj = []
        MobileCamObj = []
        IPCamObj = []
        WebcamObj = []
        UseHTTPShotFallback logical = false
        StreamStartWallClock
        PhoneClockAnchorDatetime = []       % Penyelaras jam datetime Android vs waktu relatif log
        LastAccLogCount double = 0
        LastGyroLogCount double = 0
        SyncBuffer = []                     % NearRealTimeSyncBuffer untuk mode Hybrid <= 5s

        % Ring buffer IMU [timestamp_sec, x, y, z]
        AccelBuffer double = zeros(0, 4)
        GyroBuffer double  = zeros(0, 4)
        MagBuffer double   = zeros(0, 4)
        GPSBuffer double   = zeros(0, 6)    % [t, lat, lon, alt, hacc, speed]

        % Replay / Sensorlog / Synthetic state
        ActiveDataset = []
        CursorIdx double = 0
    end

    methods
        function obj = MobileStreamManager(mode, options)
            if nargin >= 1 && ~isempty(mode)
                obj.SourceMode = lower(char(mode));
            end
            if nargin >= 2 && isstruct(options)
                fn = fieldnames(options);
                for i = 1:numel(fn)
                    if isprop(obj, fn{i})
                        obj.(fn{i}) = options.(fn{i});
                    end
                end
            end
            obj.Intrinsics = cameraIntrinsics([525, 525], [320, 240], [480, 640]);
        end

        function ok = connect(obj, sourceArg)
        %CONNECT Membuka koneksi ke MATLAB Mobile (mobiledev), sensorlog .mat, atau simulator
            obj.disconnect();
            obj.FrameCount = 0;
            obj.CursorIdx  = 0;
            obj.LastFrameTimestamp = NaN;
            obj.PhoneClockAnchorDatetime = [];
            obj.AccelBuffer = zeros(0, 4);
            obj.GyroBuffer  = zeros(0, 4);
            obj.MagBuffer   = zeros(0, 4);
            obj.GPSBuffer   = zeros(0, 6);

            try
                switch obj.SourceMode
                    case 'matlab_mobile_native'
                        obj.connectMobileDev(obj.EnableMobileCamera);
                        devName = 'Android Device';
                        try
                            if isprop(obj.MobileDevObj, 'Device') && ~isempty(obj.MobileDevObj.Device)
                                devName = char(string(obj.MobileDevObj.Device));
                            end
                        catch
                        end
                        obj.IsConnected   = true;
                        obj.StatusMessage = sprintf('Connected: Native MATLAB Mobile (%s)', devName);

                    case 'matlab_mobile_sensorlog'
                        if nargin < 2 || isempty(sourceArg)
                            error('MobileStreamManager:MissingSensorlog', ...
                                'Masukkan path file sensorlog_*.mat dari MATLAB Drive.');
                        end
                        obj.ActiveDataset = MobileStreamManager.parseMatlabMobileSensorlog(sourceArg);
                        if isfield(obj.ActiveDataset, 'Intrinsics') && ~isempty(obj.ActiveDataset.Intrinsics)
                            obj.Intrinsics = obj.ActiveDataset.Intrinsics;
                        end
                        obj.IsConnected   = true;
                        obj.StatusMessage = 'Connected: MATLAB Mobile Sensorlog (.mat)';

                    case 'hybrid_mobiledev_ipcam'
                        if nargin >= 2 && ~isempty(sourceArg)
                            if strcmpi(strtrim(char(sourceArg)), 'webcam')
                                obj.connectUSBOrVirtualWebcam();
                            else
                                obj.IPWebcamBaseURL = obj.normalizeBaseURL(sourceArg);
                                obj.connectIPCamera(obj.IPWebcamBaseURL);
                            end
                        else
                            obj.connectIPCamera(obj.IPWebcamBaseURL);
                        end
                        obj.connectMobileDev(false);
                        if obj.BufferDelaySec > 0
                            obj.SyncBuffer = NearRealTimeSyncBuffer(obj.BufferDelaySec, obj.MaxBufferDelaySec);
                            obj.SyncBuffer.TimeOffsetSec = obj.TimeOffsetSec;
                        else
                            obj.SyncBuffer = [];
                        end
                        obj.IsConnected   = true;
                        obj.StatusMessage = sprintf('Connected: MATLAB Mobile (IMU/GPS) + High-FPS Camera (Buffer %.1fs)', obj.BufferDelaySec);

                    case 'video_plus_sensorlog'
                        if nargin < 2 || isempty(sourceArg)
                            error('MobileStreamManager:MissingVideoSensorlog', ...
                                'Berikan {videoPath, sensorlogPath} atau "video.mp4;sensorlog.mat".');
                        end
                        [vidPath, logArg, vOpts] = MobileStreamManager.parseVideoSensorlogArg(sourceArg);
                        obj.ActiveDataset = MobileStreamManager.loadVideoPlusSensorlog(vidPath, logArg, vOpts);
                        obj.Intrinsics    = obj.ActiveDataset.Intrinsics;
                        obj.IsConnected   = true;
                        obj.StatusMessage = sprintf('Connected: Phone Video + MATLAB Mobile Sensorlog (%d frames, dT=%.2fs)', ...
                            numel(obj.ActiveDataset.Frames), obj.ActiveDataset.EstimatedTimeOffsetSec);

                    case 'ipwebcam_lan_only'
                        if nargin >= 2 && ~isempty(sourceArg)
                            obj.IPWebcamBaseURL = obj.normalizeBaseURL(sourceArg);
                        end
                        obj.connectIPCamera(obj.IPWebcamBaseURL);
                        webOpts = weboptions('Timeout', 3);
                        sData = webread([obj.IPWebcamBaseURL, '/sensors.json'], webOpts); %#ok<NASGU>
                        obj.StreamStartWallClock = tic;
                        obj.IsConnected   = true;
                        obj.StatusMessage = sprintf('Connected: LAN Camera+Sensors (%s)', obj.IPWebcamBaseURL);

                    case 'replay_session'
                        if nargin < 2 || isempty(sourceArg)
                            error('MobileStreamManager:MissingFile', 'Path file sesi .mat wajib diberikan.');
                        end
                        if isstruct(sourceArg)
                            obj.ActiveDataset = sourceArg;
                        else
                            loaded = load(sourceArg);
                            if isfield(loaded, 'sessionData')
                                obj.ActiveDataset = loaded.sessionData;
                            elseif isfield(loaded, 'dataset')
                                obj.ActiveDataset = loaded.dataset;
                            elseif isfield(loaded, 'Position') || isfield(loaded, 'Acceleration')
                                % Otomatis deteksi jika user memasukkan file sensorlog_*.mat MATLAB Mobile!
                                obj.ActiveDataset = MobileStreamManager.parseMatlabMobileSensorlog(loaded);
                            else
                                obj.ActiveDataset = loaded;
                            end
                        end
                        if isfield(obj.ActiveDataset, 'Intrinsics') && ~isempty(obj.ActiveDataset.Intrinsics)
                            obj.Intrinsics = obj.ActiveDataset.Intrinsics;
                        end
                        obj.IsConnected   = true;
                        obj.StatusMessage = 'Connected: Offline Session Replay';

                    case 'euroc_mav_folder'
                        if nargin < 2 || isempty(sourceArg)
                            error('MobileStreamManager:MissingFolder', 'Masukkan path folder dataset EuRoC MAV.');
                        end
                        obj.ActiveDataset = MobileStreamManager.loadEuRoCFolder(sourceArg, obj.Intrinsics);
                        obj.IsConnected   = true;
                        obj.StatusMessage = sprintf('Connected: EuRoC MAV Dataset (%d frames)', numel(obj.ActiveDataset.Frames));

                    case 'tum_rgbd_folder'
                        if nargin < 2 || isempty(sourceArg)
                            error('MobileStreamManager:MissingFolder', 'Masukkan path folder dataset TUM RGB-D.');
                        end
                        obj.ActiveDataset = MobileStreamManager.loadTUMFolder(sourceArg, obj.Intrinsics);
                        obj.IsConnected   = true;
                        obj.StatusMessage = sprintf('Connected: TUM RGB-D Dataset (%d frames)', numel(obj.ActiveDataset.Frames));

                    case 'synthetic_demo'
                        gen = SyntheticEnvironmentGenerator(42);
                        if strcmpi(obj.SyntheticScenario, 'outdoor')
                            obj.ActiveDataset = gen.generateOutdoorDataset(100, 100, 1);
                        else
                            obj.ActiveDataset = gen.generateIndoorDataset(140, 20, obj.SyntheticIncludeDynamic);
                            obj.Intrinsics    = obj.ActiveDataset.Intrinsics;
                        end
                        obj.IsConnected   = true;
                        obj.StatusMessage = sprintf('Connected: Synthetic %s 3D Simulator', upper(obj.SyntheticScenario));

                    otherwise
                        error('MobileStreamManager:UnknownMode', 'Mode sumber tidak dikenali: %s', obj.SourceMode);
                end
                ok = true;
            catch ME
                obj.disconnect();
                obj.IsConnected   = false;
                obj.StatusMessage = sprintf('Connection Failed: %s', ME.message);
                ok = false;
                rethrow(ME);
            end
        end

        function [packet, hasMore] = readNextPacket(obj)
        %READNEXTPACKET Membaca 1 paket sinkron (Frame Kamera + Irisan IMU + GPS terbaru)
            if ~obj.IsConnected
                error('MobileStreamManager:NotConnected', 'Panggil connect() terlebih dahulu.');
            end

            packet = struct( ...
                'Timestamp', NaN, ...
                'Frame', [], ...
                'AccelSlice', zeros(0, 3), ...
                'GyroSlice', zeros(0, 3), ...
                'MagSlice', zeros(0, 3), ...
                'IMUTimestamps', zeros(0, 1), ...
                'LatestGPS', [], ...
                'GroundTruthPose', [], ...
                'DynamicGTBBox', [] ...
            );

            switch obj.SourceMode
                case 'matlab_mobile_native'
                    [packet, hasMore] = obj.readNativeMatlabMobilePacket();

                case {'replay_session', 'synthetic_demo', 'matlab_mobile_sensorlog', ...
                      'euroc_mav_folder', 'tum_rgbd_folder', 'video_plus_sensorlog'}
                    [packet, hasMore] = obj.readDatasetPacket();

                case 'hybrid_mobiledev_ipcam'
                    [packet, hasMore] = obj.readHybridLivePacket();

                case 'ipwebcam_lan_only'
                    [packet, hasMore] = obj.readIPWebcamLANPacket();
            end

            if ~isnan(packet.Timestamp)
                obj.FrameCount = obj.FrameCount + 1;
                obj.LastFrameTimestamp = packet.Timestamp;
            end
        end

        function [accelData, gyroData, sampleRate] = recordStaticIMUFromMatlabMobile(obj, durationSec)
        %RECORDSTATICIMUFROMMATLABMOBILE Akuisisi data diam langsung dari MATLAB Mobile untuk Allan Variance
            if isempty(obj.MobileDevObj)
                obj.connectMobileDev(false);
            end
            obj.MobileDevObj.Logging = 0;
            pause(0.2);
            discardlogs(obj.MobileDevObj);
            sampleRate = double(obj.MobileDevObj.SampleRate);
            if sampleRate <= 0, sampleRate = 100; end
            obj.MobileDevObj.Logging = 1;
            pause(durationSec);
            [accelData, ~] = accellog(obj.MobileDevObj);
            [gyroData,  ~] = angvellog(obj.MobileDevObj);
        end

        function applyEstimatedTimeOffset(obj, extrinsicsStruct)
        %APPLYESTIMATEDTIMEOFFSET Menerapkan hasil estimasi time-offset kamera-IMU ke buffer live
            if isstruct(extrinsicsStruct) && isfield(extrinsicsStruct, 'EstimatedTimeOffset') && isfinite(extrinsicsStruct.EstimatedTimeOffset)
                obj.TimeOffsetSec = extrinsicsStruct.EstimatedTimeOffset;
            end
        end

        function setIntrinsics(obj, intrinsicsObj)
            obj.Intrinsics = intrinsicsObj;
        end

        function disconnect(obj)
            if ~isempty(obj.MobileCamObj)
                try delete(obj.MobileCamObj); catch, end
                obj.MobileCamObj = [];
            end
            if ~isempty(obj.MobileDevObj)
                try obj.MobileDevObj.Logging = 0; catch, end
                try delete(obj.MobileDevObj); catch, end
                obj.MobileDevObj = [];
            end
            if ~isempty(obj.IPCamObj)
                try delete(obj.IPCamObj); catch, end
                obj.IPCamObj = [];
            end
            if ~isempty(obj.WebcamObj)
                try delete(obj.WebcamObj); catch, end
                obj.WebcamObj = [];
            end
            obj.IsConnected   = false;
            obj.StatusMessage = 'Disconnected';
        end

        function delete(obj)
            obj.disconnect();
        end
    end

    methods (Static)
        function ds = parseMatlabMobileSensorlog(fileOrStruct)
        %PARSEMATLABMOBILESENSORLOG Konversi file sensorlog_*.mat asli MATLAB Mobile ke struct standar
            if isstruct(fileOrStruct)
                raw = fileOrStruct;
            else
                raw = load(char(fileOrStruct));
            end

            t0Datetime = [];
            acc = zeros(0, 3); tAcc = zeros(0, 1);
            gyr = zeros(0, 3); tGyr = zeros(0, 1);
            mag = zeros(0, 3); tMag = zeros(0, 1);
            gpsLLA  = zeros(0, 3);
            gpsHacc = zeros(0, 1);
            gpsVel  = zeros(0, 3);
            tGps    = zeros(0, 1);

            if isfield(raw, 'Acceleration') && ~isempty(raw.Acceleration)
                T  = raw.Acceleration;
                rt = T.Properties.RowTimes;
                t0Datetime = rt(1);
                tAcc = seconds(rt - t0Datetime);
                acc  = double([T.X, T.Y, T.Z]);
            end

            if isfield(raw, 'AngularVelocity') && ~isempty(raw.AngularVelocity)
                T  = raw.AngularVelocity;
                rt = T.Properties.RowTimes;
                if isempty(t0Datetime), t0Datetime = rt(1); end
                tGyr = seconds(rt - t0Datetime);
                gyr  = double([T.X, T.Y, T.Z]);
            end

            if isfield(raw, 'MagneticField') && ~isempty(raw.MagneticField)
                T  = raw.MagneticField;
                rt = T.Properties.RowTimes;
                if isempty(t0Datetime), t0Datetime = rt(1); end
                tMag = seconds(rt - t0Datetime);
                mag  = double([T.X, T.Y, T.Z]);
            end

            if isfield(raw, 'Position') && ~isempty(raw.Position)
                P  = raw.Position;
                rt = P.Properties.RowTimes;
                if isempty(t0Datetime), t0Datetime = rt(1); end
                tGps = seconds(rt - t0Datetime);
                altVec = zeros(height(P), 1);
                if ismember('altitude', P.Properties.VariableNames)
                    altVec = double(P.altitude);
                end
                haccVec = repmat(5.0, height(P), 1);
                if ismember('hacc', P.Properties.VariableNames)
                    haccVec = double(P.hacc);
                end
                gpsLLA  = [double(P.latitude), double(P.longitude), altVec];
                gpsHacc = haccVec;

                if ismember('speed', P.Properties.VariableNames) && ismember('course', P.Properties.VariableNames)
                    spd = double(P.speed);
                    crs = deg2rad(double(P.course)); % CW dari Utara
                    validSpd = isfinite(spd) & isfinite(crs);
                    gpsVel = zeros(height(P), 3);
                    gpsVel(validSpd, 1) = spd(validSpd) .* sin(crs(validSpd)); % East
                    gpsVel(validSpd, 2) = spd(validSpd) .* cos(crs(validSpd)); % North
                end
            end

            % Selaraskan Accel, Gyro, & Mag pada basis waktu seragam tImu
            if ~isempty(tAcc) && ~isempty(tGyr)
                tImu = tAcc;
                gyrSync = interp1(tGyr, gyr, tImu, 'linear', 'extrap');
                if ~isempty(tMag) && numel(tMag) >= 2
                    magSync = interp1(tMag, mag, tImu, 'linear', 'extrap');
                else
                    magSync = zeros(numel(tImu), 3);
                end
                fsEst = round(1.0 / max(1e-3, median(diff(tImu))));
            else
                tImu    = zeros(0, 1);
                gyrSync = zeros(0, 3);
                magSync = zeros(0, 3);
                fsEst   = 100;
            end

            refLLA = [0, 0, 0];
            rawENU = zeros(size(gpsLLA));
            if ~isempty(gpsLLA)
                validIdx = find(all(isfinite(gpsLLA), 2), 1, 'first');
                if ~isempty(validIdx)
                    refLLA = gpsLLA(validIdx, :);
                    rawENU = lla2enu(gpsLLA, refLLA, 'ellipsoid');
                end
            end

            ds = struct();
            ds.Type             = 'matlab_mobile_sensorlog';
            ds.RefLLA           = refLLA;
            ds.IMUSampleRate    = fsEst;
            ds.GPSSampleRate    = 1;
            ds.Frames           = {};
            ds.FrameTimestamps  = zeros(0, 1);
            ds.IMUTimestamps    = tImu;
            ds.AccelReadings    = acc;
            ds.GyroReadings     = gyrSync;
            ds.MagReadings      = magSync;
            ds.GPSTimestamps    = tGps;
            ds.GPSLLA           = gpsLLA;
            ds.GPSRawENU        = rawENU;
            ds.GPSVelocity      = gpsVel;
            ds.GPSHorizAccuracy = gpsHacc;
            ds.GPSOutageMask    = ~all(isfinite(gpsLLA), 2);
            ds.GroundTruthENU   = [];
        end

        function ds = loadEuRoCFolder(rootFolder, intrinsicsObj)
        %LOADEUROCFOLDER Memuat dataset standar EuRoC MAV (cam0/data.csv & imu0/data.csv) untuk uji data nyata
            camCsv = fullfile(rootFolder, 'cam0', 'data.csv');
            imuCsv = fullfile(rootFolder, 'imu0', 'data.csv');
            if ~isfile(camCsv)
                error('MobileStreamManager:MissingEuRoC', 'File cam0/data.csv tidak ditemukan di: %s', rootFolder);
            end
            optsCam = detectImportOptions(camCsv, 'CommentStyle', '#');
            optsCam.VariableNames = {'timestamp_ns', 'filename'};
            camTbl = readtable(camCsv, optsCam);
            nF = height(camTbl);
            frames = cell(nF, 1);
            tCamNs = double(camTbl.timestamp_ns);
            t0Ns   = tCamNs(1);
            tCam   = (tCamNs - t0Ns) * 1e-9;
            for i = 1:nF
                imgFile = fullfile(rootFolder, 'cam0', 'data', strtrim(char(camTbl.filename{i})));
                frames{i} = imread(imgFile);
            end

            tImu = zeros(0, 1); gyr = zeros(0, 3); acc = zeros(0, 3); fsEst = 200;
            if isfile(imuCsv)
                imuMat = readmatrix(imuCsv, 'CommentStyle', '#');
                if ~isempty(imuMat) && size(imuMat, 2) >= 7
                    tImu  = (double(imuMat(:, 1)) - t0Ns) * 1e-9;
                    gyr   = double(imuMat(:, 2:4));
                    acc   = double(imuMat(:, 5:7));
                    fsEst = round(1.0 / max(1e-4, median(diff(tImu))));
                end
            end

            if nargin < 2 || isempty(intrinsicsObj)
                sz = [size(frames{1}, 1), size(frames{1}, 2)];
                intrinsicsObj = cameraIntrinsics([458.654, 457.296], [367.215, 248.375], sz);
            end

            ds = struct( ...
                'Type', 'euroc_mav', ...
                'Intrinsics', intrinsicsObj, ...
                'FPS', round(1.0 / max(1e-3, median(diff(tCam)))), ...
                'IMUSampleRate', fsEst, ...
                'FrameTimestamps', tCam, ...
                'Frames', {frames}, ...
                'IMUTimestamps', tImu, ...
                'AccelReadings', acc, ...
                'GyroReadings', gyr, ...
                'GroundTruthPos', zeros(0, 3), ...
                'GroundTruthPoses', repmat(rigidtform3d, 0, 1));
        end

        function ds = loadTUMFolder(rootFolder, intrinsicsObj)
        %LOADTUMFOLDER Memuat dataset standar TUM RGB-D (rgb.txt + rgb/*.png + opsional groundtruth.txt)
            rgbTxt = fullfile(rootFolder, 'rgb.txt');
            if ~isfile(rgbTxt)
                error('MobileStreamManager:MissingTUM', 'File rgb.txt tidak ditemukan di: %s', rootFolder);
            end
            fid = fopen(rgbTxt, 'r');
            rawC = textscan(fid, '%f %s', 'CommentStyle', '#');
            fclose(fid);
            tCamRaw = rawC{1};
            relPaths = rawC{2};
            nF = numel(tCamRaw);
            t0 = tCamRaw(1);
            tCam = tCamRaw - t0;
            frames = cell(nF, 1);
            for i = 1:nF
                frames{i} = imread(fullfile(rootFolder, strtrim(relPaths{i})));
            end

            gtPos = zeros(0, 3);
            gtTxt = fullfile(rootFolder, 'groundtruth.txt');
            if isfile(gtTxt)
                fidG = fopen(gtTxt, 'r');
                rawG = textscan(fidG, '%f %f %f %f %f %f %f %f', 'CommentStyle', '#');
                fclose(fidG);
                tG = rawG{1} - t0;
                pG = [rawG{2}, rawG{3}, rawG{4}];
                if numel(tG) >= 2
                    gtPos = interp1(tG, pG, tCam, 'linear', 'extrap');
                end
            end

            if nargin < 2 || isempty(intrinsicsObj)
                sz = [size(frames{1}, 1), size(frames{1}, 2)];
                % Default intrinsik kamera Freiburg1 TUM RGB-D
                intrinsicsObj = cameraIntrinsics([517.3, 516.5], [318.6, 255.3], sz);
            end

            ds = struct( ...
                'Type', 'tum_rgbd', ...
                'Intrinsics', intrinsicsObj, ...
                'FPS', round(1.0 / max(1e-3, median(diff(tCam)))), ...
                'IMUSampleRate', 0, ...
                'FrameTimestamps', tCam, ...
                'Frames', {frames}, ...
                'IMUTimestamps', zeros(0, 1), ...
                'AccelReadings', zeros(0, 3), ...
                'GyroReadings', zeros(0, 3), ...
                'GroundTruthPos', gtPos, ...
                'GroundTruthPoses', repmat(rigidtform3d, 0, 1));
        end

        function [vidPath, logArg, opts] = parseVideoSensorlogArg(sourceArg)
            opts = struct();
            if iscell(sourceArg) && numel(sourceArg) >= 2
                vidPath = char(sourceArg{1});
                logArg  = sourceArg{2};
                if numel(sourceArg) >= 3 && isstruct(sourceArg{3})
                    opts = sourceArg{3};
                end
            elseif isstring(sourceArg) && numel(sourceArg) >= 2
                vidPath = char(sourceArg(1));
                logArg  = char(sourceArg(2));
            elseif isstruct(sourceArg) && isfield(sourceArg, 'VideoPath') && isfield(sourceArg, 'SensorlogPath')
                vidPath = char(sourceArg.VideoPath);
                logArg  = sourceArg.SensorlogPath;
                opts    = sourceArg;
            elseif ischar(sourceArg) || (isstring(sourceArg) && isscalar(sourceArg))
                parts = strsplit(char(sourceArg), {';', '|'});
                if numel(parts) < 2
                    error('MobileStreamManager:InvalidPairString', ...
                        'Format string harus "path_video.mp4;path_sensorlog.mat".');
                end
                vidPath = strtrim(parts{1});
                logArg  = strtrim(parts{2});
            else
                error('MobileStreamManager:InvalidVideoSensorlogArg', ...
                    'Argumen video_plus_sensorlog harus cell {vid, log}, struct, atau string "vid.mp4;log.mat".');
            end
        end

        function ds = loadVideoPlusSensorlog(videoPath, sensorlogPathOrStruct, options)
        %LOADVIDEOPLUSSENSORLOG Fusi Video Kamera Bawaan HP (.mp4) + sensorlog_*.mat MATLAB Mobile
        %   100% tanpa aplikasi kamera pihak ketiga! Otomatis menyelaraskan perbedaan waktu
        %   tombol rekam kamera vs tombol Start MATLAB Mobile melalui cross-correlation
        %   kecepatan sudut visual (optical flow) vs giroskop.
            if nargin < 3 || ~isstruct(options)
                options = struct();
            end
            if ~isfield(options, 'MaxFrames'),           options.MaxFrames = 600;          end
            if ~isfield(options, 'FrameStride'),         options.FrameStride = 1;          end
            if ~isfield(options, 'AutoResizeMaxDim'),    options.AutoResizeMaxDim = 640;   end
            if ~isfield(options, 'AutoTimeSync'),        options.AutoTimeSync = true;      end
            if ~isfield(options, 'MaxSearchLagSec'),     options.MaxSearchLagSec = 6.0;    end
            if ~isfield(options, 'ManualTimeOffsetSec'), options.ManualTimeOffsetSec = NaN; end
            if ~isfield(options, 'Intrinsics'),          options.Intrinsics = [];          end

            if ~isfile(videoPath)
                error('MobileStreamManager:VideoNotFound', 'File video tidak ditemukan: %s', char(videoPath));
            end

            slog = MobileStreamManager.parseMatlabMobileSensorlog(sensorlogPathOrStruct);

            vr = VideoReader(char(videoPath));
            fpsRaw = vr.FrameRate;
            if isempty(fpsRaw) || fpsRaw <= 0, fpsRaw = 30.0; end

            frames = {};
            tCam   = zeros(0, 1);
            rawIdx = 0;
            stride = max(1, round(options.FrameStride));

            while hasFrame(vr) && numel(frames) < options.MaxFrames
                img = readFrame(vr);
                tNowFrame = vr.CurrentTime - (1.0 / fpsRaw);
                if tNowFrame < 0, tNowFrame = rawIdx / fpsRaw; end
                rawIdx = rawIdx + 1;

                if mod(rawIdx - 1, stride) ~= 0
                    continue;
                end

                if options.AutoResizeMaxDim > 0
                    maxDim = max(size(img, 1), size(img, 2));
                    if maxDim > options.AutoResizeMaxDim
                        img = imresize(img, options.AutoResizeMaxDim / maxDim);
                    end
                end

                frames{end+1, 1} = img; %#ok<AGROW>
                tCam(end+1, 1)   = double(tNowFrame); %#ok<AGROW>
            end

            if isempty(frames)
                error('MobileStreamManager:EmptyVideo', 'Video tidak memiliki frame yang dapat dibaca: %s', char(videoPath));
            end

            tCam = tCam - tCam(1);
            imgSz = [size(frames{1}, 1), size(frames{1}, 2)];
            if ~isempty(options.Intrinsics)
                intrObj = options.Intrinsics;
                if any(intrObj.ImageSize ~= imgSz)
                    tmpMgr = MobileStreamManager('synthetic_demo');
                    tmpMgr.setIntrinsics(intrObj);
                    tmpMgr.adjustIntrinsicsToFrame(frames{1});
                    intrObj = tmpMgr.Intrinsics;
                end
            else
                fIso    = round(0.82 * max(imgSz));
                intrObj = cameraIntrinsics([fIso, fIso], [imgSz(2)/2, imgSz(1)/2], imgSz);
            end

            % Estimasi otomatis time-offset dt = t_imu - t_cam
            estOffset  = 0.0;
            corrScore  = NaN;
            syncReliab = false;
            if isfinite(options.ManualTimeOffsetSec)
                estOffset  = double(options.ManualTimeOffsetSec);
                syncReliab = true;
            elseif options.AutoTimeSync && numel(frames) >= 12 && size(slog.GyroReadings, 1) >= 20
                extSync = estimateCamIMUExtrinsics('android_portrait_back', ...
                    frames, tCam, slog.GyroReadings, slog.IMUTimestamps, intrObj, options.MaxSearchLagSec);
                corrScore  = extSync.CorrelationScore;
                syncReliab = extSync.TimeOffsetReliable;
                if extSync.TimeOffsetReliable || (isfinite(corrScore) && corrScore >= 0.40)
                    estOffset = extSync.EstimatedTimeOffset;
                end
            end

            % Selaraskan waktu IMU & GPS ke basis waktu video kamera (t_aligned = t_imu - dt)
            tImuAligned = slog.IMUTimestamps - estOffset;
            tGpsAligned = slog.GPSTimestamps - estOffset;

            effFPS = fpsRaw / stride;
            if numel(tCam) >= 2
                effFPS = 1.0 / max(1e-3, median(diff(tCam)));
            end

            ds = struct( ...
                'Type', 'video_plus_sensorlog', ...
                'Intrinsics', intrObj, ...
                'FPS', effFPS, ...
                'IMUSampleRate', slog.IMUSampleRate, ...
                'EstimatedTimeOffsetSec', estOffset, ...
                'TimeSyncCorrelationScore', corrScore, ...
                'TimeSyncReliable', syncReliab, ...
                'FrameTimestamps', tCam, ...
                'Frames', {frames}, ...
                'IMUTimestamps', tImuAligned, ...
                'AccelReadings', slog.AccelReadings, ...
                'GyroReadings', slog.GyroReadings, ...
                'MagReadings', slog.MagReadings, ...
                'GPSTimestamps', tGpsAligned, ...
                'GPSLLA', slog.GPSLLA, ...
                'GPSRawENU', slog.GPSRawENU, ...
                'GPSVelocity', slog.GPSVelocity, ...
                'GPSHorizAccuracy', slog.GPSHorizAccuracy, ...
                'GPSOutageMask', slog.GPSOutageMask, ...
                'GroundTruthPos', zeros(0, 3), ...
                'GroundTruthPoses', repmat(rigidtform3d, 0, 1));
        end
    end

    methods (Access = private)
        function connectMobileDev(obj, withCamera)
            if ~((exist('mobiledev', 'file') > 0) || (exist('mobiledev', 'class') > 0))
                error('MobileStreamManager:NoMobileDev', ...
                    'MATLAB Support Package for MATLAB Mobile belum terpasang di MATLAB Anda.');
            end

            obj.MobileDevObj = mobiledev;
            if isprop(obj.MobileDevObj, 'Connected') && ~obj.MobileDevObj.Connected
                error('MobileStreamManager:PhoneNotConnected', ...
                    ['HP Android belum terhubung ke MATLAB! Buka aplikasi MATLAB Mobile di HP -> ', ...
                     'login akun MathWorks -> masuk menu Sensors -> aktifkan "Stream to: MATLAB".']);
            end

            obj.MobileDevObj.SampleRate = 100;
            obj.MobileDevObj.AccelerationSensorEnabled    = 1;
            obj.MobileDevObj.AngularVelocitySensorEnabled = 1;
            obj.MobileDevObj.MagneticSensorEnabled        = 1;
            obj.MobileDevObj.PositionSensorEnabled        = 1;
            discardlogs(obj.MobileDevObj);
            obj.MobileDevObj.Logging = 1;

            if withCamera
                obj.MobileCamObj = camera(obj.MobileDevObj, obj.CameraLocation);
                % Pilih resolusi optimal 640x480 & matikan Autofocus agar intrinsik kalibrasi stabil!
                try
                    availRes = string(obj.MobileCamObj.AvailableResolutions);
                    if any(availRes == string(obj.TargetResolution))
                        obj.MobileCamObj.Resolution = obj.TargetResolution;
                    end
                catch
                end
                try
                    obj.MobileCamObj.Autofocus = 'off';
                catch
                end

                % Ambil 1 frame uji untuk menyesuaikan ukuran Intrinsics secara otomatis
                [testImg, ~] = snapshot(obj.MobileCamObj, 'immediate');
                obj.adjustIntrinsicsToFrame(testImg);
            end

            obj.StreamStartWallClock = tic;
            obj.LastAccLogCount  = 0;
            obj.LastGyroLogCount = 0;
        end

        function [packet, hasMore] = readNativeMatlabMobilePacket(obj)
        %READNATIVEMATLABMOBILEPACKET Akuisisi 100% Native dari mobiledev + camera(mobiledev)
        %   Memperbaiki 3 bug besar repo Hazem:
        %     1. Hanya 1x snapshot('immediate') per siklus (tidak ada double-snapshot!)
        %     2. Penyelarasan jam otomatis antara datetime HP (tShot) dan waktu relatif accellog (tAcc)
        %        sehingga selisih jam Windows PC vs Android tidak mengosongkan irisan data IMU!
        %     3. Ring-buffer terbatas dengan periodic flush (bebas memory leak)
            hasMore = true;

            img          = [];
            tShot        = [];
            frameTimeout = false;
            if obj.EnableMobileCamera && ~isempty(obj.MobileCamObj)
                for attempt = 1:2
                    try
                        [img, tShot] = snapshot(obj.MobileCamObj, 'immediate');
                        frameTimeout = false;
                        break;
                    catch ME
                        frameTimeout = true;
                        if attempt == 1
                            pause(0.35);
                        else
                            fprintf('[WARN] Timeout kamera MATLAB Mobile (%s) - pastikan layar HP menyala & app terbuka.\n', ME.message);
                        end
                    end
                end
            end

            accAll = zeros(0, 3); tAccAll = zeros(0, 1);
            gyrAll = zeros(0, 3); tGyrAll = zeros(0, 1);
            magAll = zeros(0, 3);
            lat = []; lon = []; tPos = []; spd = []; crs = []; alt = []; hacc = [];
            try [accAll, tAccAll] = accellog(obj.MobileDevObj); catch, end
            try [gyrAll, tGyrAll] = angvellog(obj.MobileDevObj); catch, end
            try [magAll, ~]       = magfieldlog(obj.MobileDevObj); catch, end
            try [lat, lon, tPos, spd, crs, alt, hacc] = poslog(obj.MobileDevObj); catch, end

            % Tentukan waktu tNow pada basis waktu relatif sensor HP (detik sejak Logging=1)
            if ~isempty(tShot) && isdatetime(tShot)
                if isempty(obj.PhoneClockAnchorDatetime)
                    if ~isempty(tAccAll)
                        obj.PhoneClockAnchorDatetime = tShot - seconds(tAccAll(end));
                    else
                        obj.PhoneClockAnchorDatetime = tShot;
                    end
                end
                tNow = seconds(tShot - obj.PhoneClockAnchorDatetime);
            elseif ~isempty(tAccAll)
                tNow = double(tAccAll(end));
            else
                tNow = toc(obj.StreamStartWallClock);
            end

            tPrev = obj.LastFrameTimestamp;
            if isnan(tPrev), tPrev = max(0, tNow - 0.1); end

            obj.ingestMobileDevLogs(accAll, tAccAll, gyrAll, tGyrAll);
            [accSlice, gyrSlice, tSlice] = obj.sliceIMUWindow(tPrev, tNow);

            latestGPS = obj.buildGPSPacketStruct(lat, lon, tPos, spd, crs, alt, hacc);

            magSlice = zeros(0, 3);
            if ~isempty(magAll)
                magSlice = double(magAll(max(1, end-5):end, :));
            end

            packet = struct( ...
                'Timestamp', tNow, ...
                'Frame', img, ...
                'FrameTimeout', frameTimeout, ...
                'AccelSlice', accSlice, ...
                'GyroSlice', gyrSlice, ...
                'MagSlice', magSlice, ...
                'IMUTimestamps', tSlice, ...
                'LatestGPS', latestGPS, ...
                'GroundTruthPose', [], ...
                'DynamicGTBBox', []);
        end

        function ingestMobileDevLogs(obj, accAll, tAccAll, gyrAll, tGyrAll)
            if size(accAll, 1) > obj.LastAccLogCount
                newIdx = (obj.LastAccLogCount + 1):size(accAll, 1);
                obj.AccelBuffer = obj.appendRingBuffer(obj.AccelBuffer, ...
                    [double(tAccAll(newIdx)) - obj.TimeOffsetSec, double(accAll(newIdx, :))]);
                obj.LastAccLogCount = size(accAll, 1);
            end
            if size(gyrAll, 1) > obj.LastGyroLogCount
                newIdx = (obj.LastGyroLogCount + 1):size(gyrAll, 1);
                obj.GyroBuffer = obj.appendRingBuffer(obj.GyroBuffer, ...
                    [double(tGyrAll(newIdx)) - obj.TimeOffsetSec, double(gyrAll(newIdx, :))]);
                obj.LastGyroLogCount = size(gyrAll, 1);
            end

            if obj.LastAccLogCount > 30000
                discardlogs(obj.MobileDevObj);
                obj.LastAccLogCount  = 0;
                obj.LastGyroLogCount = 0;
            end
        end

        function adjustIntrinsicsToFrame(obj, testImg)
            if isempty(testImg), return; end
            imgSz = [size(testImg, 1), size(testImg, 2)];
            oldSz = obj.Intrinsics.ImageSize;
            if any(oldSz ~= imgSz)
                isRotated90 = (imgSz(1) > imgSz(2)) ~= (oldSz(1) > oldSz(2));
                fl = obj.Intrinsics.FocalLength;
                pp = obj.Intrinsics.PrincipalPoint;
                if isRotated90
                    fl    = [fl(2), fl(1)];
                    pp    = [pp(2), pp(1)];
                    oldSz = [oldSz(2), oldSz(1)];
                end
                % Skalakan panjang fokus secara isotropik agar piksel tetap persegi (fx ~ fy)
                isoScale = max(imgSz) / max(oldSz);
                newFL    = fl * isoScale;
                newPP    = [pp(1) * (imgSz(2) / oldSz(2)), pp(2) * (imgSz(1) / oldSz(1))];
                obj.Intrinsics = cameraIntrinsics(newFL, newPP, imgSz);
            end
        end

        function connectUSBOrVirtualWebcam(obj)
            if (exist('webcam', 'file') > 0) || (exist('webcam', 'class') > 0)
                obj.WebcamObj = webcam(1);
                testImg = snapshot(obj.WebcamObj);
                obj.adjustIntrinsicsToFrame(testImg);
            else
                error('MobileStreamManager:NoWebcamPkg', 'MATLAB Support Package for USB Webcams belum terpasang.');
            end
        end

        function url = normalizeBaseURL(~, rawUrl)
            url = strtrim(char(rawUrl));
            if ~startsWith(url, 'http://') && ~startsWith(url, 'https://')
                url = ['http://', url];
            end
            url = regexprep(url, '/(video|shot\.jpg|sensors\.json)/?$', '');
            if endsWith(url, '/')
                url = url(1:end-1);
            end
        end

        function connectIPCamera(obj, baseUrl)
            videoUrl = [baseUrl, '/video'];
            if (exist('ipcam', 'file') > 0) || (exist('ipcam', 'class') > 0)
                obj.IPCamObj = ipcam(videoUrl);
                obj.UseHTTPShotFallback = false;
                testImg = snapshot(obj.IPCamObj);
            else
                obj.UseHTTPShotFallback = true;
                webOpts = weboptions('Timeout', 4);
                testImg = webread([baseUrl, '/shot.jpg'], webOpts);
            end
            obj.adjustIntrinsicsToFrame(testImg);
        end

        function img = grabSingleIPFrame(obj)
            if ~isempty(obj.WebcamObj)
                img = snapshot(obj.WebcamObj);
            elseif ~obj.UseHTTPShotFallback && ~isempty(obj.IPCamObj)
                img = snapshot(obj.IPCamObj);
            else
                webOpts = weboptions('Timeout', 3);
                img = webread([obj.IPWebcamBaseURL, '/shot.jpg'], webOpts);
            end
        end

        function [packet, hasMore] = readHybridLivePacket(obj)
            hasMore = true;

            % Jika BufferDelaySec > 0, jalankan pipeline Near-Real-Time Sync Buffer (delay <= 5s)
            if ~isempty(obj.SyncBuffer) && obj.BufferDelaySec > 0
                tWaitStart = tic;
                while true
                    img   = obj.grabSingleIPFrame();
                    tWall = toc(obj.StreamStartWallClock);
                    obj.SyncBuffer.pushVideoFrame(img, tWall);

                    accAll = zeros(0, 3); tAccAll = zeros(0, 1);
                    gyrAll = zeros(0, 3); tGyrAll = zeros(0, 1);
                    magAll = zeros(0, 3); tMagAll = zeros(0, 1);
                    lat = []; lon = []; tPos = []; spd = []; crs = []; alt = []; hacc = [];
                    try [accAll, tAccAll] = accellog(obj.MobileDevObj); catch, end
                    try [gyrAll, tGyrAll] = angvellog(obj.MobileDevObj); catch, end
                    try [magAll, tMagAll] = magfieldlog(obj.MobileDevObj); catch, end
                    try [lat, lon, tPos, spd, crs, alt, hacc] = poslog(obj.MobileDevObj); catch, end

                    if size(accAll, 1) > obj.LastAccLogCount
                        nIdx = (obj.LastAccLogCount + 1):size(accAll, 1);
                        obj.SyncBuffer.pushIMUBatch(tAccAll(nIdx), accAll(nIdx, :), [], []);
                        obj.LastAccLogCount = size(accAll, 1);
                    end
                    if size(gyrAll, 1) > obj.LastGyroLogCount
                        nIdx = (obj.LastGyroLogCount + 1):size(gyrAll, 1);
                        obj.SyncBuffer.pushIMUBatch([], [], gyrAll(nIdx, :), [], tGyrAll(nIdx), []);
                        obj.LastGyroLogCount = size(gyrAll, 1);
                    end
                    if ~isempty(magAll) && ~isempty(tMagAll)
                        mTail = max(1, size(magAll, 1) - 10):size(magAll, 1);
                        obj.SyncBuffer.pushIMUBatch([], [], [], magAll(mTail, :), [], tMagAll(mTail));
                    end
                    gpsFix = obj.buildGPSPacketStruct(lat, lon, tPos, spd, crs, alt, hacc);
                    if ~isempty(gpsFix)
                        obj.SyncBuffer.pushGPSFix(gpsFix);
                    end

                    forceNow = (toc(tWaitStart) >= obj.MaxBufferDelaySec);
                    [isReady, packet] = obj.SyncBuffer.popReadyPacket(toc(obj.StreamStartWallClock), forceNow);
                    if isReady
                        return;
                    end
                    pause(0.03);
                end
            end

            img  = obj.grabSingleIPFrame();
            accAll = zeros(0, 3); tAccAll = zeros(0, 1);
            gyrAll = zeros(0, 3); tGyrAll = zeros(0, 1);
            magAll = zeros(0, 3);
            lat = []; lon = []; tPos = []; spd = []; crs = []; alt = []; hacc = [];
            try [accAll, tAccAll] = accellog(obj.MobileDevObj); catch, end
            try [gyrAll, tGyrAll] = angvellog(obj.MobileDevObj); catch, end
            try [magAll, ~]       = magfieldlog(obj.MobileDevObj); catch, end
            try [lat, lon, tPos, spd, crs, alt, hacc] = poslog(obj.MobileDevObj); catch, end

            if ~isempty(tAccAll)
                tNow = double(tAccAll(end)) - obj.TimeOffsetSec;
            else
                tNow = toc(obj.StreamStartWallClock);
            end
            tPrev = obj.LastFrameTimestamp;
            if isnan(tPrev), tPrev = max(0, tNow - 0.05); end

            obj.ingestMobileDevLogs(accAll, tAccAll, gyrAll, tGyrAll);
            [accSlice, gyrSlice, tSlice] = obj.sliceIMUWindow(tPrev, tNow);

            latestGPS = obj.buildGPSPacketStruct(lat, lon, tPos, spd, crs, alt, hacc);

            magSlice = zeros(0, 3);
            if ~isempty(magAll)
                magSlice = double(magAll(max(1, end-5):end, :));
            end

            packet = struct( ...
                'Timestamp', tNow, ...
                'Frame', img, ...
                'FrameTimeout', isempty(img), ...
                'AccelSlice', accSlice, ...
                'GyroSlice', gyrSlice, ...
                'MagSlice', magSlice, ...
                'IMUTimestamps', tSlice, ...
                'LatestGPS', latestGPS, ...
                'GroundTruthPose', [], ...
                'DynamicGTBBox', []);
        end

        function [packet, hasMore] = readIPWebcamLANPacket(obj)
            hasMore = true;
            img  = obj.grabSingleIPFrame();
            tNow = toc(obj.StreamStartWallClock);
            tPrev = obj.LastFrameTimestamp;
            if isnan(tPrev), tPrev = max(0, tNow - 0.05); end

            webOpts = weboptions('Timeout', 2);
            sJson = webread([obj.IPWebcamBaseURL, '/sensors.json'], webOpts);

            [tA, valA] = obj.parseIPWebcamSensorField(sJson, 'accel');
            [tG, valG] = obj.parseIPWebcamSensorField(sJson, 'gyro');
            [~,  valM] = obj.parseIPWebcamSensorField(sJson, 'mag');

            if ~isempty(tA)
                if isempty(obj.AccelBuffer)
                    obj.TimeOffsetSec = tNow - tA(end);
                end
                obj.AccelBuffer = obj.appendRingBuffer(obj.AccelBuffer, [tA + obj.TimeOffsetSec, valA]);
            end
            if ~isempty(tG)
                obj.GyroBuffer = obj.appendRingBuffer(obj.GyroBuffer, [tG + obj.TimeOffsetSec, valG]);
            end

            [accSlice, gyrSlice, tSlice] = obj.sliceIMUWindow(tPrev, tNow);

            latestGPS = [];
            if isfield(sJson, 'gps') && isfield(sJson.gps, 'latitude')
                hacc = 5.0;
                if isfield(sJson.gps, 'accuracy'), hacc = double(sJson.gps.accuracy); end
                alt = 0.0;
                if isfield(sJson.gps, 'altitude'), alt = double(sJson.gps.altitude); end
                latestGPS = struct( ...
                    'Timestamp', tNow, ...
                    'Latitude', double(sJson.gps.latitude), ...
                    'Longitude', double(sJson.gps.longitude), ...
                    'Altitude', alt, ...
                    'HorizAccuracy', hacc);
            end

            packet = struct( ...
                'Timestamp', tNow, ...
                'Frame', img, ...
                'AccelSlice', accSlice, ...
                'GyroSlice', gyrSlice, ...
                'MagSlice', valM, ...
                'IMUTimestamps', tSlice, ...
                'LatestGPS', latestGPS, ...
                'GroundTruthPose', [], ...
                'DynamicGTBBox', []);
        end

        function [packet, hasMore] = readDatasetPacket(obj)
            ds = obj.ActiveDataset;
            obj.CursorIdx = obj.CursorIdx + 1;

            if isfield(ds, 'Frames') && ~isempty(ds.Frames)
                totalSteps = numel(ds.Frames);
                idx = obj.CursorIdx;
                if idx > totalSteps
                    hasMore = false;
                    packet  = struct('Timestamp', NaN);
                    return;
                end
                hasMore = (idx < totalSteps);
                tCurr = ds.FrameTimestamps(idx);
                if idx == 1
                    tPrev = tCurr;
                else
                    tPrev = ds.FrameTimestamps(idx - 1);
                end

                imuMask  = (ds.IMUTimestamps > tPrev) & (ds.IMUTimestamps <= tCurr);
                accSlice = ds.AccelReadings(imuMask, :);
                gyrSlice = ds.GyroReadings(imuMask, :);
                tSlice   = ds.IMUTimestamps(imuMask);
                magSlice = zeros(0, 3);
                if isfield(ds, 'MagReadings') && ~isempty(ds.MagReadings)
                    magSlice = ds.MagReadings(imuMask, :);
                end

                gtPose = [];
                if isfield(ds, 'GroundTruthPoses') && numel(ds.GroundTruthPoses) >= idx
                    gtPose = ds.GroundTruthPoses(idx);
                end
                dynBox = [];
                if isfield(ds, 'DynamicGTBBoxes') && numel(ds.DynamicGTBBoxes) >= idx
                    dynBox = ds.DynamicGTBBoxes{idx};
                end

                latestGPS = [];
                if isfield(ds, 'GPSTimestamps') && ~isempty(ds.GPSTimestamps) && isfield(ds, 'GPSLLA') && ~isempty(ds.GPSLLA)
                    gIdx = find(ds.GPSTimestamps > tPrev & ds.GPSTimestamps <= tCurr, 1, 'last');
                    if ~isempty(gIdx) && (~isfield(ds, 'GPSOutageMask') || ~ds.GPSOutageMask(gIdx))
                        velG = [];
                        if isfield(ds, 'GPSVelocity') && size(ds.GPSVelocity, 1) >= gIdx
                            velG = ds.GPSVelocity(gIdx, :);
                        end
                        latestGPS = struct( ...
                            'Timestamp', ds.GPSTimestamps(gIdx), ...
                            'Latitude', ds.GPSLLA(gIdx, 1), ...
                            'Longitude', ds.GPSLLA(gIdx, 2), ...
                            'Altitude', ds.GPSLLA(gIdx, 3), ...
                            'HorizAccuracy', ds.GPSHorizAccuracy(gIdx), ...
                            'VelocityENU', velG);
                    end
                end

                packet = struct( ...
                    'Timestamp', tCurr, ...
                    'Frame', ds.Frames{idx}, ...
                    'AccelSlice', accSlice, ...
                    'GyroSlice', gyrSlice, ...
                    'MagSlice', magSlice, ...
                    'IMUTimestamps', tSlice, ...
                    'LatestGPS', latestGPS, ...
                    'GroundTruthPose', gtPose, ...
                    'DynamicGTBBox', dynBox);
            else
                totalSteps = numel(ds.GPSTimestamps);
                idx = obj.CursorIdx;
                if idx > totalSteps
                    hasMore = false;
                    packet  = struct('Timestamp', NaN);
                    return;
                end
                hasMore = (idx < totalSteps);
                tCurr = ds.GPSTimestamps(idx);
                tPrev = -Inf;
                if idx > 1, tPrev = ds.GPSTimestamps(idx - 1); end

                imuMask  = (ds.IMUTimestamps > tPrev) & (ds.IMUTimestamps <= tCurr);
                accSlice = ds.AccelReadings(imuMask, :);
                gyrSlice = ds.GyroReadings(imuMask, :);
                magSlice = zeros(0, 3);
                if isfield(ds, 'MagReadings') && ~isempty(ds.MagReadings)
                    magSlice = ds.MagReadings(imuMask, :);
                end
                tSlice   = ds.IMUTimestamps(imuMask);

                latestGPS = [];
                if ~isfield(ds, 'GPSOutageMask') || ~ds.GPSOutageMask(idx)
                    latestGPS = struct( ...
                        'Timestamp', tCurr, ...
                        'Latitude', ds.GPSLLA(idx, 1), ...
                        'Longitude', ds.GPSLLA(idx, 2), ...
                        'Altitude', ds.GPSLLA(idx, 3), ...
                        'HorizAccuracy', ds.GPSHorizAccuracy(idx));
                end

                gtPos = [];
                if isfield(ds, 'GroundTruthENU') && size(ds.GroundTruthENU, 1) >= idx
                    gtPos = ds.GroundTruthENU(idx, :);
                end

                packet = struct( ...
                    'Timestamp', tCurr, ...
                    'Frame', [], ...
                    'AccelSlice', accSlice, ...
                    'GyroSlice', gyrSlice, ...
                    'MagSlice', magSlice, ...
                    'IMUTimestamps', tSlice, ...
                    'LatestGPS', latestGPS, ...
                    'GroundTruthPose', gtPos, ...
                    'DynamicGTBBox', []);
            end
        end

        function buf = appendRingBuffer(obj, buf, newRows)
            if isempty(newRows), return; end
            if ~isempty(buf)
                newRows = newRows(newRows(:, 1) > buf(end, 1), :);
            end
            buf = [buf; newRows];
            if size(buf, 1) > obj.MaxIMUBufferSamples
                buf = buf(end - obj.MaxIMUBufferSamples + 1 : end, :);
            end
        end

        function [accSlice, gyrSlice, tSlice] = sliceIMUWindow(obj, tPrev, tNow)
            accSub = obj.AccelBuffer(obj.AccelBuffer(:, 1) > tPrev & obj.AccelBuffer(:, 1) <= tNow, :);
            if isempty(accSub) || isempty(obj.GyroBuffer)
                accSlice = zeros(0, 3);
                gyrSlice = zeros(0, 3);
                tSlice   = zeros(0, 1);
                return;
            end
            tSlice   = accSub(:, 1);
            accSlice = accSub(:, 2:4);
            if size(obj.GyroBuffer, 1) >= 2
                % Interpolasi eksak ke timestamp Accelerometer (mengatasi beda jumlah sampel accellog vs angvellog!)
                gyrSlice = interp1(obj.GyroBuffer(:, 1), obj.GyroBuffer(:, 2:4), tSlice, 'linear', 'extrap');
            else
                gyrSlice = repmat(obj.GyroBuffer(1, 2:4), numel(tSlice), 1);
            end
        end

        function latestGPS = buildGPSPacketStruct(~, lat, lon, tPos, spd, crs, alt, hacc)
            latestGPS = [];
            if isempty(lat)
                return;
            end
            spdVal = NaN;
            if ~isempty(spd), spdVal = double(spd(end)); end
            crsVal = NaN;
            if ~isempty(crs), crsVal = double(crs(end)); end
            velENU = [];
            if isfinite(spdVal) && spdVal >= 0 && isfinite(crsVal)
                velENU = [spdVal * sin(deg2rad(crsVal)), spdVal * cos(deg2rad(crsVal)), 0.0];
            elseif isfinite(spdVal) && spdVal < 0.25
                velENU = [0.0, 0.0, 0.0];
            end
            haccVal = 5.0;
            if ~isempty(hacc) && isfinite(hacc(end)), haccVal = double(hacc(end)); end
            altVal = 0.0;
            if ~isempty(alt) && isfinite(alt(end)), altVal = double(alt(end)); end
            latestGPS = struct( ...
                'Timestamp', double(tPos(end)), ...
                'Latitude', double(lat(end)), ...
                'Longitude', double(lon(end)), ...
                'Altitude', altVal, ...
                'HorizAccuracy', haccVal, ...
                'SpeedMPS', spdVal, ...
                'CourseDeg', crsVal, ...
                'VelocityENU', velENU);
        end

        function [tSec, vals] = parseIPWebcamSensorField(~, sJson, fieldName)
            tSec = zeros(0, 1);
            vals = zeros(0, 3);
            if ~isfield(sJson, fieldName) || ~isfield(sJson.(fieldName), 'data')
                return;
            end
            raw = sJson.(fieldName).data;
            if iscell(raw)
                n = numel(raw);
                tSec = zeros(n, 1);
                vals = zeros(n, 3);
                for i = 1:n
                    entry = raw{i};
                    if iscell(entry) && numel(entry) >= 2
                        tSec(i) = double(entry{1}) * 1e-3;
                        v = double(entry{2}(:)');
                        vals(i, 1:min(3, numel(v))) = v(1:min(3, numel(v)));
                    end
                end
            end
        end
    end
end
