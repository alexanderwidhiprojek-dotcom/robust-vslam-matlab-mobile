classdef SessionRecorder < handle
%SESSIONRECORDER Perekam Sesi Streaming & Ekspor Format Standar EuRoC MAV
%   Menyimpan stream live dari Android (Frame + IMU + GPS) ke file .mat
%   untuk fitur Offline Replay, serta mengekspor ke struktur direktori
%   standar benchmark SLAM (EuRoC MAV: cam0/, imu0/, gps0/) dengan konversi
%   timestamp uint64 nanodetik yang presisi (memperbaiki bug satuan detik vs
%   nanodetik pada repo jayanthp101).

    properties (SetAccess = private)
        Frames cell = {}
        FrameTimestamps double = zeros(0, 1)
        IMUTimestamps double   = zeros(0, 1)
        AccelReadings double   = zeros(0, 3)
        GyroReadings double    = zeros(0, 3)
        MagReadings double     = zeros(0, 3)
        GPSTimestamps double   = zeros(0, 1)
        GPSLLA double          = zeros(0, 3)
        GPSHorizAccuracy double = zeros(0, 1)
        Intrinsics = []
        IsRecording logical = false
    end

    methods
        function startRecording(obj, intrinsicsObj)
            obj.reset();
            if nargin >= 2
                obj.Intrinsics = intrinsicsObj;
            end
            obj.IsRecording = true;
        end

        function stopRecording(obj)
            obj.IsRecording = false;
        end

        function reset(obj)
            obj.Frames           = {};
            obj.FrameTimestamps  = zeros(0, 1);
            obj.IMUTimestamps    = zeros(0, 1);
            obj.AccelReadings    = zeros(0, 3);
            obj.GyroReadings     = zeros(0, 3);
            obj.MagReadings      = zeros(0, 3);
            obj.GPSTimestamps    = zeros(0, 1);
            obj.GPSLLA           = zeros(0, 3);
            obj.GPSHorizAccuracy = zeros(0, 1);
            obj.IsRecording      = false;
        end

        function appendPacket(obj, packet)
            if ~obj.IsRecording || isempty(packet) || isnan(packet.Timestamp)
                return;
            end
            if ~isempty(packet.Frame)
                obj.Frames{end+1, 1}          = packet.Frame;
                obj.FrameTimestamps(end+1, 1) = packet.Timestamp;
            end
            if ~isempty(packet.IMUTimestamps)
                n = numel(packet.IMUTimestamps);
                obj.IMUTimestamps = [obj.IMUTimestamps; packet.IMUTimestamps(:)];
                obj.AccelReadings = [obj.AccelReadings; packet.AccelSlice(1:n, :)];
                obj.GyroReadings  = [obj.GyroReadings;  packet.GyroSlice(1:n, :)];
                if size(packet.MagSlice, 1) == n
                    obj.MagReadings = [obj.MagReadings; packet.MagSlice];
                end
            end
            if ~isempty(packet.LatestGPS)
                g = packet.LatestGPS;
                if isempty(obj.GPSTimestamps) || g.Timestamp > obj.GPSTimestamps(end)
                    obj.GPSTimestamps(end+1, 1)    = g.Timestamp;
                    obj.GPSLLA(end+1, :)           = [g.Latitude, g.Longitude, g.Altitude];
                    obj.GPSHorizAccuracy(end+1, 1) = g.HorizAccuracy;
                end
            end
        end

        function sessionData = toStruct(obj)
            sessionData = struct();
            sessionData.Type             = 'recorded_session';
            sessionData.RecordedAt       = char(datetime('now', 'Format', 'yyyy-MM-dd HH:mm:ss'));
            sessionData.Intrinsics       = obj.Intrinsics;
            sessionData.Frames           = obj.Frames;
            sessionData.FrameTimestamps  = obj.FrameTimestamps;
            sessionData.IMUTimestamps    = obj.IMUTimestamps;
            sessionData.AccelReadings    = obj.AccelReadings;
            sessionData.GyroReadings     = obj.GyroReadings;
            sessionData.MagReadings      = obj.MagReadings;
            sessionData.GPSTimestamps    = obj.GPSTimestamps;
            sessionData.GPSLLA           = obj.GPSLLA;
            sessionData.GPSHorizAccuracy = obj.GPSHorizAccuracy;
        end

        function filePath = saveSession(obj, outputFilePath)
            sessionData = obj.toStruct(); %#ok<NASGU>
            [dirPath, ~, ~] = fileparts(outputFilePath);
            if ~isempty(dirPath) && ~isfolder(dirPath)
                mkdir(dirPath);
            end
            save(outputFilePath, 'sessionData', '-v7.3');
            filePath = outputFilePath;
        end

        function exportInfo = exportToEuRoCFolder(obj, rootFolder, datasetStruct)
        %EXPORTTOEUROCFOLDER Mengekspor sesi ke format standar EuRoC MAV (nanodetik uint64!)
            if nargin >= 3 && ~isempty(datasetStruct)
                ds = datasetStruct;
            else
                ds = obj.toStruct();
            end

            camDataDir = fullfile(rootFolder, 'cam0', 'data');
            imuDir     = fullfile(rootFolder, 'imu0');
            gpsDir     = fullfile(rootFolder, 'gps0');
            % Bersihkan file gambar lama agar frame dari sesi sebelumnya tidak tercampur!
            if isfolder(camDataDir)
                delete(fullfile(camDataDir, '*.png'));
            else
                mkdir(camDataDir);
            end
            if ~isfolder(imuDir), mkdir(imuDir); end
            if ~isfolder(gpsDir), mkdir(gpsDir); end

            % Epoch dasar (nanodetik Unix realistis agar kompatibel ORB-SLAM3 / VINS)
            baseEpochNs = uint64(1700000000) * uint64(1000000000);

            % 1. Tulis gambar & cam0/data.csv
            camCsvPath = fullfile(rootFolder, 'cam0', 'data.csv');
            fidCam = fopen(camCsvPath, 'w');
            fprintf(fidCam, '#timestamp [ns],filename\n');
            nFrames = numel(ds.Frames);
            for i = 1:nFrames
                tsNs = baseEpochNs + uint64(round(ds.FrameTimestamps(i) * 1e9));
                imgName = sprintf('%019s.png', num2str(tsNs));
                imwrite(ds.Frames{i}, fullfile(camDataDir, imgName));
                fprintf(fidCam, '%s,%s\n', num2str(tsNs), imgName);
            end
            fclose(fidCam);

            % 2. Tulis imu0/data.csv (Format EuRoC: timestamp [ns], wx, wy, wz, ax, ay, az)
            imuCsvPath = fullfile(imuDir, 'data.csv');
            fidImu = fopen(imuCsvPath, 'w');
            fprintf(fidImu, '#timestamp [ns],w_RS_S_x [rad s^-1],w_RS_S_y [rad s^-1],w_RS_S_z [rad s^-1],a_RS_S_x [m s^-2],a_RS_S_y [m s^-2],a_RS_S_z [m s^-2]\n');
            nImu = numel(ds.IMUTimestamps);
            for k = 1:nImu
                tsNs = baseEpochNs + uint64(round(ds.IMUTimestamps(k) * 1e9));
                fprintf(fidImu, '%s,%.8f,%.8f,%.8f,%.8f,%.8f,%.8f\n', ...
                    num2str(tsNs), ...
                    ds.GyroReadings(k, 1), ds.GyroReadings(k, 2), ds.GyroReadings(k, 3), ...
                    ds.AccelReadings(k, 1), ds.AccelReadings(k, 2), ds.AccelReadings(k, 3));
            end
            fclose(fidImu);

            % 3. Tulis gps0/data.csv jika tersedia
            gpsCsvPath = fullfile(gpsDir, 'data.csv');
            nGps = 0;
            if isfield(ds, 'GPSTimestamps') && ~isempty(ds.GPSTimestamps)
                fidGps = fopen(gpsCsvPath, 'w');
                fprintf(fidGps, '#timestamp [ns],latitude [deg],longitude [deg],altitude [m],horiz_accuracy [m]\n');
                nGps = numel(ds.GPSTimestamps);
                for g = 1:nGps
                    tsNs = baseEpochNs + uint64(round(ds.GPSTimestamps(g) * 1e9));
                    fprintf(fidGps, '%s,%.8f,%.8f,%.3f,%.3f\n', ...
                        num2str(tsNs), ds.GPSLLA(g, 1), ds.GPSLLA(g, 2), ds.GPSLLA(g, 3), ds.GPSHorizAccuracy(g));
                end
                fclose(fidGps);
            end

            exportInfo = struct( ...
                'RootFolder', rootFolder, ...
                'NumFrames', nFrames, ...
                'NumIMUSamples', nImu, ...
                'NumGPSSamples', nGps, ...
                'CamCSV', camCsvPath, ...
                'IMUCSV', imuCsvPath);
        end
    end
end
