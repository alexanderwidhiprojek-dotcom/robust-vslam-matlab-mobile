classdef NearRealTimeSyncBuffer < handle
%NEARREALTIMESYNCBUFFER Buffer Sinkronisasi Near-Real-Time (Delay <= 5 Detik)
%   Menyelesaikan ketimpangan latensi antara:
%     - Video Kamera Lokal ber-FPS tinggi (20-30 FPS via Wi-Fi LAN / USB, delay ~30 ms)
%     - Sensor IMU 100 Hz + Kompas 50 Hz + GPS dari MATLAB Mobile Cloud (delay ~1.5-3.5 s)
%
%   Cara kerja:
%     1. Frame video yang masuk ditahan sementara dalam antrean FIFO selama
%        TargetDelaySec (default 2.5 s, batas keras MaxDelaySec <= 5.0 s).
%     2. Selama jeda singkat tersebut, paket IMU & GPS dari MathWorks Cloud sempat
%        tiba dan diurutkan pada sumbu waktu yang sama (dikoreksi TimeOffsetSec).
%     3. Saat frame dikeluarkan (popReadyPacket), data Gyroscope & Magnetometer
%        diinterpolasi tepat ke timestamp Accelerometer pada jendela (tPrev, tFrame],
%        menghasilkan aliran paket VSLAM/ES-EKF 20-30 FPS yang mulus & sinkron!

    properties
        TargetDelaySec double = 2.5         % Jeda buffer target (detik)
        MaxDelaySec double = 5.0            % Batas keras maksimum latensi near-real-time (detik)
        TimeOffsetSec double = 0.0          % Offset jam dt = t_imu - t_cam (detik)
        MaxIMUSamples double = 20000        % Kapasitas ring-buffer (~200 detik @ 100 Hz)
        MaxQueuedFrames double = 300        % Maksimum antrean frame (~10 detik @ 30 FPS)
    end

    properties (SetAccess = private)
        FrameQueue cell = {}                % Cell Nx2: {frameImg, tFrameSec}
        AccelBuf double = zeros(0, 4)       % [tAligned, ax, ay, az]
        GyroBuf double  = zeros(0, 4)       % [tAligned, gx, gy, gz]
        MagBuf double   = zeros(0, 4)       % [tAligned, mx, my, mz]
        GPSQueue cell   = {}                % Cell array struct GPS

        LastEmittedFrameTime double = NaN
        LastEmittedGPSTime double   = -Inf
        LastEmittedDelaySec double  = 0.0
        EmittedFrameCount double    = 0
        SyncedPacketCount double    = 0
    end

    methods
        function obj = NearRealTimeSyncBuffer(targetDelaySec, maxDelaySec)
            if nargin >= 1 && ~isempty(targetDelaySec)
                obj.TargetDelaySec = max(0.0, double(targetDelaySec));
            end
            if nargin >= 2 && ~isempty(maxDelaySec)
                obj.MaxDelaySec = max(obj.TargetDelaySec, double(maxDelaySec));
            end
            obj.reset();
        end

        function reset(obj)
            obj.FrameQueue           = cell(0, 2);
            obj.AccelBuf             = zeros(0, 4);
            obj.GyroBuf              = zeros(0, 4);
            obj.MagBuf               = zeros(0, 4);
            obj.GPSQueue             = {};
            obj.LastEmittedFrameTime = NaN;
            obj.LastEmittedGPSTime   = -Inf;
            obj.LastEmittedDelaySec  = 0.0;
            obj.EmittedFrameCount    = 0;
            obj.SyncedPacketCount    = 0;
        end

        function nQueued = getQueuedFrameCount(obj)
            nQueued = size(obj.FrameQueue, 1);
        end

        function pushVideoFrame(obj, frameImg, frameTimestampSec)
            if isempty(frameImg) || ~isfinite(frameTimestampSec)
                return;
            end
            obj.FrameQueue(end+1, :) = {frameImg, double(frameTimestampSec)};
            if size(obj.FrameQueue, 1) > obj.MaxQueuedFrames
                obj.FrameQueue(1, :) = [];
            end
        end

        function pushIMUBatch(obj, tImuSec, accelNx3, gyroNx3, magNx3, tGyrSec, tMagSec)
        %PUSHIMUBATCH Menambahkan batch sampel IMU/Mag dari MATLAB Mobile Cloud
            if ~isempty(tImuSec) && ~isempty(accelNx3)
                nA = min(numel(tImuSec), size(accelNx3, 1));
                tA = double(tImuSec(1:nA)) - obj.TimeOffsetSec;
                obj.AccelBuf = obj.appendSortedUnique(obj.AccelBuf, [tA(:), double(accelNx3(1:nA, 1:3))]);
            end

            if nargin >= 4 && ~isempty(gyroNx3)
                if nargin < 6 || isempty(tGyrSec)
                    tGRaw = tImuSec;
                else
                    tGRaw = tGyrSec;
                end
                if ~isempty(tGRaw)
                    nG = min(numel(tGRaw), size(gyroNx3, 1));
                    tG = double(tGRaw(1:nG)) - obj.TimeOffsetSec;
                    obj.GyroBuf = obj.appendSortedUnique(obj.GyroBuf, [tG(:), double(gyroNx3(1:nG, 1:3))]);
                end
            end

            if nargin >= 5 && ~isempty(magNx3)
                if nargin < 7 || isempty(tMagSec)
                    tMRaw = tImuSec;
                else
                    tMRaw = tMagSec;
                end
                if ~isempty(tMRaw)
                    nM = min(numel(tMRaw), size(magNx3, 1));
                    tM = double(tMRaw(1:nM)) - obj.TimeOffsetSec;
                    obj.MagBuf = obj.appendSortedUnique(obj.MagBuf, [tM(:), double(magNx3(1:nM, 1:3))]);
                end
            end
        end

        function pushGPSFix(obj, gpsStruct)
            if isempty(gpsStruct) || ~isstruct(gpsStruct) || ~isfield(gpsStruct, 'Timestamp')
                return;
            end
            g = gpsStruct;
            g.Timestamp = double(g.Timestamp) - obj.TimeOffsetSec;
            if isempty(obj.GPSQueue) || g.Timestamp > obj.GPSQueue{end}.Timestamp
                obj.GPSQueue{end+1, 1} = g;
                if numel(obj.GPSQueue) > 500
                    obj.GPSQueue(1) = [];
                end
            end
        end

        function [isReady, packet] = popReadyPacket(obj, currentClockSec, forceFlush)
        %POPREADYPACKET Mengeluarkan 1 paket sinkron bila delay buffer terpenuhi atau MaxDelaySec tercapai
            if nargin < 3 || isempty(forceFlush)
                forceFlush = false;
            end
            isReady = false;
            packet  = struct('Timestamp', NaN);

            if isempty(obj.FrameQueue)
                return;
            end

            tFrame = obj.FrameQueue{1, 2};
            ageSec = double(currentClockSec) - tFrame;

            latestIMU = -Inf;
            if ~isempty(obj.AccelBuf)
                latestIMU = obj.AccelBuf(end, 1);
            end
            if ~isempty(obj.GyroBuf)
                latestIMU = min(latestIMU, obj.GyroBuf(end, 1));
            end

            imuCaughtUp    = (latestIMU >= tFrame - 0.025);
            delaySatisfied = (ageSec >= obj.TargetDelaySec) && imuCaughtUp;
            hardCapReached = (ageSec >= obj.MaxDelaySec);

            if ~(forceFlush || delaySatisfied || hardCapReached)
                return;
            end

            img = obj.FrameQueue{1, 1};
            obj.FrameQueue(1, :) = [];

            tPrev = obj.LastEmittedFrameTime;
            if isnan(tPrev)
                tPrev = tFrame - 0.04;
            end

            [accSlice, gyrSlice, magSlice, tSlice] = obj.extractInterpolatedIMUSlice(tPrev, tFrame);

            latestGPS = [];
            keepMask  = true(numel(obj.GPSQueue), 1);
            for k = 1:numel(obj.GPSQueue)
                g = obj.GPSQueue{k};
                if g.Timestamp <= tFrame + 0.05
                    if g.Timestamp > obj.LastEmittedGPSTime
                        latestGPS = g;
                        obj.LastEmittedGPSTime = g.Timestamp;
                    end
                    keepMask(k) = false;
                end
            end
            obj.GPSQueue = obj.GPSQueue(keepMask);

            % Pangkas sampel IMU lama (> 2 detik sebelum tPrev) agar memori tetap ringan
            tTrim = tPrev - 2.0;
            if ~isempty(obj.AccelBuf)
                obj.AccelBuf = obj.AccelBuf(obj.AccelBuf(:, 1) >= tTrim, :);
            end
            if ~isempty(obj.GyroBuf)
                obj.GyroBuf = obj.GyroBuf(obj.GyroBuf(:, 1) >= tTrim, :);
            end
            if ~isempty(obj.MagBuf)
                obj.MagBuf = obj.MagBuf(obj.MagBuf(:, 1) >= tTrim, :);
            end

            obj.LastEmittedFrameTime = tFrame;
            obj.LastEmittedDelaySec  = max(0.0, ageSec);
            obj.EmittedFrameCount    = obj.EmittedFrameCount + 1;
            if ~isempty(tSlice)
                obj.SyncedPacketCount = obj.SyncedPacketCount + 1;
            end

            packet = struct( ...
                'Timestamp', tFrame, ...
                'Frame', img, ...
                'FrameTimeout', false, ...
                'BufferLatencySec', obj.LastEmittedDelaySec, ...
                'AccelSlice', accSlice, ...
                'GyroSlice', gyrSlice, ...
                'MagSlice', magSlice, ...
                'IMUTimestamps', tSlice, ...
                'LatestGPS', latestGPS, ...
                'GroundTruthPose', [], ...
                'DynamicGTBBox', []);
            isReady = true;
        end
    end

    methods (Access = private)
        function buf = appendSortedUnique(obj, buf, newRows)
            if isempty(newRows), return; end
            valid = all(isfinite(newRows), 2);
            newRows = newRows(valid, :);
            if isempty(newRows), return; end

            combined = [buf; newRows];
            [~, ord] = sort(combined(:, 1));
            combined = combined(ord, :);
            keep = [true; diff(combined(:, 1)) > 1e-6];
            buf  = combined(keep, :);

            if size(buf, 1) > obj.MaxIMUSamples
                buf = buf(end - obj.MaxIMUSamples + 1 : end, :);
            end
        end

        function [accSlice, gyrSlice, magSlice, tSlice] = extractInterpolatedIMUSlice(obj, tPrev, tNow)
            accSlice = zeros(0, 3);
            gyrSlice = zeros(0, 3);
            magSlice = zeros(0, 3);
            tSlice   = zeros(0, 1);

            if isempty(obj.AccelBuf)
                return;
            end
            maskA = (obj.AccelBuf(:, 1) > tPrev) & (obj.AccelBuf(:, 1) <= tNow);
            if ~any(maskA)
                return;
            end

            tSlice   = obj.AccelBuf(maskA, 1);
            accSlice = obj.AccelBuf(maskA, 2:4);
            nS       = numel(tSlice);

            if size(obj.GyroBuf, 1) >= 2
                gyrSlice = interp1(obj.GyroBuf(:, 1), obj.GyroBuf(:, 2:4), tSlice, 'linear', 'extrap');
            elseif size(obj.GyroBuf, 1) == 1
                gyrSlice = repmat(obj.GyroBuf(1, 2:4), nS, 1);
            else
                gyrSlice = zeros(nS, 3);
            end

            if size(obj.MagBuf, 1) >= 2
                magSlice = interp1(obj.MagBuf(:, 1), obj.MagBuf(:, 2:4), tSlice, 'linear', 'extrap');
            elseif size(obj.MagBuf, 1) == 1
                magSlice = repmat(obj.MagBuf(1, 2:4), nS, 1);
            end
        end
    end
end
