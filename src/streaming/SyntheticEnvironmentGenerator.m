classdef SyntheticEnvironmentGenerator < handle
%SYNTHETICENVIRONMENTGENERATOR Generator Lingkungan 3D Indoor & Outdoor Realistis
%   Menghasilkan:
%     1. Dataset Indoor 3D Multi-Kedalaman (4 dinding bertekstur + lantai +
%        kolom/meja 3D penuh di tengah untuk paralaks non-koplanar kuat) +
%        objek dinamis bergerak (pejalan kaki) + IMU 100 Hz tersinkron.
%     2. Dataset Kalibrasi IMU 6-Posisi (IEEE Tumble: +Z,-Z,+X,-X,+Y,-Y) dan
%        1-Posisi untuk verifikasi observabilitas bias 3-sumbu & Allan Variance.
%     3. Dataset Eksitasi Sinkronisasi Waktu (Time-Offset) Kamera-IMU dengan
%        delay buatan yang diketahui untuk pengujian cross-correlation.
%     4. Dataset Outdoor GPS + IMU + Magnetometer (termasuk deklinasi magnetik,
%        hard-iron offset, multipath, ZUPT halus C^2, & 14s GPS tunnel outage).

    properties (SetAccess = private)
        Intrinsics          % cameraIntrinsics (640x480)
        ImageSize = [480, 640]
        RoomBounds = [-3.0, 3.0; -3.0, 3.0; 0.0, 2.8]
        Landmarks3D         % Nx3 titik referensi permukaan ruangan (hanya untuk visualisasi/evaluasi)
        WallTextures cell   % 6 tekstur unik resolusi tinggi
        RayDirsCam          % (H*W)x3 sinar kamera pinhole terprekomputasi
    end

    methods
        function obj = SyntheticEnvironmentGenerator(seed)
            if nargin < 1
                seed = 42;
            end
            rng(seed);
            obj.Intrinsics = cameraIntrinsics([525.0, 525.0], [320.0, 240.0], obj.ImageSize);
            obj.buildTexturedRoom();
        end

        function dataset = generateIndoorDataset(obj, numFrames, fps, includeDynamicObject, startAngleRad, arcRadians)
        %GENERATEINDOORDATASET Membuat dataset Indoor VSLAM dengan paralaks 3D kuat (inward orbit)
            if nargin < 2 || isempty(numFrames),            numFrames = 140;         end
            if nargin < 3 || isempty(fps),                  fps = 20;                end
            if nargin < 4 || isempty(includeDynamicObject), includeDynamicObject = true; end
            if nargin < 5 || isempty(startAngleRad),        startAngleRad = 0.0;     end
            if nargin < 6 || isempty(arcRadians),           arcRadians = 2*pi*1.05;  end

            imuRate = 100;
            dtCam   = 1.0 / fps;
            dtImu   = 1.0 / imuRate;
            tTotal  = (numFrames - 1) * dtCam;

            tImu = (0:dtImu:tTotal)';
            tCam = (0:dtCam:tTotal)';

            [posImu, ~, accWorld, eulImu, rotMatsImu, angVelBody] = ...
                obj.computeIndoorKinematics(tImu, tTotal, startAngleRad, arcRadians);

            % Pembacaan IMU pada frame body (= frame kamera pada dataset sintetis)
            gWorld        = [0; 0; 9.80665];
            trueGyroBias  = [0.012, -0.008, 0.005];
            trueAccelBias = [0.045, -0.030, 0.025];
            gyroNoiseStd  = 0.0025;
            accelNoiseStd = 0.020;

            nImu = numel(tImu);
            accelBody = zeros(nImu, 3);
            gyroBody  = zeros(nImu, 3);
            for k = 1:nImu
                R_wb  = rotMatsImu(:, :, k);
                fBody = R_wb' * (accWorld(k, :)' + gWorld);
                accelBody(k, :) = fBody' + trueAccelBias + accelNoiseStd * randn(1, 3);
                gyroBody(k, :)  = angVelBody(k, :) + trueGyroBias + gyroNoiseStd * randn(1, 3);
            end

            frames        = cell(numFrames, 1);
            gtPoses       = repmat(rigidtform3d, numFrames, 1);
            gtPositions   = zeros(numFrames, 3);
            dynamicBBoxes = cell(numFrames, 1);

            dynStart = round(numFrames * 0.22);
            dynEnd   = round(numFrames * 0.52);

            for f = 1:numFrames
                [~, idxImu] = min(abs(tImu - tCam(f)));
                R_wc = rotMatsImu(:, :, idxImu);
                t_wc = posImu(idxImu, :);
                gtPoses(f)        = rigidtform3d(R_wc, t_wc);
                gtPositions(f, :) = t_wc;

                dynActive = includeDynamicObject && (f >= dynStart && f <= dynEnd);
                [img, bbox] = obj.renderRoomFrame(R_wc, t_wc, f, dynStart, dynEnd, dynActive);
                frames{f}        = img;
                dynamicBBoxes{f} = bbox;
            end

            dataset = struct();
            dataset.Type              = 'indoor_vslam';
            dataset.Intrinsics        = obj.Intrinsics;
            dataset.FPS               = fps;
            dataset.IMUSampleRate     = imuRate;
            dataset.FrameTimestamps   = tCam;
            dataset.Frames            = frames;
            dataset.DynamicGTBBoxes   = dynamicBBoxes;
            dataset.IMUTimestamps     = tImu;
            dataset.AccelReadings     = accelBody;
            dataset.GyroReadings      = gyroBody;
            dataset.GroundTruthPoses  = gtPoses;
            dataset.GroundTruthPos    = gtPositions;
            dataset.GroundTruthEuler  = eulImu;
            dataset.RoomBounds        = obj.RoomBounds;
            dataset.Landmarks3D       = obj.Landmarks3D;
            dataset.TrueGyroBias      = trueGyroBias;
            dataset.TrueAccelBias     = trueAccelBias;
        end

        function dataset = generateTimeSyncExcitationDataset(obj, numFrames, fps, trueDelaySec)
        %GENERATETIMESYNCEXCITATIONDATASET Gerakan goyangan multi-frekuensi dengan delay kamera-IMU terukur
        %   t_imu_measured = t_cam + trueDelaySec (delay positif = timestamp IMU tertinggal/bergeser +delay)
            if nargin < 2 || isempty(numFrames),    numFrames = 90;    end
            if nargin < 3 || isempty(fps),          fps = 25;          end
            if nargin < 4 || isempty(trueDelaySec), trueDelaySec = 0.0; end

            imuRate = 100;
            dtCam   = 1.0 / fps;
            dtImu   = 1.0 / imuRate;
            tTotal  = (numFrames - 1) * dtCam;
            tCam    = (0:dtCam:tTotal)';
            tImu    = (0:dtImu:tTotal)';

            % Gerakan eksitasi rotasi aperiodik kaya frekuensi (amplop modulasi mencegah aliasing periodik pada lag > 1s!)
            envFn   = @(t) (0.30 + 0.70 * exp(-0.5 * ((t - 0.42 * max(tTotal, 1.0)) / (0.24 * max(tTotal, 1.0))).^2));
            yawFn   = @(t) envFn(t) .* (0.24 * sin(2*pi*0.43*t) + 0.16 * sin(2*pi*1.13*t + 0.7));
            pitchFn = @(t) envFn(t) .* (0.17 * sin(2*pi*0.67*t + 0.4) + 0.10 * cos(2*pi*1.47*t));

            basePos = [1.85, 0.0, 1.35];
            % Kamera menghadap ke pusat ruangan (-X dunia)
            R_base  = [0, 0, -1; 1, 0, 0; 0, -1, 0];

            nImu = numel(tImu);
            rotImu = zeros(3, 3, nImu);
            for k = 1:nImu
                % Evaluasi rotasi fisik pada waktu (tImu - trueDelaySec) sehingga sinyal gyro bergeser +trueDelaySec
                tPhys = tImu(k) - trueDelaySec;
                R_d   = eul2rotm([yawFn(tPhys), pitchFn(tPhys), 0], 'ZYX');
                rotImu(:, :, k) = R_base * R_d;
            end

            gyroBody = zeros(nImu, 3);
            for k = 2:nImu
                dR = rotImu(:, :, k-1)' * rotImu(:, :, k);
                ax = rotm2axang(dR);
                gyroBody(k, :) = (ax(1:3) * ax(4)) / dtImu + 0.002 * randn(1, 3);
            end
            gyroBody(1, :) = gyroBody(2, :);

            frames = cell(numFrames, 1);
            for f = 1:numFrames
                tPhys = tCam(f);
                R_d   = eul2rotm([yawFn(tPhys), pitchFn(tPhys), 0], 'ZYX');
                R_wc  = R_base * R_d;
                [frames{f}, ~] = obj.renderRoomFrame(R_wc, basePos, f, 1, 1, false);
            end

            dataset = struct( ...
                'Intrinsics', obj.Intrinsics, ...
                'Frames', {frames}, ...
                'FrameTimestamps', tCam, ...
                'GyroReadings', gyroBody, ...
                'IMUTimestamps', tImu, ...
                'TrueDelaySec', trueDelaySec);
        end

        function dataset = generateOutdoorDataset(obj, durationSec, imuRate, gpsRate, options)
        %GENERATEOUTDOORDATASET Dataset Outdoor GPS + IMU + Magnetometer (Declination + Hard-Iron + Outage)
            if nargin < 2 || isempty(durationSec), durationSec = 100; end
            if nargin < 3 || isempty(imuRate),     imuRate = 100;     end
            if nargin < 4 || isempty(gpsRate),     gpsRate = 1;       end
            if nargin < 5 || ~isstruct(options),   options = struct(); end
            if ~isfield(options, 'DeclinationDeg'), options.DeclinationDeg = 8.5; end
            if ~isfield(options, 'HardIronUT'),     options.HardIronUT = [4.2, -3.1, 2.6]; end
            [~] = obj; %#ok<VUNUS>

            dtImu = 1.0 / imuRate;
            tImu  = (0:dtImu:durationSec)';
            nImu  = numel(tImu);

            refLLA = [-7.9524, 112.6137, 460.0]; % Area kampus Malang (UB)

            % Profil laju waktu C^2 halus menuju fase diam ZUPT pada t in [46, 52]
            alpha = ones(nImu, 1);
            for k = 1:nImu
                t = tImu(k);
                if t > 43 && t < 46
                    alpha(k) = 0.5 * (1 + cos(pi * (t - 43) / 3.0));
                elseif t >= 46 && t <= 52
                    alpha(k) = 0.0;
                elseif t > 52 && t < 55
                    alpha(k) = 0.5 * (1 - cos(pi * (t - 52) / 3.0));
                end
            end
            tauVec = cumtrapz(tImu, alpha);

            w = 2 * pi / 85;
            posENU = [42 * sin(w * tauVec), ...
                      28 * sin(2 * w * tauVec), ...
                      1.8 * sin(w * tauVec)];

            velENU = [gradient(posENU(:, 1), dtImu), ...
                      gradient(posENU(:, 2), dtImu), ...
                      gradient(posENU(:, 3), dtImu)];
            velENU(tImu >= 46.2 & tImu <= 51.8, :) = 0;

            accENU = [gradient(velENU(:, 1), dtImu), ...
                      gradient(velENU(:, 2), dtImu), ...
                      gradient(velENU(:, 3), dtImu)];
            accENU(tImu >= 46.4 & tImu <= 51.6, :) = 0;

            yaw   = zeros(nImu, 1);
            pitch = zeros(nImu, 1);
            roll  = 0.06 * sin(2 * w * tauVec) .* alpha;
            for k = 1:nImu
                spdHoriz = hypot(velENU(k, 1), velENU(k, 2));
                if spdHoriz > 0.08
                    yaw(k)   = atan2(velENU(k, 2), velENU(k, 1));
                    pitch(k) = atan2(velENU(k, 3), max(0.5, spdHoriz));
                elseif k > 1
                    yaw(k)   = yaw(k-1);
                    pitch(k) = pitch(k-1) * 0.95;
                end
            end

            % Medan magnet bumi realistis dengan DEKLINASI + distorsi HARD-IRON pada HP!
            gENU = [0; 0; 9.80665];
            decRad = deg2rad(options.DeclinationDeg);
            % Deklinasi positif = Utara Magnetik bergeser ke Timur sebesar decRad dari Utara Geografis (+Y ENU)
            magField = [24.0 * sin(decRad); 24.0 * cos(decRad); -32.0];
            hardIron = options.HardIronUT(:)';

            gyroBias  = [0.008, -0.006, 0.004];
            accelBias = [0.035, -0.025, 0.020];

            accelBody = zeros(nImu, 3);
            gyroBody  = zeros(nImu, 3);
            magBody   = zeros(nImu, 3);
            gtQuat    = zeros(nImu, 4);
            rotAll    = zeros(3, 3, nImu);

            for k = 1:nImu
                R_wb = eul2rotm([yaw(k), pitch(k), roll(k)], 'ZYX');
                rotAll(:, :, k) = R_wb;
                gtQuat(k, :)    = rotm2quat(R_wb);

                fBody = R_wb' * (accENU(k, :)' + gENU);
                accelBody(k, :) = fBody' + accelBias + 0.035 * randn(1, 3);
                magBody(k, :)   = (R_wb' * magField)' + hardIron + 0.40 * randn(1, 3);
            end

            for k = 2:nImu
                dR = rotAll(:, :, k-1)' * rotAll(:, :, k);
                axang = rotm2axang(dR);
                omegaExact = (axang(1:3) * axang(4)) / dtImu;
                gyroBody(k, :) = omegaExact + gyroBias + 0.003 * randn(1, 3);
            end
            gyroBody(1, :) = gyroBody(2, :);

            % GPS 1 Hz dengan multipath & 14 detik tunnel outage
            gpsStep = max(1, round(imuRate / gpsRate));
            gpsIdx  = 1:gpsStep:nImu;
            tGps    = tImu(gpsIdx);
            nGps    = numel(tGps);

            gpsHacc = 2.8 + 1.5 * abs(randn(nGps, 1));
            multipathMask = (tGps >= 25 & tGps <= 30);
            gpsHacc(multipathMask) = 32.0 + 10.0 * rand(sum(multipathMask), 1);

            gpsNoiseENU = [gpsHacc .* randn(nGps, 1), ...
                           gpsHacc .* randn(nGps, 1), ...
                           1.5 * gpsHacc .* randn(nGps, 1)];
            gpsMeasENU  = posENU(gpsIdx, :) + gpsNoiseENU;
            gpsVelENU   = velENU(gpsIdx, :) + 0.25 * randn(nGps, 3);
            gpsLLA      = enu2lla(gpsMeasENU, refLLA, 'ellipsoid');
            outageMask  = (tGps >= 62 & tGps <= 76);

            dataset = struct();
            dataset.Type             = 'outdoor_ekf';
            dataset.RefLLA           = refLLA;
            dataset.DeclinationDeg   = options.DeclinationDeg;
            dataset.TrueHardIronUT   = hardIron;
            dataset.IMUSampleRate    = imuRate;
            dataset.GPSSampleRate    = gpsRate;
            dataset.IMUTimestamps    = tImu;
            dataset.AccelReadings    = accelBody;
            dataset.GyroReadings     = gyroBody;
            dataset.MagReadings      = magBody;
            dataset.GPSTimestamps    = tGps;
            dataset.GPSLLA           = gpsLLA;
            dataset.GPSRawENU        = gpsMeasENU;
            dataset.GPSVelocity      = gpsVelENU;
            dataset.GPSHorizAccuracy = gpsHacc;
            dataset.GPSOutageMask    = outageMask;
            dataset.GPSMultipathMask = multipathMask;
            dataset.GroundTruthENU   = posENU;
            dataset.GroundTruthVel   = velENU;
            dataset.GroundTruthEuler = rad2deg([yaw, pitch, roll]);
            dataset.GroundTruthQuat  = gtQuat;
        end

        function data = generateStaticIMUCalibrationLog(~, durationSec, sampleRate)
        %GENERATESTATICIMUCALIBRATIONLOG Data statis 1-posisi untuk analisis Allan Variance
            if nargin < 2 || isempty(durationSec), durationSec = 120; end
            if nargin < 3 || isempty(sampleRate),  sampleRate = 100;  end

            dt = 1.0 / sampleRate;
            t  = (0:dt:durationSec)';
            N  = numel(t);

            R_tilt = eul2rotm(deg2rad([15.0, -1.2, 1.8]), 'ZYX');
            gBody  = (R_tilt' * [0; 0; 9.80665])';

            trueAccelBias = [0.042, -0.028, 0.031];
            trueGyroBias  = [0.011, -0.007, 0.005];

            accelRW = cumsum(0.0004 * sqrt(dt) * randn(N, 3), 1);
            gyroRW  = cumsum(0.00008 * sqrt(dt) * randn(N, 3), 1);

            accel = repmat(gBody + trueAccelBias, N, 1) + 0.022 * randn(N, 3) + accelRW;
            gyro  = repmat(trueGyroBias, N, 1) + 0.0028 * randn(N, 3) + gyroRW;

            data = struct( ...
                'SampleRate', sampleRate, ...
                'Timestamps', t, ...
                'AccelReadings', accel, ...
                'GyroReadings', gyro, ...
                'TrueAccelBias', trueAccelBias, ...
                'TrueGyroBias', trueGyroBias, ...
                'TrueTiltDeg', [1.8, -1.2, 15.0]);
        end

        function sixPos = generate6PositionIMUCalibrationLogs(~, secPerFace, sampleRate)
        %GENERATE6POSITIONIMUCALIBRATIONLOGS Data kalibrasi 6-posisi (+X,-X,+Y,-Y,+Z,-Z) + bias & faktor skala
            if nargin < 2 || isempty(secPerFace), secPerFace = 15;  end
            if nargin < 3 || isempty(sampleRate), sampleRate = 100; end

            N = round(secPerFace * sampleRate);
            g0 = 9.80665;
            trueAccelBias  = [0.042, -0.028, 0.031];
            trueAccelScale = [1.012, 0.991, 1.007];
            trueGyroBias   = [0.011, -0.007, 0.005];

            % 6 orientasi ortogonal (dengan sedikit ketidakselarasan meja 0.4 deg per posisi!)
            gFaces = [ ...
                 g0,  0,  0; ...  % +X up
                -g0,  0,  0; ...  % -X up
                 0,  g0,  0; ...  % +Y up
                 0, -g0,  0; ...  % -Y up
                 0,  0,  g0; ...  % +Z up
                 0,  0, -g0];     % -Z up
            names = {'PosX', 'NegX', 'PosY', 'NegY', 'PosZ', 'NegZ'};

            sixPos = struct();
            sixPos.SampleRate     = sampleRate;
            sixPos.TrueAccelBias  = trueAccelBias;
            sixPos.TrueAccelScale = trueAccelScale;
            sixPos.TrueGyroBias   = trueGyroBias;
            sixPos.Faces          = struct();

            for i = 1:6
                % Simulasikan meja tidak sempurna rata (kemiringan acak kecil <= 0.35 deg)
                R_err = eul2rotm(deg2rad(0.35 * randn(1, 3)), 'ZYX');
                gTrue = (R_err * gFaces(i, :)')';
                accMeas = bsxfun(@plus, bsxfun(@times, repmat(gTrue, N, 1), trueAccelScale), trueAccelBias) + ...
                          0.018 * randn(N, 3);
                gyrMeas = repmat(trueGyroBias, N, 1) + 0.0025 * randn(N, 3);
                sixPos.Faces.(names{i}) = struct('Accel', accMeas, 'Gyro', gyrMeas);
            end
        end
    end

    methods (Access = private)
        function buildTexturedRoom(obj)
            H = obj.ImageSize(1);
            W = obj.ImageSize(2);
            fx = obj.Intrinsics.FocalLength(1);
            fy = obj.Intrinsics.FocalLength(2);
            cx = obj.Intrinsics.PrincipalPoint(1);
            cy = obj.Intrinsics.PrincipalPoint(2);

            [uGrid, vGrid] = meshgrid(1:W, 1:H);
            obj.RayDirsCam = [(uGrid(:) - cx) / fx, (vGrid(:) - cy) / fy, ones(H * W, 1)];

            obj.WallTextures = cell(6, 1);
            for tIdx = 1:6
                obj.WallTextures{tIdx} = obj.generateUniqueSurfaceTexture(512, 512, 1000 + tIdx * 37);
            end

            % Titik referensi geometri ruangan (4 dinding + kolom/meja 3D tengah + lantai)
            [Xw, Zw] = meshgrid(-2.8:0.30:2.8, 0.2:0.30:2.6);
            nW = numel(Xw);
            pts = [ ...
                Xw(:), repmat( 3.0, nW, 1), Zw(:); ...
                Xw(:), repmat(-3.0, nW, 1), Zw(:); ...
                repmat( 3.0, nW, 1), Xw(:), Zw(:); ...
                repmat(-3.0, nW, 1), Xw(:), Zw(:)];
            [Xc, Zc] = meshgrid(-0.6:0.20:0.6, 0.15:0.20:1.35);
            nC = numel(Xc);
            pts = [pts; ...
                Xc(:), repmat( 0.55, nC, 1), Zc(:); ...
                Xc(:), repmat(-0.55, nC, 1), Zc(:); ...
                repmat( 0.65, nC, 1), Xc(:)*0.9, Zc(:); ...
                repmat(-0.65, nC, 1), Xc(:)*0.9, Zc(:)];
            obj.Landmarks3D = pts;
        end

        function tex = generateUniqueSurfaceTexture(~, texH, texW, seedVal)
            prevRng = rng(seedVal);
            base = imresize(randn(16, 16), [texH, texW], 'bicubic') * 22 + ...
                   imresize(randn(64, 64), [texH, texW], 'bilinear') * 18 + 135;

            for k = 1:75
                bw = randi([14, 72]);
                bh = randi([14, 72]);
                c0 = randi([4, texW - bw - 3]);
                r0 = randi([4, texH - bh - 3]);
                val = 28 + rand() * 204;
                base(r0:(r0+bh), c0:(c0+bw)) = val;
                subW = max(3, floor(bw * (0.25 + 0.4 * rand())));
                subH = max(3, floor(bh * (0.25 + 0.4 * rand())));
                base((r0+2):(r0+2+subH), (c0+2):(c0+2+subW)) = 265 - val;
            end
            tex = uint8(min(248, max(15, round(base))));
            rng(prevRng);
        end

        function [pos, vel, acc, eulZYX, rotMats, angVelBody] = computeIndoorKinematics(~, tVec, tTotal, startAngle, arcRad)
        %COMPUTEINDOORKINEMATICS Orbit kamera menghadap ke dalam ruangan (paralaks kolom 1.2m vs dinding 4.8m!)
            N = numel(tVec);
            pos     = zeros(N, 3);
            vel     = zeros(N, 3);
            acc     = zeros(N, 3);
            eulZYX  = zeros(N, 3);
            rotMats = zeros(3, 3, N);

            omega = arcRad / max(tTotal, 1.0);
            Rrad  = 1.80;

            for k = 1:N
                t  = tVec(k);
                th = startAngle + omega * t;

                pos(k, :) = [Rrad * cos(th), Rrad * sin(th), 1.32 + 0.06 * sin(2 * th)];
                vel(k, :) = [-Rrad * omega * sin(th), Rrad * omega * cos(th), 0.12 * omega * cos(2 * th)];
                acc(k, :) = [-Rrad * (omega^2) * cos(th), -Rrad * (omega^2) * sin(th), -0.24 * (omega^2) * sin(2 * th)];

                % Kamera menghadap ke pusat ruangan sedikit miring ke depan (kaya paralaks 3D non-koplanar!)
                lookTarget = [0.22 * cos(th + 0.4), 0.22 * sin(th + 0.4), 1.02];
                zCam = lookTarget - pos(k, :);
                zCam = zCam / norm(zCam);
                upWorld = [0, 0, 1];
                xCam = cross(zCam, upWorld);
                xCam = xCam / norm(xCam);
                yCam = cross(zCam, xCam);

                R_wc = [xCam(:), yCam(:), zCam(:)];
                rotMats(:, :, k) = R_wc;
                eulZYX(k, :)     = rotm2eul(R_wc, 'ZYX');
            end

            dt = mean(diff(tVec));
            angVelBody = zeros(N, 3);
            for k = 2:N
                dR = rotMats(:, :, k-1)' * rotMats(:, :, k);
                axang = rotm2axang(dR);
                angVelBody(k, :) = (axang(1:3) * axang(4)) / dt;
            end
            angVelBody(1, :) = angVelBody(2, :);
        end

        function [imgRGB, dynBBox] = renderRoomFrame(obj, R_wc, t_wc, frameIdx, dynStart, dynEnd, includeDyn)
            H = obj.ImageSize(1);
            W = obj.ImageSize(2);
            nPix = H * W;

            dw = obj.RayDirsCam * R_wc';
            ox = t_wc(1); oy = t_wc(2); oz = t_wc(3);

            bestT   = inf(nPix, 1);
            pixGray = repmat(uint8(140), nPix, 1);
            texSz   = 512;

            % 1. Dinding Timur (X = +3.0) & Barat (X = -3.0)
            for sIdx = 1:2
                xPlane = (sIdx == 1) * 3.0 + (sIdx == 2) * (-3.0);
                tHit   = (xPlane - ox) ./ dw(:, 1);
                yHit   = oy + tHit .* dw(:, 2);
                zHit   = oz + tHit .* dw(:, 3);
                valid  = (tHit > 0.1) & (tHit < bestT) & (yHit >= -3.0) & (yHit <= 3.0) & (zHit >= 0.0) & (zHit <= 2.8);
                if any(valid)
                    bestT(valid) = tHit(valid);
                    uTex = min(texSz, max(1, round(((yHit(valid) + 3.0) / 6.0) * (texSz - 1) + 1)));
                    vTex = min(texSz, max(1, round(((2.8 - zHit(valid)) / 2.8) * (texSz - 1) + 1)));
                    T = obj.WallTextures{sIdx};
                    pixGray(valid) = T(sub2ind([texSz, texSz], vTex, uTex));
                end
            end

            % 2. Dinding Utara (Y = +3.0) & Selatan (Y = -3.0)
            for sIdx = 1:2
                yPlane = (sIdx == 1) * 3.0 + (sIdx == 2) * (-3.0);
                tHit   = (yPlane - oy) ./ dw(:, 2);
                xHit   = ox + tHit .* dw(:, 1);
                zHit   = oz + tHit .* dw(:, 3);
                valid  = (tHit > 0.1) & (tHit < bestT) & (xHit >= -3.0) & (xHit <= 3.0) & (zHit >= 0.0) & (zHit <= 2.8);
                if any(valid)
                    bestT(valid) = tHit(valid);
                    uTex = min(texSz, max(1, round(((xHit(valid) + 3.0) / 6.0) * (texSz - 1) + 1)));
                    vTex = min(texSz, max(1, round(((2.8 - zHit(valid)) / 2.8) * (texSz - 1) + 1)));
                    T = obj.WallTextures{2 + sIdx};
                    pixGray(valid) = T(sub2ind([texSz, texSz], vTex, uTex));
                end
            end

            % 3. Lantai (Z = 0.0) & Plafon (Z = 2.8)
            for sIdx = 1:2
                zPlane = (sIdx == 1) * 0.0 + (sIdx == 2) * 2.8;
                tHit   = (zPlane - oz) ./ dw(:, 3);
                xHit   = ox + tHit .* dw(:, 1);
                yHit   = oy + tHit .* dw(:, 2);
                valid  = (tHit > 0.1) & (tHit < bestT) & (xHit >= -3.0) & (xHit <= 3.0) & (yHit >= -3.0) & (yHit <= 3.0);
                if any(valid)
                    bestT(valid) = tHit(valid);
                    uTex = min(texSz, max(1, round(((xHit(valid) + 3.0) / 6.0) * (texSz - 1) + 1)));
                    vTex = min(texSz, max(1, round(((yHit(valid) + 3.0) / 6.0) * (texSz - 1) + 1)));
                    T = obj.WallTextures{4 + sIdx};
                    pixGray(valid) = T(sub2ind([texSz, texSz], vTex, uTex));
                end
            end

            % 4. Kolom / Pulau Furnitur 3D Penuh di Tengah Ruangan (X in [-0.65,0.65], Y in [-0.55,0.55], Z in [0,1.35])
            %    Memberikan kedalaman 3D sejati (~1.2m vs 4.8m dinding) sehingga monovslam sangat akurat!
            for sIdx = 1:2
                xCol  = (sIdx == 1) * 0.65 + (sIdx == 2) * (-0.65);
                tHit  = (xCol - ox) ./ dw(:, 1);
                yHit  = oy + tHit .* dw(:, 2);
                zHit  = oz + tHit .* dw(:, 3);
                valid = (tHit > 0.1) & (tHit < bestT) & (abs(yHit) <= 0.55) & (zHit >= 0.0) & (zHit <= 1.35);
                if any(valid)
                    bestT(valid) = tHit(valid);
                    uTex = min(texSz, max(1, round(((yHit(valid) + 0.55) / 1.10) * (texSz - 1) + 1)));
                    vTex = min(texSz, max(1, round(((1.35 - zHit(valid)) / 1.35) * (texSz - 1) + 1)));
                    T = obj.WallTextures{5 + mod(sIdx, 2)};
                    pixGray(valid) = T(sub2ind([texSz, texSz], vTex, uTex));
                end
            end
            for sIdx = 1:2
                yCol  = (sIdx == 1) * 0.55 + (sIdx == 2) * (-0.55);
                tHit  = (yCol - oy) ./ dw(:, 2);
                xHit  = ox + tHit .* dw(:, 1);
                zHit  = oz + tHit .* dw(:, 3);
                valid = (tHit > 0.1) & (tHit < bestT) & (abs(xHit) <= 0.65) & (zHit >= 0.0) & (zHit <= 1.35);
                if any(valid)
                    bestT(valid) = tHit(valid);
                    uTex = min(texSz, max(1, round(((xHit(valid) + 0.65) / 1.30) * (texSz - 1) + 1)));
                    vTex = min(texSz, max(1, round(((1.35 - zHit(valid)) / 1.35) * (texSz - 1) + 1)));
                    T = obj.WallTextures{2 + sIdx};
                    pixGray(valid) = T(sub2ind([texSz, texSz], vTex, uTex));
                end
            end
            tTop = (1.35 - oz) ./ dw(:, 3);
            xTop = ox + tTop .* dw(:, 1);
            yTop = oy + tTop .* dw(:, 2);
            vTop = (tTop > 0.1) & (tTop < bestT) & (abs(xTop) <= 0.65) & (abs(yTop) <= 0.55);
            if any(vTop)
                uTex = min(texSz, max(1, round(((xTop(vTop) + 0.65) / 1.30) * (texSz - 1) + 1)));
                vTex = min(texSz, max(1, round(((yTop(vTop) + 0.55) / 1.10) * (texSz - 1) + 1)));
                T = obj.WallTextures{6};
                pixGray(vTop) = T(sub2ind([texSz, texSz], vTex, uTex));
            end

            canvas = reshape(pixGray, [H, W]);

            % Objek Dinamis: siluet bergerak memotong garis epipolar kamera
            dynBBox = [];
            if includeDyn
                prog = (frameIdx - dynStart) / max(1, (dynEnd - dynStart));
                boxW = 108;
                boxH = 160;
                x0   = round(85 + prog * (W - boxW - 170));
                y0   = round(45 + abs(sin(prog * pi * 1.5)) * (H - boxH - 70));
                x1   = min(W - 2, x0 + boxW);
                y1   = min(H - 2, y0 + boxH);

                Tdyn = obj.WallTextures{1};
                patchDyn = Tdyn(40:(40 + (y1 - y0)), 40:(40 + (x1 - x0)));
                canvas(y0:y1, x0:x1) = uint8(min(250, max(10, 255 - double(patchDyn))));
                dynBBox = [x0, y0, (x1 - x0 + 1), (y1 - y0 + 1)];
            end

            imgRGB = cat(3, canvas, uint8(min(255, double(canvas) * 1.01)), uint8(max(0, double(canvas) * 0.98)));
        end
    end
end
