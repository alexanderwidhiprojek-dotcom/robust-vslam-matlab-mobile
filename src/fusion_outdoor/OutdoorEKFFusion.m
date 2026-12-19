classdef OutdoorEKFFusion < handle
%OUTDOOREKFFUSION Estimasi Pose 6-DoF Outdoor berbasis 15-State Error-State EKF
%   Menggantikan pendekatan regresi polinomial (polyfit) pada repo Hazem
%   dengan fusi sensor sejati (Tightly-Integrated Asynchronous ES-EKF):
%     - State Nominal : Posisi ENU (3), Kecepatan ENU (3), Orientasi SO(3)/Quat (4),
%                       Bias Akselerometer (3), Bias Giroskop (3)
%     - Error State   : dx = [dp(3), dv(3), dtheta(3), dba(3), dbg(3)]' (15x1)
%     - Fitur Kunci   :
%         1. Propagasi IMU frekuensi tinggi (100-200 Hz)
%         2. Zero-Velocity Update (ZUPT) otomatis saat pengguna berhenti
%         3. Koreksi Heading Magnetometer terkompensasi kemiringan (Tilt-Compensated)
%         4. Koreksi GPS adaptif berbasis Horizontal Accuracy (hacc) +
%            Robust Huber/Mahalanobis Multipath Down-Weighting
%         5. Dead-Reckoning mulus saat sinyal GPS hilang (terowongan / gedung tinggi)

    properties
        RefLLA double = []                  % [lat0, lon0, alt0] titik awal ENU
        Gravity double = 9.80665            % [m/s^2]
        EnableZUPT logical = true
        EnableMagUpdate logical = true
        EnableRobustGPSGating logical = true
        MahalanobisThreshold double = 16.27 % Chi-square df=3 (p=0.999)

        % Parameter noise proses & kalibrasi magnetometer (hard-iron + deklinasi)
        AccelNoiseStd double = 0.045        % [m/s^2]
        GyroNoiseStd double  = 0.004        % [rad/s]
        AccelBiasWalkStd double = 0.0008    % [m/s^2 / sqrt(s)]
        GyroBiasWalkStd double  = 0.00015   % [rad/s / sqrt(s)]
        MagHeadingNoiseRad double = deg2rad(4.5)
        HardIronOffsetUT double = [0, 0, 0] % Offset distorsi hard-iron magnetometer [uT]
        MagDeclinationDeg double = 0.0      % Deklinasi magnetik lokal (positif = Timur dari Utara Geografis)
    end

    properties (SetAccess = private)
        IsInitialized logical = false
        PositionENU double = [0, 0, 0]      % [East, North, Up] (m)
        VelocityENU double = [0, 0, 0]      % [vE, vN, vU] (m/s)
        RotationMatrix double = eye(3)      % R_wb (Body-to-ENU)
        AccelBias double = [0, 0, 0]        % [m/s^2]
        GyroBias double  = [0, 0, 0]        % [rad/s]
        Covariance double = eye(15)         % Matriks P (15x15)
        RefMagDeclinationRad double = 0.0
        MagRefHorizontal double = []
        IMUStationaryWindow double = zeros(0, 4) % Sliding window [||a||-g, ||w||, ax, ay]

        % Histori log untuk visualisasi & evaluasi
        HistoryTime double = zeros(0, 1)
        HistoryPosENU double = zeros(0, 3)
        HistoryVelENU double = zeros(0, 3)
        HistoryEulerDeg double = zeros(0, 3) % [Yaw, Pitch, Roll] (deg)
        HistoryPosStd double = zeros(0, 3)
        HistoryZUPTFlag logical = false(0, 1)
        HistoryRawGPSTime double = zeros(0, 1)
        HistoryRawGPSENU double = zeros(0, 3)
        HistoryGPSAccepted logical = false(0, 1)
        TotalDistanceM double = 0.0
    end

    methods
        function obj = OutdoorEKFFusion(imuCalibStruct)
            if nargin >= 1 && isstruct(imuCalibStruct)
                obj.applyIMUCalibration(imuCalibStruct);
            end
            obj.reset();
        end

        function applyIMUCalibration(obj, imuCalib)
            if isfield(imuCalib, 'AccelBias'), obj.AccelBias = imuCalib.AccelBias(:)'; end
            if isfield(imuCalib, 'GyroBias'),  obj.GyroBias  = imuCalib.GyroBias(:)';  end
            if isfield(imuCalib, 'AccelNoiseCov')
                obj.AccelNoiseStd = max(0.015, sqrt(mean(diag(imuCalib.AccelNoiseCov))));
            end
            if isfield(imuCalib, 'GyroNoiseCov')
                obj.GyroNoiseStd = max(0.001, sqrt(mean(diag(imuCalib.GyroNoiseCov))));
            end
        end

        function reset(obj)
            obj.IsInitialized  = false;
            obj.RefLLA         = [];
            obj.PositionENU    = [0, 0, 0];
            obj.VelocityENU    = [0, 0, 0];
            obj.RotationMatrix = eye(3);
            obj.Covariance     = diag([ ...
                4.0, 4.0, 6.0, ...          % Posisi (m^2)
                1.0, 1.0, 1.0, ...          % Kecepatan ((m/s)^2)
                0.08, 0.08, 0.25, ...       % Orientasi (rad^2)
                0.02, 0.02, 0.02, ...       % Bias Accel
                0.001, 0.001, 0.001]);      % Bias Gyro
            obj.MagRefHorizontal    = [];
            obj.IMUStationaryWindow = zeros(0, 4);
            obj.HistoryTime         = zeros(0, 1);
            obj.HistoryPosENU      = zeros(0, 3);
            obj.HistoryVelENU      = zeros(0, 3);
            obj.HistoryEulerDeg    = zeros(0, 3);
            obj.HistoryPosStd      = zeros(0, 3);
            obj.HistoryZUPTFlag    = false(0, 1);
            obj.HistoryRawGPSTime  = zeros(0, 1);
            obj.HistoryRawGPSENU   = zeros(0, 3);
            obj.HistoryGPSAccepted = false(0, 1);
            obj.TotalDistanceM     = 0.0;
        end

        function initializeFromFirstReadings(obj, firstLLA, initAccel, initMag, initYawRad)
        %INITIALIZEFROMFIRSTREADINGS Penyelarasan awal (Tilt-Compensated E-Compass & ENU Origin)
            if ~isempty(firstLLA)
                obj.RefLLA = firstLLA(:)';
            end

            % Estimasi Roll & Pitch awal dari vektor reaksi gravitasi akselerometer
            if nargin >= 3 && ~isempty(initAccel)
                fMean  = mean(initAccel, 1);
                roll0  = atan2(fMean(2), fMean(3));
                pitch0 = atan2(-fMean(1), hypot(fMean(2), fMean(3)));
            else
                roll0 = 0; pitch0 = 0;
            end

            % Tilt-compensated e-compass dalam kerangka ENU (+X=East, +Y=North) dengan koreksi
            % Hard-Iron Offset dan Deklinasi Magnetik lokal (MagDeclinationDeg)
            if nargin >= 4 && ~isempty(initMag) && norm(mean(initMag, 1) - obj.HardIronOffsetUT) > 1.0
                mMean  = (mean(initMag, 1) - obj.HardIronOffsetUT)';
                R_rp   = eul2rotm([0, pitch0, roll0], 'ZYX');
                mLevel = R_rp * mMean;
                % R_z(yaw)' * [M_h*sin(dec); M_h*cos(dec)] = M_h * [sin(yaw+dec); cos(yaw+dec)]
                % => yaw_geografis = atan2(mLevel_x, mLevel_y) - declination!
                decRad = deg2rad(obj.MagDeclinationDeg);
                yawMag = atan2(mLevel(1), mLevel(2)) - decRad;
                if nargin >= 5 && ~isempty(initYawRad) && ~isnan(initYawRad)
                    yaw0 = initYawRad;
                else
                    yaw0 = yawMag;
                end
                obj.RotationMatrix = eul2rotm([yaw0, pitch0, roll0], 'ZYX');
                mWorldUnit = (obj.RotationMatrix * mMean);
                obj.MagRefHorizontal = mWorldUnit / max(norm(mWorldUnit), 1e-6);
            else
                if nargin >= 5 && ~isempty(initYawRad) && ~isnan(initYawRad)
                    yaw0 = initYawRad;
                else
                    yaw0 = 0.0;
                end
                obj.RotationMatrix = eul2rotm([yaw0, pitch0, roll0], 'ZYX');
            end

            obj.IsInitialized = true;
        end

        function predictIMU(obj, accelSample, gyroSample, dt, timestampSec, magSample)
        %PREDICTIMU Propagasi kinematika 3D & kovariansi Error-State pada 1 sampel IMU
            if dt <= 0 || dt > 1.0
                dt = 0.01;
            end
            if ~obj.IsInitialized
                magArg = [];
                if nargin >= 6, magArg = magSample; end
                obj.initializeFromFirstReadings([], accelSample, magArg, NaN);
            end

            f_b = accelSample(:)' - obj.AccelBias;
            w_b = gyroSample(:)'  - obj.GyroBias;

            R_prev = obj.RotationMatrix;
            dRot   = obj.expSO3(w_b * dt);
            R_curr = R_prev * dRot;

            % Percepatan linear di frame ENU (kurangi gravitasi bumi)
            a_enu = (R_prev * f_b')' - [0, 0, obj.Gravity];

            p_prev = obj.PositionENU;
            v_prev = obj.VelocityENU;
            obj.PositionENU    = p_prev + v_prev * dt + 0.5 * a_enu * (dt^2);
            obj.VelocityENU    = v_prev + a_enu * dt;
            obj.RotationMatrix = obj.orthonormalizeRotation(R_curr);

            % Matriks transisi Error-State Fx (15x15)
            Fx = eye(15);
            Fx(1:3, 4:6)   = eye(3) * dt;
            Fx(4:6, 7:9)   = -R_prev * obj.skew(f_b) * dt;
            Fx(4:6, 10:12) = -R_prev * dt;
            Fx(7:9, 7:9)   = obj.expSO3(-w_b * dt);
            Fx(7:9, 13:15) = -eye(3) * dt;

            % Kovariansi noise proses diskrit Qd (15x15)
            qPos   = (0.5 * obj.AccelNoiseStd * (dt^2))^2;
            qVel   = (obj.AccelNoiseStd * dt)^2;
            qRot   = (obj.GyroNoiseStd * dt)^2;
            qBiasA = (obj.AccelBiasWalkStd * sqrt(dt))^2;
            qBiasG = (obj.GyroBiasWalkStd * sqrt(dt))^2;
            Qd = diag([ ...
                qPos, qPos, qPos, ...
                qVel, qVel, qVel, ...
                qRot, qRot, qRot, ...
                qBiasA, qBiasA, qBiasA, ...
                qBiasG, qBiasG, qBiasG]);

            obj.Covariance = Fx * obj.Covariance * Fx' + Qd;
            obj.Covariance = 0.5 * (obj.Covariance + obj.Covariance');

            % Deteksi & Koreksi Zero-Velocity Update (ZUPT) berbasis Sliding-Window SHOE + Gate Kecepatan
            % (Mencegah ZUPT aktif palsu pada gerak lurus kecepatan konstan akibat invariansi Galilean!)
            isStationary = false;
            if obj.EnableZUPT
                accDev = abs(norm(accelSample) - obj.Gravity);
                gyrMag = norm(w_b);
                obj.IMUStationaryWindow = [obj.IMUStationaryWindow; accDev, gyrMag, accelSample(1), accelSample(2)];
                if size(obj.IMUStationaryWindow, 1) > 25
                    obj.IMUStationaryWindow = obj.IMUStationaryWindow(end-24:end, :);
                end
                if size(obj.IMUStationaryWindow, 1) >= 15
                    meanAccDev = mean(obj.IMUStationaryWindow(:, 1));
                    meanGyrMag = mean(obj.IMUStationaryWindow(:, 2));
                    stdAccXY   = mean(std(obj.IMUStationaryWindow(:, 3:4), 0, 1));
                    if norm(obj.VelocityENU) < 0.75 && meanAccDev < 0.15 && meanGyrMag < 0.025 && stdAccXY < 0.08
                        obj.updateZeroVelocity();
                        isStationary = true;
                    end
                end
            end

            % Koreksi ringan arah Magnetometer (mencegah drift Yaw saat sinyal GPS mati)
            if obj.EnableMagUpdate && nargin >= 6 && ~isempty(magSample)
                obj.updateMagnetometer(magSample);
            end

            if nargin >= 5 && ~isempty(timestampSec)
                obj.logStep(timestampSec, isStationary);
            end
        end

        function accepted = updateGPS(obj, llaReading, horizAccuracyM, timestampSec, velENUReading)
        %UPDATEGPS Koreksi asinkron posisi (& kecepatan opsional) GPS dengan gating multipath
            if isempty(llaReading) || any(isnan(llaReading))
                accepted = false;
                return;
            end

            if isempty(obj.RefLLA)
                obj.RefLLA = llaReading(:)';
            end

            zPosENU = lla2enu(llaReading(:)', obj.RefLLA, 'ellipsoid');
            if nargin < 3 || isempty(horizAccuracyM) || isnan(horizAccuracyM)
                horizAccuracyM = 4.0;
            end

            if nargin >= 4 && ~isempty(timestampSec)
                obj.HistoryRawGPSTime(end+1, 1) = timestampSec;
            else
                obj.HistoryRawGPSTime(end+1, 1) = numel(obj.HistoryRawGPSTime);
            end
            obj.HistoryRawGPSENU(end+1, :) = zPosENU;

            % Jika ini GPS pertama setelah mulai, selaraskan posisi, kecepatan, & kovariansi awal
            sigmaH = max(1.5, double(horizAccuracyM));
            sigmaV = 1.8 * sigmaH;
            R_gps  = diag([sigmaH^2, sigmaH^2, sigmaV^2]);

            if size(obj.HistoryRawGPSENU, 1) == 1 && norm(obj.PositionENU) < 1e-6
                obj.PositionENU = zPosENU;
                obj.Covariance(1:3, 1:3) = R_gps;
                if nargin >= 5 && ~isempty(velENUReading)
                    obj.VelocityENU = velENUReading(:)';
                end
                obj.HistoryGPSAccepted(end+1, 1) = true;
                accepted = true;
                return;
            end

            H = zeros(3, 15);
            H(1:3, 1:3) = eye(3);

            innov = zPosENU(:) - obj.PositionENU(:);
            S     = H * obj.Covariance * H' + R_gps;
            d2    = innov' * (S \ innov); % Jarak Mahalanobis kuadrat

            accepted = true;
            if obj.EnableRobustGPSGating
                if horizAccuracyM > 18.0
                    % Sinyal GPS melaporkan multipath buruk -> tolak atau inflasi berat
                    if horizAccuracyM > 28.0 || d2 > obj.MahalanobisThreshold * 2.0
                        obj.HistoryGPSAccepted(end+1, 1) = false;
                        accepted = false;
                        return;
                    end
                    R_gps = R_gps * (horizAccuracyM / 4.0)^2;
                    S     = H * obj.Covariance * H' + R_gps;
                elseif d2 > obj.MahalanobisThreshold
                    % Self-healing Huber weighting: jika hacc bagus (mis. baru keluar terowongan),
                    % tetap terima dengan bobot teredam linear agar filter pulih tanpa terkunci!
                    huberScale = sqrt(d2 / obj.MahalanobisThreshold);
                    R_gps = R_gps * huberScale;
                    S     = H * obj.Covariance * H' + R_gps;
                end
            end

            K  = (obj.Covariance * H') / S;
            dx = K * innov;
            obj.injectErrorStateAndReset(dx, K, H, R_gps);

            % Update kecepatan GPS jika diberikan dan akurat (membantu penyelarasan Yaw saat jalan!)
            if nargin >= 5 && ~isempty(velENUReading) && horizAccuracyM <= 12.0
                H_v = zeros(3, 15);
                H_v(1:3, 4:6) = eye(3);
                R_v = diag([0.35^2, 0.35^2, 0.6^2]);
                innovV = velENUReading(:) - obj.VelocityENU(:);
                S_v = H_v * obj.Covariance * H_v' + R_v;
                K_v = (obj.Covariance * H_v') / S_v;
                dxV = K_v * innovV;
                obj.injectErrorStateAndReset(dxV, K_v, H_v, R_v);
            end

            obj.HistoryGPSAccepted(end+1, 1) = accepted;
        end

        function result = runBatchDataset(obj, ds)
        %RUNBATCHDATASET Menjalankan fusi penuh pada dataset Outdoor & hitung perbandingan RMSE
            savedBiasA = obj.AccelBias;
            savedBiasG = obj.GyroBias;
            obj.reset();
            obj.AccelBias = savedBiasA;
            obj.GyroBias  = savedBiasG;

            % Jika dataset menyediakan deklinasi & magnetometer berputar penuh, kalibrasi hard-iron otomatis!
            if isfield(ds, 'DeclinationDeg') && ~isempty(ds.DeclinationDeg)
                obj.MagDeclinationDeg = ds.DeclinationDeg;
            end
            if isfield(ds, 'MagReadings') && size(ds.MagReadings, 1) >= 200
                obj.HardIronOffsetUT = OutdoorEKFFusion.calibrateMagnetometerHardIron(ds.MagReadings);
            end

            % Inisialisasi orientasi murni dari Tilt-Compensated E-Compass (Accel + Magnetometer terkalibrasi)
            obj.initializeFromFirstReadings( ...
                ds.GPSLLA(1, :), ...
                ds.AccelReadings(1:min(20, end), :), ...
                ds.MagReadings(1:min(20, end), :), ...
                NaN);

            nImu = numel(ds.IMUTimestamps);
            gpsPtr = 1;
            nGps = numel(ds.GPSTimestamps);

            for k = 1:nImu
                if k == 1
                    dt = 1.0 / ds.IMUSampleRate;
                else
                    dt = ds.IMUTimestamps(k) - ds.IMUTimestamps(k-1);
                end

                magSample = [];
                if isfield(ds, 'MagReadings') && ~isempty(ds.MagReadings)
                    magSample = ds.MagReadings(k, :);
                end
                obj.predictIMU(ds.AccelReadings(k, :), ds.GyroReadings(k, :), dt, ds.IMUTimestamps(k), magSample);

                while gpsPtr <= nGps && ds.GPSTimestamps(gpsPtr) <= ds.IMUTimestamps(k) + 1e-9
                    isOutage = isfield(ds, 'GPSOutageMask') && ds.GPSOutageMask(gpsPtr);
                    if ~isOutage
                        velArg = [];
                        if isfield(ds, 'GPSVelocity') && ~isempty(ds.GPSVelocity)
                            velArg = ds.GPSVelocity(gpsPtr, :);
                        end
                        obj.updateGPS(ds.GPSLLA(gpsPtr, :), ds.GPSHorizAccuracy(gpsPtr), ds.GPSTimestamps(gpsPtr), velArg);
                    end
                    gpsPtr = gpsPtr + 1;
                end
            end

            % Transformasikan hasil EKF (berpusat di GPS pertama) ke kerangka referensi ds.RefLLA
            refOrigin = obj.RefLLA;
            if isfield(ds, 'RefLLA') && ~isempty(ds.RefLLA) && any(ds.RefLLA ~= 0)
                refOrigin = ds.RefLLA;
            end
            fusedLLA   = enu2lla(obj.HistoryPosENU, obj.RefLLA, 'ellipsoid');
            fusedPosGT = lla2enu(fusedLLA, refOrigin, 'ellipsoid');

            % Hitung Baseline Repo Hazem dalam kerangka geodetik yang sama
            dsRefCopy = ds;
            dsRefCopy.RefLLA = refOrigin;
            hazemENU = obj.computeHazemPolyfitBaseline(dsRefCopy, nImu);

            activeMask = ~ds.GPSOutageMask;
            hasGT = isfield(ds, 'GroundTruthENU') && ~isempty(ds.GroundTruthENU) && ...
                    size(ds.GroundTruthENU, 1) == size(fusedPosGT, 1);

            if hasGT
                errEKF3D    = vecnorm(fusedPosGT - ds.GroundTruthENU, 2, 2);
                errEKF2D    = vecnorm(fusedPosGT(:, 1:2) - ds.GroundTruthENU(:, 1:2), 2, 2);
                errHazem2D  = vecnorm(hazemENU(:, 1:2) - ds.GroundTruthENU(:, 1:2), 2, 2);
                gtAtGps     = interp1(ds.IMUTimestamps, ds.GroundTruthENU, ds.GPSTimestamps(activeMask));
                errRawGPS2D = vecnorm(ds.GPSRawENU(activeMask, 1:2) - gtAtGps(:, 1:2), 2, 2);
                rmseEKF2D   = sqrt(mean(errEKF2D.^2));
                rmseEKF3D   = sqrt(mean(errEKF3D.^2));
                rmseRaw2D   = sqrt(mean(errRawGPS2D.^2));
                rmseHazem2D = sqrt(mean(errHazem2D.^2));
                gtOut       = ds.GroundTruthENU;
            else
                rmseEKF2D   = NaN;
                rmseEKF3D   = NaN;
                rmseRaw2D   = NaN;
                rmseHazem2D = NaN;
                gtOut       = zeros(0, 3);
            end

            result = struct();
            result.HasGroundTruth   = hasGT;
            result.Timestamps       = obj.HistoryTime;
            result.FusedLLA         = fusedLLA;
            result.FusedPosENU      = fusedPosGT;
            result.FusedVelENU      = obj.HistoryVelENU;
            result.FusedEulerDeg    = obj.HistoryEulerDeg;
            result.PosUncertainty   = obj.HistoryPosStd;
            result.ZUPTFlags        = obj.HistoryZUPTFlag;
            result.HazemBaselineENU = hazemENU;
            result.RawGPSTime       = ds.GPSTimestamps(activeMask);
            result.RawGPSENU        = ds.GPSRawENU(activeMask, :);
            result.GroundTruthENU   = gtOut;
            result.RMSE_EKF_2D_m    = rmseEKF2D;
            result.RMSE_EKF_3D_m    = rmseEKF3D;
            result.RMSE_RawGPS_2D_m = rmseRaw2D;
            result.RMSE_Hazem_2D_m  = rmseHazem2D;
            result.TotalDistance_m  = obj.TotalDistanceM;
        end

        function poseStruct = getCurrentPose(obj)
            eulDeg = rad2deg(rotm2eul(obj.RotationMatrix, 'ZYX')); % [Yaw, Pitch, Roll]
            headingCWFromNorth = mod(90.0 - eulDeg(1), 360.0);
            poseStruct = struct( ...
                'PositionENU', obj.PositionENU, ...
                'VelocityENU', obj.VelocityENU, ...
                'SpeedMS', norm(obj.VelocityENU), ...
                'YawDeg', eulDeg(1), ...
                'PitchDeg', eulDeg(2), ...
                'RollDeg', eulDeg(3), ...
                'HeadingNorthDeg', headingCWFromNorth, ...
                'TotalDistanceM', obj.TotalDistanceM);
        end
    end

    methods (Access = private)
        function updateZeroVelocity(obj)
            H = zeros(3, 15);
            H(1:3, 4:6) = eye(3);
            R_zupt = diag([0.02^2, 0.02^2, 0.02^2]);
            innov  = [0; 0; 0] - obj.VelocityENU(:);
            S  = H * obj.Covariance * H' + R_zupt;
            K  = (obj.Covariance * H') / S;
            dx = K * innov;
            obj.injectErrorStateAndReset(dx, K, H, R_zupt);
        end

        function updateMagnetometer(obj, magBody)
            magClean = magBody(:)' - obj.HardIronOffsetUT;
            if isempty(obj.MagRefHorizontal) || norm(magClean) < 1.0
                return;
            end
            % Pengukuran unit vektor magnetik 3D di body frame (sudah dikurangi hard-iron offset)
            zMeas = magClean(:) / norm(magClean);
            zPred = obj.RotationMatrix' * obj.MagRefHorizontal(:);
            innov = zMeas - zPred;

            H = zeros(3, 15);
            H(1:3, 7:9) = obj.skew(zPred);
            R_mag = (obj.MagHeadingNoiseRad^2) * eye(3);
            S = H * obj.Covariance * H' + R_mag;
            if (innov' * (S \ innov)) < 12.0
                K  = (obj.Covariance * H') / S;
                dx = K * innov;
                obj.injectErrorStateAndReset(dx, K, H, R_mag);
            end
        end

        function injectErrorStateAndReset(obj, dx, K, H, R_meas)
            obj.PositionENU    = obj.PositionENU + dx(1:3)';
            obj.VelocityENU    = obj.VelocityENU + dx(4:6)';
            obj.RotationMatrix = obj.orthonormalizeRotation(obj.RotationMatrix * obj.expSO3(dx(7:9)'));
            obj.AccelBias      = obj.AccelBias + dx(10:12)';
            obj.GyroBias       = obj.GyroBias  + dx(13:15)';

            % Joseph stabilized covariance form (menjamin P tetap simetris & positive-definite!)
            I15 = eye(15);
            IKH = I15 - K * H;
            obj.Covariance = IKH * obj.Covariance * IKH' + K * R_meas * K';
            obj.Covariance = 0.5 * (obj.Covariance + obj.Covariance');
        end

        function logStep(obj, tSec, isZUPT)
            if ~isempty(obj.HistoryPosENU)
                stepDist = norm(obj.PositionENU(1:2) - obj.HistoryPosENU(end, 1:2));
                obj.TotalDistanceM = obj.TotalDistanceM + stepDist;
            end
            obj.HistoryTime(end+1, 1)     = tSec;
            obj.HistoryPosENU(end+1, :)   = obj.PositionENU;
            obj.HistoryVelENU(end+1, :)   = obj.VelocityENU;
            obj.HistoryEulerDeg(end+1, :) = rad2deg(rotm2eul(obj.RotationMatrix, 'ZYX'));
            obj.HistoryPosStd(end+1, :)   = sqrt(max(0, diag(obj.Covariance(1:3, 1:3))))';
            obj.HistoryZUPTFlag(end+1, 1) = isZUPT;
        end

        function hazemInterpENU = computeHazemPolyfitBaseline(~, ds, nImu)
        %COMPUTEHAZEMPOLYFITBASELINE Replikasi metode polyfit repo Hazem sebagai baseline pembanding
            validGps = (~ds.GPSOutageMask) & (ds.GPSHorizAccuracy <= 25.0);
            tValid   = ds.GPSTimestamps(validGps);
            llaValid = ds.GPSLLA(validGps, :);

            if size(llaValid, 1) < 4
                hazemInterpENU = zeros(nImu, 3);
                return;
            end

            ptsPerCurve = 4;
            deg = 3;
            tFitAll   = [];
            enuFitAll = [];

            for i = ptsPerCurve:ptsPerCurve:size(llaValid, 1)
                idxChunk = (i - ptsPerCurve + 1):i;
                latChunk = llaValid(idxChunk, 1);
                lonChunk = llaValid(idxChunk, 2);
                tChunk   = tValid(idxChunk);

                ws = warning('off', 'MATLAB:polyfit:RepeatedPointsOrRescale');
                pLat = polyfit((1:ptsPerCurve)', latChunk, deg);
                pLon = polyfit((1:ptsPerCurve)', lonChunk, deg);
                warning(ws);

                sGrid  = linspace(1, ptsPerCurve, 20)';
                latFit = polyval(pLat, sGrid);
                lonFit = polyval(pLon, sGrid);
                tGrid  = interp1((1:ptsPerCurve)', tChunk, sGrid, 'linear');
                % Repo Hazem memaksa altitude = 0; konversi ke kerangka geodetik ds.RefLLA agar apel-ke-apel
                enuChunk = lla2enu([latFit, lonFit, repmat(ds.RefLLA(3), size(latFit))], ds.RefLLA, 'ellipsoid');

                tFitAll   = [tFitAll; tGrid]; %#ok<AGROW>
                enuFitAll = [enuFitAll; enuChunk]; %#ok<AGROW>
            end

            [tUnique, ia] = unique(tFitAll, 'stable');
            enuUnique     = enuFitAll(ia, :);
            hazemInterpENU = interp1(tUnique, enuUnique, ds.IMUTimestamps, 'linear', 'extrap');
        end
    end

    methods (Static)
        function hardIronUT = calibrateMagnetometerHardIron(magReadingsNx3)
        %CALIBRATEMAGNETOMETERHARDIRON Estimasi offset Hard-Iron 3D/2D (Sphere/Circle Algebraic Fit)
        %   Memecahkan ||m - b||^2 = r^2  <=>  2*m*b + (r^2 - ||b||^2) = ||m||^2
        %   Jika rotasi hanya dominan di bidang horizontal (seperti berjalan datar),
        %   fallback aman pada sumbu Z ke titik tengah min-max agar tidak singular.
            M = double(magReadingsNx3);
            % Hanya gunakan 3D sphere fit jika terdapat eksitasi rotasi penuh di ketiga sumbu (std > 3.5 uT)
            if min(std(M, 0, 1)) > 3.5
                A   = [2 * M, ones(size(M, 1), 1)];
                rhs = sum(M.^2, 2);
                if cond(A) < 1e3
                    sol = A \ rhs;
                    hardIronUT = sol(1:3)';
                    return;
                end
            end
            % Rotasi dominan di bidang horizontal (berjalan datar): fit lingkaran 2D pada X-Y
            A2 = [2 * M(:, 1:2), ones(size(M, 1), 1)];
            r2 = sum(M(:, 1:2).^2, 2);
            if cond(A2) < 1e3
                sol2 = A2 \ r2;
                hardIronUT = [sol2(1), sol2(2), 0.0];
            else
                hardIronUT = [0, 0, 0];
            end
        end
    end

    methods (Static, Access = private)
        function S = skew(v)
            S = [  0,   -v(3),  v(2);
                  v(3),   0,   -v(1);
                 -v(2),  v(1),   0  ];
        end

        function R = expSO3(phi)
            theta = norm(phi);
            if theta < 1e-8
                R = eye(3) + OutdoorEKFFusion.skew(phi);
            else
                u = phi / theta;
                K = OutdoorEKFFusion.skew(u);
                R = eye(3) + sin(theta) * K + (1 - cos(theta)) * (K * K);
            end
        end

        function R_orth = orthonormalizeRotation(R)
            [U, ~, V] = svd(R);
            R_orth = U * diag([1, 1, det(U * V')]) * V';
        end
    end
end
