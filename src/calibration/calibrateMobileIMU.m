function imuCalib = calibrateMobileIMU(accelReadings, gyroReadings, sampleRate, camToImuTform, savePath)
%CALIBRATEMOBILEIMU Kalibrasi IMU Smartphone menggunakan Kompensasi Gravitasi 3D & Allan Variance
%   Memperbaiki dua bug matematis fatal pada repo Hazem (imuCalib.m):
%     1. Memisahkan vektor gravitasi bumi (9.80665 m/s^2) pada permukaan yang
%        miring sebelum menghitung static bias akselerometer (tidak lagi
%        menganggap gravitasi sumbu-Z sebagai bias!).
%     2. Menggunakan analisis Overlapping Allan Variance (allanvar) untuk
%        memisahkan White Noise Density (tau = 1 s) dari Bias Random Walk /
%        Bias Instability (bukan cov(X) == cov(X - mean(X)) yang identik).
%
%   Input:
%     accelReadings : Matriks Nx3 pembacaan akselerometer statis [m/s^2]
%     gyroReadings  : Matriks Nx3 pembacaan giroskop statis [rad/s]
%     sampleRate    : Frekuensi sampling Hz (mis. 100)
%     camToImuTform : (Opsional) se3 atau rigidtform3d ekstrinsik Kamera-ke-IMU
%     savePath      : (Opsional) lokasi simpan file .mat
%
%   Output:
%     imuCalib      : Struct lengkap berisi factorIMUParameters, kurva Allan
%                     Deviation, estimasi bias, sudut kemiringan meja, & struct EKF.

    if nargin < 3 || isempty(sampleRate)
        sampleRate = 100;
    end
    if nargin < 4 || isempty(camToImuTform)
        ext = estimateCamIMUExtrinsics('android_portrait_back');
        camToImuTform = ext.CameraToIMURigid;
    end
    if nargin < 5
        savePath = '';
    end

    g0 = 9.80665; % Standar gravitasi [m/s^2]

    % 1. Estimasi Bias Giroskop (rata-rata saat diam adalah murni bias + rotasi bumi ~7e-5 rad/s)
    gyroBias = mean(gyroReadings, 1);
    gyroZeroMean = bsxfun(@minus, gyroReadings, gyroBias);

    % 2. Kompensasi Gravitasi 3D untuk Akselerometer pada Permukaan Tidak Sempurna Datar
    meanForce = mean(accelReadings, 1); % Vektor rata-rata specific force terukur
    forceNorm = norm(meanForce);

    % Arah unit gravitasi reaksi di frame sensor saat diam
    if forceNorm > 1.0
        uGravSensor = meanForce / forceNorm;
    else
        uGravSensor = [0, 0, 1];
    end

    % Sudut Roll & Pitch kemiringan HP terhadap bidang horizontal ENU
    estRollRad  = atan2(uGravSensor(2), uGravSensor(3));
    estPitchRad = atan2(-uGravSensor(1), hypot(uGravSensor(2), uGravSensor(3)));

    % Vektor gravitasi murni pada orientasi kemiringan tersebut memiliki magnitudo tepat g0
    gravityInSensor = g0 * uGravSensor;

    % Estimasi residual bias sepanjang arah gravitasi.
    % CATATAN JUJUR OBSERVABILITAS: Pada kalibrasi 1-posisi statis, komponen bias X/Y
    % akselerometer tidak dapat dipisahkan secara matematis dari kemiringan kecil meja
    % (terserap ke estRollRad/estPitchRad). Untuk bias 3-sumbu + faktor skala eksak,
    % gunakan fungsi pendamping `calibrateIMU6Position()`.
    accelBias = meanForce - gravityInSensor;
    accelZeroMean = bsxfun(@minus, accelReadings, meanForce);

    % 3. Karakterisasi Allan Variance (Overlapping Allan Deviation)
    [adevAcc, tauAcc] = computeAllanDeviation(accelZeroMean, sampleRate);
    [adevGyr, tauGyr] = computeAllanDeviation(gyroZeroMean, sampleRate);

    % Ekstrak White Noise Density N pada tau = 1.0 detik (interpolasi log-log)
    accWhiteDensity = interpAllanAtTau(tauAcc, adevAcc, 1.0); % [m/s^2 / sqrt(Hz)]
    gyrWhiteDensity = interpAllanAtTau(tauGyr, adevGyr, 1.0); % [rad/s / sqrt(Hz)]

    % Ekstrak Bias Instability (minimum kurva / 0.664) & Random Walk K pada tau besar
    accBiasInstab = min(adevAcc, [], 1) / 0.664;
    gyrBiasInstab = min(adevGyr, [], 1) / 0.664;

    tauHighAcc = min(max(tauAcc), max(3.0, 0.25 * max(tauAcc)));
    tauHighGyr = min(max(tauGyr), max(3.0, 0.25 * max(tauGyr)));
    % Pada rezim Rate Random Walk, sigma(tau) = K * sqrt(tau / 3) => K = sigma(tau) * sqrt(3 / tau)
    accRandomWalk = interpAllanAtTau(tauAcc, adevAcc, tauHighAcc) * sqrt(3.0 / max(tauHighAcc, 0.1));
    gyrRandomWalk = interpAllanAtTau(tauGyr, adevGyr, tauHighGyr) * sqrt(3.0 / max(tauHighGyr, 0.1));

    % Konversi ke kovariansi diskrit 3x3 untuk factorIMUParameters
    % Discrete measurement variance = N^2 * fs ; Discrete bias walk variance = K^2 / fs
    % Gunakan batas bawah fisik realistis MEMS agar matriks selalu positive-definite & well-conditioned
    accMeasVar = max((accWhiteDensity.^2) * sampleRate, 1e-5);
    gyrMeasVar = max((gyrWhiteDensity.^2) * sampleRate, 1e-7);
    accBiasVar = max((accRandomWalk.^2) / sampleRate,   1e-8);
    gyrBiasVar = max((gyrRandomWalk.^2) / sampleRate,   1e-10);

    accelNoiseCov     = diag(accMeasVar);
    gyroNoiseCov      = diag(gyrMeasVar);
    accelBiasNoiseCov = diag(accBiasVar);
    gyroBiasNoiseCov  = diag(gyrBiasVar);

    % 4. Bangun objek factorIMUParameters resmi Navigation Toolbox
    imuParamsObj = [];
    if (exist('factorIMUParameters', 'file') > 0) || (exist('factorIMUParameters', 'class') > 0)
        if isa(camToImuTform, 'rigidtform3d') && (exist('se3', 'class') > 0)
            tformArg = se3(camToImuTform.R, camToImuTform.Translation);
        else
            tformArg = camToImuTform;
        end
        try
            imuParamsObj = factorIMUParameters( ...
                'SampleRate', sampleRate, ...
                'GyroscopeNoise', gyroNoiseCov, ...
                'AccelerometerNoise', accelNoiseCov, ...
                'GyroscopeBiasNoise', gyroBiasNoiseCov, ...
                'AccelerometerBiasNoise', accelBiasNoiseCov, ...
                'CameraToIMUTransform', tformArg, ...
                'ReferenceFrame', 'ENU');
        catch
            % Fallback jika signature R2023b/R2024a sedikit berbeda pada CameraToIMUTransform
            imuParamsObj = factorIMUParameters( ...
                'SampleRate', sampleRate, ...
                'GyroscopeNoise', gyroNoiseCov, ...
                'AccelerometerNoise', accelNoiseCov, ...
                'GyroscopeBiasNoise', gyroBiasNoiseCov, ...
                'AccelerometerBiasNoise', accelBiasNoiseCov, ...
                'ReferenceFrame', 'ENU');
        end
    end

    % Deteksi otomatis karakteristik Virtual / Software-Fused Gyroscope
    % (umum pada HP Android entry-level tanpa chip MEMS gyro fisik, mis. Infinix SMART 9:
    %  noise sumbu X/Y sangat kecil dari akselerometer, sedangkan sumbu Z >35x lebih besar dari magnetometer)
    gyrAnisotropyRatio = max(gyrWhiteDensity) / max(min(gyrWhiteDensity), 1e-9);
    isVirtualGyro = (gyrAnisotropyRatio > 35.0) || ...
                    (min(gyrWhiteDensity(1:2)) < 2.0e-5 && gyrWhiteDensity(3) > 5.0e-4);
    if isVirtualGyro
        hwNote = sprintf(['Virtual/Software-Fused Gyroscope terdeteksi (anisotropi noise %.1fx). ', ...
            'Disarankan Visual-Only VSLAM + Gravity-Locked ES-EKF.'], gyrAnisotropyRatio);
    else
        hwNote = sprintf('Physical 3-Axis MEMS IMU terdeteksi (anisotropi noise %.1fx).', gyrAnisotropyRatio);
    end

    imuCalib = struct();
    imuCalib.SampleRate             = sampleRate;
    imuCalib.FactorIMUParams        = imuParamsObj;
    imuCalib.CameraToIMUTransform   = camToImuTform;
    imuCalib.GyroBias               = gyroBias;
    imuCalib.AccelBias              = accelBias;
    imuCalib.EstimatedTiltDeg       = rad2deg([estRollRad, estPitchRad]);
    imuCalib.GravityVectorSensor    = gravityInSensor;
    imuCalib.AccelWhiteNoiseDensity = accWhiteDensity;
    imuCalib.GyroWhiteNoiseDensity  = gyrWhiteDensity;
    imuCalib.AccelBiasInstability   = accBiasInstab;
    imuCalib.GyroBiasInstability    = gyrBiasInstab;
    imuCalib.AccelRandomWalk        = accRandomWalk;
    imuCalib.GyroRandomWalk         = gyrRandomWalk;
    imuCalib.GyroAnisotropyRatio    = gyrAnisotropyRatio;
    imuCalib.IsVirtualGyroSuspected = logical(isVirtualGyro);
    imuCalib.SensorHardwareNote     = hwNote;
    imuCalib.AccelNoiseCov          = accelNoiseCov;
    imuCalib.GyroNoiseCov           = gyroNoiseCov;
    imuCalib.AccelBiasNoiseCov      = accelBiasNoiseCov;
    imuCalib.GyroBiasNoiseCov       = gyroBiasNoiseCov;
    imuCalib.AllanTauAccel          = tauAcc;
    imuCalib.AllanDevAccel          = adevAcc;
    imuCalib.AllanTauGyro           = tauGyr;
    imuCalib.AllanDevGyro           = adevGyr;

    if ~isempty(savePath)
        [saveDir, ~, ~] = fileparts(savePath);
        if ~isempty(saveDir) && ~isfolder(saveDir)
            mkdir(saveDir);
        end
        imuParams = imuParamsObj; %#ok<NASGU>
        save(savePath, 'imuCalib', 'imuParams');
    end
end

function [adev, tau] = computeAllanDeviation(dataNx3, fs)
%COMPUTEALLANDEVIATION Menggunakan allanvar built-in atau fallback overlapping Allan variance
    if exist('allanvar', 'file') > 0 && size(dataNx3, 1) >= 64
        [avar, tau] = allanvar(dataNx3, 'octave', fs);
        adev = sqrt(avar);
        tau  = tau(:);
    else
        % Fallback manual Overlapping Allan Deviation
        N  = size(dataNx3, 1);
        dt = 1.0 / fs;
        maxM = floor(N / 4);
        mList = unique(round(2.^(0:floor(log2(max(2, maxM))))));
        mList = mList(mList >= 1 & mList <= maxM);
        theta = cumsum(dataNx3, 1) * dt;
        tau   = (mList(:) * dt);
        adev  = zeros(numel(mList), 3);
        for idx = 1:numel(mList)
            m = mList(idx);
            diffs = theta((1 + 2*m):N, :) - 2 * theta((1 + m):(N - m), :) + theta(1:(N - 2*m), :);
            avar  = sum(diffs.^2, 1) / (2 * (tau(idx)^2) * (N - 2*m));
            adev(idx, :) = sqrt(avar);
        end
    end
end

function val1x3 = interpAllanAtTau(tauVec, adevMat, targetTau)
    if numel(tauVec) == 1
        val1x3 = adevMat(1, :);
        return;
    end
    tClamped = min(max(targetTau, min(tauVec)), max(tauVec));
    val1x3   = zeros(1, size(adevMat, 2));
    logTau   = log10(tauVec(:));
    for c = 1:size(adevMat, 2)
        logDev = log10(max(adevMat(:, c), eps));
        val1x3(c) = 10.^interp1(logTau, logDev, log10(tClamped), 'linear', 'extrap');
    end
end
