function calib6 = calibrateIMU6Position(sixPosStruct, savePath)
%CALIBRATEIMU6POSITION Kalibrasi Akselerometer & Giroskop 6-Posisi (IEEE Tumble Method)
%   Mengatasi keterbatasan matematis kalibrasi 1-posisi (di mana bias X/Y
%   akselerometer tidak dapat dipisahkan dari sudut kemiringan meja).
%
%   Prosedur (HP diletakkan diam di 6 sisi ortogonal: +X, -X, +Y, -Y, +Z, -Z):
%     - Bias sumbu ke-i   : b_i = (mean(f_+i) + mean(f_-i)) / 2
%     - Faktor skala ke-i : s_i = (mean(f_+i) - mean(f_-i)) / (2 * g0)
%     - Bias giroskop     : rata-rata dari seluruh 6 posisi diam
%
%   Input:
%     sixPosStruct : Struct berisi .SampleRate dan .Faces.(PosX,NegX,PosY,NegY,PosZ,NegZ)
%                    masing-masing memiliki .Accel (Nx3) dan .Gyro (Nx3)
%     savePath     : (Opsional) lokasi simpan .mat

    if nargin < 2, savePath = ''; end
    g0 = 9.80665;
    F  = sixPosStruct.Faces;

    mPosX = mean(F.PosX.Accel, 1); mNegX = mean(F.NegX.Accel, 1);
    mPosY = mean(F.PosY.Accel, 1); mNegY = mean(F.NegY.Accel, 1);
    mPosZ = mean(F.PosZ.Accel, 1); mNegZ = mean(F.NegZ.Accel, 1);

    accelBias  = [0.5 * (mPosX(1) + mNegX(1)), ...
                  0.5 * (mPosY(2) + mNegY(2)), ...
                  0.5 * (mPosZ(3) + mNegZ(3))];

    accelScale = [(mPosX(1) - mNegX(1)) / (2 * g0), ...
                  (mPosY(2) - mNegY(2)) / (2 * g0), ...
                  (mPosZ(3) - mNegZ(3)) / (2 * g0)];

    allGyro = [F.PosX.Gyro; F.NegX.Gyro; F.PosY.Gyro; F.NegY.Gyro; F.PosZ.Gyro; F.NegZ.Gyro];
    gyroBias = mean(allGyro, 1);

    % Residual akurasi norma gravitasi pasca-kalibrasi pada seluruh 6 posisi
    faceNames = {'PosX', 'NegX', 'PosY', 'NegY', 'PosZ', 'NegZ'};
    normErrors = zeros(6, 1);
    for i = 1:6
        rawA  = mean(F.(faceNames{i}).Accel, 1);
        corrA = (rawA - accelBias) ./ accelScale;
        normErrors(i) = abs(norm(corrA) - g0);
    end

    calib6 = struct( ...
        'Method', '6_position_tumble', ...
        'SampleRate', sixPosStruct.SampleRate, ...
        'AccelBias', accelBias, ...
        'AccelScaleFactor', accelScale, ...
        'GyroBias', gyroBias, ...
        'MaxGravityNormResidual', max(normErrors), ...
        'MeanGravityNormResidual', mean(normErrors));

    if ~isempty(savePath)
        [saveDir, ~, ~] = fileparts(savePath);
        if ~isempty(saveDir) && ~isfolder(saveDir), mkdir(saveDir); end
        save(savePath, 'calib6');
    end
end
