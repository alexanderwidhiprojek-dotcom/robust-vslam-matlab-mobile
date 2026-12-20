function extrinsics = estimateCamIMUExtrinsics(mountingPreset, visualFrames, frameTimestamps, gyroReadings, imuTimestamps, intrinsicsObj, maxSearchLagSec)
%ESTIMATECAMIMUEXTRINSICS Konfigurasi Ekstrinsik Nominal Android & Estimasi Time-Offset Kamera-IMU
%   CATATAN PENTING:
%     Matriks rotasi & translasi di bawah ini adalah nilai NOMINAL dari
%     dokumentasi sumbu sensor Android (bukan hasil kalibrasi fisik pabrik
%     masing-masing tipe HP). Untuk VIO presisi pada HP fisik tertentu, lakukan
%     kalibrasi ekstrinsik kamera-IMU (mis. Kalibr / estimateCameraIMUTransform).
%
%   Jika visualFrames & gyroReadings diberikan (dengan gerakan rotasi yang
%   bervariasi seperti goyangan kalibrasi), fungsi ini mengestimasi selisih
%   waktu (Time-Offset dt = t_imu - t_cam) melalui cross-correlation antara
%   kecepatan sudut visual kamera (optical flow di wilayah pusat / focalLength)
%   dan kecepatan sudut giroskop ||omega_gyro(t)||.

    if nargin < 1 || isempty(mountingPreset)
        mountingPreset = 'android_portrait_back';
    end

    switch lower(char(mountingPreset))
        case 'android_portrait_back'
            R_imu_cam = [ 1,  0,  0;
                          0, -1,  0;
                          0,  0, -1 ];
            t_imu_cam = [0.0, 0.045, -0.004];

        case 'android_landscape_left_back'
            R_imu_cam = [ 0,  1,  0;
                          1,  0,  0;
                          0,  0, -1 ];
            t_imu_cam = [-0.045, 0.0, -0.004];

        case 'android_landscape_right_back'
            R_imu_cam = [  0, -1,  0;
                          -1,  0,  0;
                           0,  0, -1 ];
            t_imu_cam = [0.045, 0.0, -0.004];

        case 'identity_aligned'
            R_imu_cam = eye(3);
            t_imu_cam = [0.0, 0.0, 0.0];

        otherwise
            error('estimateCamIMUExtrinsics:UnknownPreset', 'Preset tidak dikenali: %s', mountingPreset);
    end

    rigidTform = rigidtform3d(R_imu_cam, t_imu_cam);
    se3Tform   = [];
    if exist('se3', 'class') > 0
        se3Tform = se3(R_imu_cam, t_imu_cam);
    end

    estTimeOffsetSec = 0.0;
    corrPeak         = NaN;
    isReliable       = false;
    if nargin >= 5 && ~isempty(visualFrames) && numel(visualFrames) >= 12 && ~isempty(gyroReadings)
        fLen = 525.0;
        if nargin >= 6 && ~isempty(intrinsicsObj)
            fLen = mean(intrinsicsObj.FocalLength);
        end
        if nargin < 7 || isempty(maxSearchLagSec)
            maxSearchLagSec = 0.8;
        end
        [estTimeOffsetSec, corrPeak, isReliable] = estimateVisualGyroDelay( ...
            visualFrames, frameTimestamps, gyroReadings, imuTimestamps, fLen, maxSearchLagSec);
    end

    extrinsics = struct();
    extrinsics.Preset              = char(mountingPreset);
    extrinsics.IsNominalPreset     = true;
    extrinsics.RotationCamToIMU    = R_imu_cam;
    extrinsics.TranslationCamToIMU = t_imu_cam;
    extrinsics.CameraToIMURigid    = rigidTform;
    extrinsics.CameraToIMUSE3      = se3Tform;
    extrinsics.EstimatedTimeOffset = estTimeOffsetSec;
    extrinsics.CorrelationScore    = corrPeak;
    extrinsics.TimeOffsetReliable  = isReliable;
end

function [bestDelaySec, peakScore, isReliable] = estimateVisualGyroDelay(frames, tCam, gyro, tImu, focalPx, maxSearchLagSec)
%ESTIMATEVISUALGYRODELAY Estimasi time-offset dt = t_imu - t_cam berbasis laju sudut optik vs giroskop
    if nargin < 6 || isempty(maxSearchLagSec)
        maxSearchLagSec = 0.8;
    end
    nF = numel(frames);
    visOmegaMag = zeros(nF - 1, 1);
    tMidCam     = 0.5 * (tCam(1:end-1) + tCam(2:end));

    opticFlow = opticalFlowFarneback('NumPyramidLevels', 3, 'NeighborhoodSize', 5);
    reset(opticFlow);
    g1 = toGrayHalf(frames{1});
    estimateFlow(opticFlow, g1);

    [hS, wS] = size(g1);
    r1 = round(0.2 * hS); r2 = round(0.8 * hS);
    c1 = round(0.2 * wS); c2 = round(0.8 * wS);
    fHalf = focalPx * 0.5;

    for k = 2:nF
        gk   = toGrayHalf(frames{k});
        flow = estimateFlow(opticFlow, gk);
        dtF  = max(1e-3, tCam(k) - tCam(k-1));
        % Di pusat gambar: vx ≈ -f * wy * dt, vy ≈ f * wx * dt => omega_xy ≈ hypot(vx, vy) / (f * dt)
        vxC = median(flow.Vx(r1:r2, c1:c2), 'all');
        vyC = median(flow.Vy(r1:r2, c1:c2), 'all');
        visOmegaMag(k - 1) = hypot(vxC, vyC) / (fHalf * dtF);
    end

    % Normalkan sinyal pada grid seragam 100 Hz
    fsGrid = 100.0;
    tStart = max(min(tMidCam), min(tImu));
    tEnd   = min(max(tMidCam), max(tImu));
    if (tEnd - tStart) < 0.8
        bestDelaySec = 0.0;
        peakScore    = 0.0;
        isReliable   = false;
        return;
    end

    tGrid   = (tStart : (1/fsGrid) : tEnd)';
    gyroAdj = gyro - median(gyro, 1);
    % Komponen kecepatan sudut pitch & yaw (sumbu X & Y kamera/body dominan pada aliran optik pusat)
    gyroMag = vecnorm(gyroAdj, 2, 2);

    % Cek apakah ada variasi eksitasi rotasi yang cukup (bukan gerak konstan!)
    if std(gyroMag) < 0.03 || std(visOmegaMag) < 0.03
        bestDelaySec = 0.0;
        peakScore    = 0.0;
        isReliable   = false;
        return;
    end

    vSig = interp1(tMidCam, visOmegaMag, tGrid, 'pchip');
    gSig = interp1(tImu, gyroMag, tGrid, 'pchip');

    vSig = (vSig - mean(vSig)) / max(std(vSig), 1e-6);
    gSig = (gSig - mean(gSig)) / max(std(gSig), 1e-6);

    nGrid = numel(tGrid);
    minOverlap = max(80, round(0.35 * nGrid));
    maxLagSamples = min(nGrid - minOverlap, round(maxSearchLagSec * fsGrid));
    if maxLagSamples < 2
        bestDelaySec = 0.0;
        peakScore    = 0.0;
        isReliable   = false;
        return;
    end

    % Korelasi Pearson ternormalisasi-overlap (mencegah redaman batas N-|lag| pada xcorr 'coeff' untuk lag > 1s!)
    lags = (-maxLagSamples:maxLagSamples)';
    xc   = zeros(numel(lags), 1);
    for idxL = 1:numel(lags)
        L = lags(idxL);
        if L >= 0
            gOv = gSig((1 + L):nGrid);
            vOv = vSig(1:(nGrid - L));
        else
            gOv = gSig(1:(nGrid + L));
            vOv = vSig((1 - L):nGrid);
        end
        gZm = gOv - mean(gOv);
        vZm = vOv - mean(vOv);
        den = sqrt(sum(gZm.^2) * sum(vZm.^2));
        if den > 1e-9
            xc(idxL) = sum(gZm .* vZm) / den;
        end
    end
    [peakScore, idxMax] = max(xc);

    % Interpolasi parabolik sub-sampel sekitar puncak korelasi untuk akurasi milidetik
    if idxMax > 1 && idxMax < numel(xc)
        y1 = xc(idxMax - 1); y2 = xc(idxMax); y3 = xc(idxMax + 1);
        denom = (y1 - 2*y2 + y3);
        if abs(denom) > 1e-9
            deltaSub = 0.5 * (y1 - y3) / denom;
        else
            deltaSub = 0.0;
        end
        bestDelaySec = (lags(idxMax) + deltaSub) / fsGrid;
    else
        bestDelaySec = lags(idxMax) / fsGrid;
    end

    isReliable = (peakScore >= 0.55);
end

function g = toGrayHalf(img)
    if size(img, 3) == 3
        g = im2gray(img);
    else
        g = img;
    end
    g = imresize(g, 0.5);
end
