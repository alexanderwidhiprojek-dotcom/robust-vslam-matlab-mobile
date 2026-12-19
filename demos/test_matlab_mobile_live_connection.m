function diag = test_matlab_mobile_live_connection(numCameraSnapshots)
%TEST_MATLAB_MOBILE_LIVE_CONNECTION Diagnostik Koneksi & Benchmark FPS Riil MATLAB Mobile
%   Mengukur performa nyata perangkat keras HP Android melalui MATLAB Mobile:
%     1. Status koneksi `connector` & `mobiledev` (nama perangkat, status Connected)
%     2. Laju sampel riil (Hz) Accelerometer, Gyroscope, Magnetometer, & status GPS
%     3. Benchmark FPS & latensi riil (ms/frame) `camera(m, 'back')` pada 640x480
%     4. Rekomendasi otomatis apakah FPS kamera cukup untuk VSLAM native atau perlu Hybrid Webcam/IPCam
%
%   Cara pakai:
%     cd('D:\1.KAMPUS\ub\5 non akademik\PKL\SLAM');
%     startup_project(false);
%     diag = test_matlab_mobile_live_connection(10);

    if nargin < 1 || isempty(numCameraSnapshots)
        numCameraSnapshots = 10;
    end

    thisDir     = fileparts(mfilename('fullpath'));
    projectRoot = fileparts(thisDir);
    addpath(projectRoot);
    startup_project(false);

    diag = struct( ...
        'Connected', false, ...
        'DeviceName', '', ...
        'AccelHz', 0, 'GyroHz', 0, 'MagHz', 0, 'GPSSamples', 0, ...
        'GravityNormMS2', NaN, ...
        'CameraResolution', '', ...
        'CameraFPS', 0, ...
        'CameraMeanLatencyMS', NaN, ...
        'Recommendation', '');

    fprintf('\n====================================================================\n');
    fprintf('  DIAGNOSTIK LIVE HARDWARE: MATLAB MOBILE (ANDROID)\n');
    fprintf('====================================================================\n');

    % Cek apakah Support Package for Android Sensors sudah terpasang
    spNames = string.empty;
    try
        sp = matlabshared.supportpkg.getInstalled;
        if ~isempty(sp), spNames = string({sp.Name}); end
    catch
    end
    hasAndroidPkg = any(contains(spNames, 'Android Sensors', 'IgnoreCase', true)) || ...
                    any(contains(spNames, 'iOS Sensors', 'IgnoreCase', true));
    fprintf('[1/4] Support Package Android/iOS Sensors: %s\n', string(hasAndroidPkg));

    % Coba sambungkan ke mobiledev (otomatis via MathWorks Cloud, tanpa connector on)
    fprintf('[2/4] Menghubungkan ke objek mobiledev (via MathWorks Cloud)...\n');
    try
        m = mobiledev;
    catch ME
        fprintf('  GAGAL membuat mobiledev: %s\n', ME.message);
        fprintf('\n  Panduan Cepat:\n');
        fprintf('   1. Buka MATLAB Desktop (bukan mode tanpa login) atau pastikan sudah login MathWorks.\n');
        fprintf('   2. Di HP Android: buka MATLAB Mobile -> login akun MathWorks yang sama.\n');
        fprintf('   3. Masuk menu Sensors -> Settings -> pilih "Stream to: MATLAB".\n');
        diag.Recommendation = 'Periksa login MathWorks & aktifkan Stream to MATLAB di aplikasi MATLAB Mobile.';
        return;
    end

    if ~m.Connected
        fprintf('  HP BELUM TERHUBUNG (m.Connected == 0).\n');
        fprintf('  Pastikan aplikasi MATLAB Mobile terbuka di layar HP, masuk menu Sensors,\n');
        fprintf('  dan ubah "Stream to" ke "MATLAB" (jaringan internet/Wi-Fi aktif).\n');
        diag.Recommendation = 'Buka MATLAB Mobile di HP -> Sensors -> Stream to: MATLAB.';
        return;
    end

    diag.Connected = true;
    try
        diag.DeviceName = char(string(m.Device));
    catch
        diag.DeviceName = 'Android Device';
    end
    fprintf('  TERHUBUNG ke perangkat: %s\n', diag.DeviceName);

    % Uji streaming IMU + Magnetometer + GPS selama 5 detik
    fprintf('[3/4] Mengukur laju sampel IMU (100 Hz target), Magnetometer, & GPS selama 5 detik...\n');
    m.Logging = 0;
    pause(0.2);
    m.SampleRate = 100;
    m.AccelerationSensorEnabled    = 1;
    m.AngularVelocitySensorEnabled = 1;
    m.MagneticSensorEnabled        = 1;
    m.PositionSensorEnabled        = 1;
    discardlogs(m);

    m.Logging = 1;
    tLog = tic;
    pause(5.0);
    elapsedSec = toc(tLog);
    [acc, tA] = accellog(m);
    [gyr, tG] = angvellog(m);
    [mag, tM] = magfieldlog(m);
    [lat, lon, ~, ~, ~, alt, hacc] = poslog(m);

    if numel(tA) >= 2
        diag.AccelHz = (numel(tA) - 1) / max(1e-3, tA(end) - tA(1));
        diag.GravityNormMS2 = mean(vecnorm(acc, 2, 2));
    end
    if numel(tG) >= 2
        diag.GyroHz = (numel(tG) - 1) / max(1e-3, tG(end) - tG(1));
    end
    if numel(tM) >= 2
        diag.MagHz = (numel(tM) - 1) / max(1e-3, tM(end) - tM(1));
    end
    diag.GPSSamples = numel(lat);

    fprintf('  -> Durasi ukur    : %.2f detik\n', elapsedSec);
    fprintf('  -> Accelerometer  : %d sampel (%.1f Hz) | ||a|| rata-rata = %.3f m/s^2\n', ...
        size(acc, 1), diag.AccelHz, diag.GravityNormMS2);
    fprintf('  -> Gyroscope      : %d sampel (%.1f Hz)\n', size(gyr, 1), diag.GyroHz);
    fprintf('  -> Magnetometer   : %d sampel (%.1f Hz)\n', size(mag, 1), diag.MagHz);
    if ~isempty(lat)
        fprintf('  -> GPS            : %d fix | Lat=%.6f, Lon=%.6f, Alt=%.1fm, hacc=%.1fm\n', ...
            numel(lat), lat(end), lon(end), alt(end), hacc(end));
    else
        fprintf('  -> GPS            : 0 fix (wajar bila pengujian dilakukan di dalam ruangan)\n');
    end

    % Benchmark FPS riil camera(m, 'back')
    fprintf('[4/4] Mengukur FPS riil camera(m, ''back'') sebanyak %d snapshot...\n', numCameraSnapshots);
    try
        cam = camera(m, 'back');
        try
            availRes = string(cam.AvailableResolutions);
            if any(availRes == "640x480")
                cam.Resolution = '640x480';
            end
        catch
        end
        try
            cam.Autofocus = 'off';
        catch
        end
        diag.CameraResolution = char(string(cam.Resolution));

        % Warm-up 1 frame pertama
        [firstImg, ~] = snapshot(cam, 'immediate');
        imwrite(firstImg, fullfile(projectRoot, 'output', 'live_mobile_sample_frame.png'));

        latenciesMS = zeros(numCameraSnapshots, 1);
        tBurst = tic;
        for k = 1:numCameraSnapshots
            tOne = tic;
            [~, ~] = snapshot(cam, 'immediate');
            latenciesMS(k) = toc(tOne) * 1000.0;
            fprintf('     Frame %2d/%2d : %.0f ms\n', k, numCameraSnapshots, latenciesMS(k));
        end
        totalCamSec = toc(tBurst);
        diag.CameraFPS = numCameraSnapshots / totalCamSec;
        diag.CameraMeanLatencyMS = mean(latenciesMS);

        fprintf('  -> Resolusi Aktif : %s (%dx%d px)\n', diag.CameraResolution, size(firstImg, 2), size(firstImg, 1));
        fprintf('  -> Latensi Rata2  : %.1f ms/frame | FPS Riil = %.2f FPS\n', ...
            diag.CameraMeanLatencyMS, diag.CameraFPS);

        if diag.CameraFPS >= 8.0
            diag.Recommendation = 'FPS MATLAB Mobile cukup tinggi (>= 8 FPS): siap langsung pakai Mode 1 Native MATLAB Mobile!';
        elseif diag.CameraFPS >= 3.0
            diag.Recommendation = 'FPS sedang (3-8 FPS): Mode 1 Native bisa jalan bila gerak HP sangat pelan; untuk gerak normal disarankan Mode 3 Hybrid (+ Webcam/IPCam).';
        else
            diag.Recommendation = 'FPS rendah (< 3 FPS, batas HTTP snapshot MATLAB Mobile): gunakan MATLAB Mobile untuk IMU/GPS + pasang Support Package IP Camera/Webcam untuk video 20-30 FPS (Mode 3 Hybrid).';
        end
        clear cam;
    catch ME
        fprintf('  GAGAL mengakses kamera MATLAB Mobile: %s\n', ME.message);
        diag.Recommendation = 'Kamera mobiledev gagal diakses (cek izin kamera di HP atau gunakan Mode 3 Hybrid).';
    end

    m.Logging = 0;
    fprintf('--------------------------------------------------------------------\n');
    fprintf('  REKOMENDASI: %s\n', diag.Recommendation);
    fprintf('====================================================================\n');
end
