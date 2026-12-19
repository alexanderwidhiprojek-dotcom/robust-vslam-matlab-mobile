function calibResult = captureCalibrationImages(sourceType, numTargetPhotos, squareSizeMM, outputFolder)
%CAPTURECALIBRATIONIMAGES Ambil Foto Papan Catur Langsung dari MATLAB Mobile / Webcam & Kalibrasi
%   Implementasi Step 2 MathWorks Challenge #213:
%     - Mengambil foto papan catur langsung dari kamera HP Android via
%       MATLAB Mobile (`camera(mobiledev,'back')`, Autofocus='off', 640x480)
%       ATAU Webcam laptop/USB (`webcam`).
%     - Langsung memverifikasi deteksi sudut papan catur di setiap jepretan
%       sehingga foto buram/gagal otomatis ditolak di tempat.
%     - Langsung menjalankan `calibrateMobileCamera()` dan menyimpan hasilnya
%       ke `calibration_data/mobile_camera_params.mat`.
%
%   Contoh penggunaan:
%     calibResult = captureCalibrationImages('matlab_mobile', 18, 25);
%     calibResult = captureCalibrationImages('webcam', 18, 25);

    if nargin < 1 || isempty(sourceType),      sourceType = 'matlab_mobile'; end
    if nargin < 2 || isempty(numTargetPhotos), numTargetPhotos = 18;         end
    if nargin < 3 || isempty(squareSizeMM),    squareSizeMM = 25.0;          end

    projectRoot = fileparts(fileparts(fileparts(mfilename('fullpath'))));
    if nargin < 4 || isempty(outputFolder)
        outputFolder = fullfile(projectRoot, 'calibration_data', 'checkerboard_captures');
    end
    if ~isfolder(outputFolder)
        mkdir(outputFolder);
    end

    mgr = MobileStreamManager();
    switch lower(char(sourceType))
        case 'matlab_mobile'
            mgr.SourceMode         = 'matlab_mobile_native';
            mgr.EnableMobileCamera = true;
            mgr.TargetResolution   = '640x480';
            mgr.connect();
        case 'webcam'
            mgr.SourceMode = 'hybrid_mobiledev_ipcam';
            mgr.connect('webcam');
        otherwise
            mgr.SourceMode = 'ipwebcam_lan_only';
            mgr.connect(sourceType);
    end

    fprintf('=== CAPTURE KALIBRASI KAMERA (%s) ===\n', upper(char(sourceType)));
    fprintf('Arahkan kamera ke papan catur (%g mm) dari berbagai sudut & jarak.\n', squareSizeMM);
    fprintf('Target foto valid: %d foto.\n', numTargetPhotos);

    fig = figure('Name', 'Live Checkerboard Calibration Capture', 'Color', 'w');
    acceptedFiles = {};
    attemptCount  = 0;

    try
        while numel(acceptedFiles) < numTargetPhotos && ishandle(fig)
            attemptCount = attemptCount + 1;
            [pkt, ~] = mgr.readNextPacket();
            if isempty(pkt.Frame), continue; end

            [imgPts, boardSize] = detectCheckerboardPoints(pkt.Frame);
            imshow(pkt.Frame);
            if ~isempty(imgPts) && all(boardSize >= 4)
                hold on;
                plot(imgPts(:, 1), imgPts(:, 2), 'go', 'MarkerSize', 5, 'LineWidth', 1.4);
                hold off;
                idx = numel(acceptedFiles) + 1;
                fName = fullfile(outputFolder, sprintf('calib_%03d.png', idx));
                imwrite(pkt.Frame, fName);
                acceptedFiles{end+1} = fName; %#ok<AGROW>
                title(sprintf('TERDETEKSI (%dx%d)! Foto Tersimpan: %d / %d — Geser Sudut!', ...
                    boardSize(1), boardSize(2), idx, numTargetPhotos), 'Color', [0, 0.55, 0]);
                fprintf('  [%2d/%2d] Papan catur terdeteksi (%d titik) -> disimpan.\n', ...
                    idx, numTargetPhotos, size(imgPts, 1));
                pause(1.2); % Beri waktu pengguna memiringkan papan catur ke sudut baru
            else
                title(sprintf('Mencari papan catur... (Tersimpan: %d / %d)', ...
                    numel(acceptedFiles), numTargetPhotos), 'Color', [0.8, 0.2, 0]);
                pause(0.35);
            end
            drawnow;
        end
    catch ME
        mgr.disconnect();
        if ishandle(fig), close(fig); end
        rethrow(ME);
    end

    mgr.disconnect();
    if ishandle(fig), close(fig); end

    if numel(acceptedFiles) < 5
        error('captureCalibrationImages:InsufficientPhotos', ...
            'Hanya %d foto valid yang tersimpan (minimal 5).', numel(acceptedFiles));
    end

    saveMatPath = fullfile(projectRoot, 'calibration_data', 'mobile_camera_params.mat');
    calibResult = calibrateMobileCamera(acceptedFiles, squareSizeMM, ...
        struct('MaxReprojErrorPx', 0.85, 'SaveFilePath', saveMatPath));

    fprintf('=== KALIBRASI SELESAI! Mean Reprojection Error = %.4f px ===\n', calibResult.MeanReprojErrorPx);
    fprintf('Parameter intrinsik tersimpan di: %s\n', saveMatPath);
end
