function calibResult = calibrateMobileCamera(imageFolderOrFiles, squareSizeMM, options)
%CALIBRATEMOBILECAMERA Kalibrasi Intrinsik & Distorsi Lensa Kamera Smartphone Android
%   Memperbaiki keterbatasan repo jayanthp101 dengan mengaktifkan estimasi
%   Tangential Distortion + 3 koefisien Radial Distortion + penolakan otomatis
%   frame papan catur yang blur (reprojection error tinggi).
%
%   Input:
%     imageFolderOrFiles : Path folder berisi foto papan catur (.jpg/.png) atau cell array file
%     squareSizeMM       : Ukuran kotak papan catur dalam milimeter (default: 25 mm)
%     options            : Struct opsional:
%                          .MaxReprojErrorPx (default: 0.85)
%                          .SaveFilePath     (default: '')
%
%   Output:
%     calibResult        : Struct berisi CameraParams, Intrinsics, MeanReprojError, dll.

    if nargin < 2 || isempty(squareSizeMM)
        squareSizeMM = 25.0;
    end
    if nargin < 3 || ~isstruct(options)
        options = struct();
    end
    if ~isfield(options, 'MaxReprojErrorPx'), options.MaxReprojErrorPx = 0.85; end
    if ~isfield(options, 'SaveFilePath'),     options.SaveFilePath = '';       end

    if ischar(imageFolderOrFiles) || isstring(imageFolderOrFiles)
        folderPath = char(imageFolderOrFiles);
        exts = {'*.jpg', '*.jpeg', '*.png', '*.bmp'};
        allFiles = {};
        for k = 1:numel(exts)
            d = dir(fullfile(folderPath, exts{k}));
            for j = 1:numel(d)
                allFiles{end+1} = fullfile(d(j).folder, d(j).name); %#ok<AGROW>
            end
        end
        imageFileNames = allFiles;
    else
        imageFileNames = cellstr(imageFolderOrFiles);
    end

    if numel(imageFileNames) < 5
        error('calibrateMobileCamera:TooFewImages', ...
            'Minimal dibutuhkan 5 foto papan catur (ditemukan %d). Disarankan 15-25 foto dari berbagai sudut.', ...
            numel(imageFileNames));
    end

    detector = vision.calibration.monocular.CheckerboardDetector();
    [imagePoints, imagesUsed] = detectPatternPoints(detector, imageFileNames);
    usedFileNames = imageFileNames(imagesUsed);

    if size(imagePoints, 3) < 4
        error('calibrateMobileCamera:DetectionFailed', ...
            'Papan catur hanya terdeteksi pada %d foto. Pastikan pencahayaan cukup & autofocus dikunci.', ...
            size(imagePoints, 3));
    end

    sampleImg = imread(usedFileNames{1});
    imgSize   = [size(sampleImg, 1), size(sampleImg, 2)];
    worldPts  = generateWorldPoints(detector, 'SquareSize', squareSizeMM);

    % Tahap 1: Estimasi awal lengkap (Radial 3 koef + Tangential Distortion)
    [cameraParams, validIdx, estimationErrors] = estimateCameraParameters( ...
        imagePoints, worldPts, ...
        'EstimateSkew', false, ...
        'EstimateTangentialDistortion', true, ...
        'NumRadialDistortionCoefficients', 3, ...
        'WorldUnits', 'millimeters', ...
        'ImageSize', imgSize);

    imagePoints = imagePoints(:, :, validIdx);
    usedFileNames = usedFileNames(validIdx);

    % Tahap 2: Auto-reject frame blur dengan reprojection error per-frame > threshold
    perFrameErr = squeeze(mean(vecnorm(cameraParams.ReprojectionErrors, 2, 2), 1));
    keepMask = perFrameErr <= options.MaxReprojErrorPx;
    rejectedCount = sum(~keepMask);

    if rejectedCount > 0 && sum(keepMask) >= 5
        imagePoints   = imagePoints(:, :, keepMask);
        usedFileNames = usedFileNames(keepMask);
        [cameraParams, ~, estimationErrors] = estimateCameraParameters( ...
            imagePoints, worldPts, ...
            'EstimateSkew', false, ...
            'EstimateTangentialDistortion', true, ...
            'NumRadialDistortionCoefficients', 3, ...
            'WorldUnits', 'millimeters', ...
            'ImageSize', imgSize);
    else
        rejectedCount = 0;
    end

    calibResult = struct();
    calibResult.CameraParams       = cameraParams;
    calibResult.Intrinsics         = cameraParams.Intrinsics;
    calibResult.EstimationErrors   = estimationErrors;
    calibResult.MeanReprojErrorPx  = cameraParams.MeanReprojectionError;
    calibResult.NumImagesAccepted  = numel(usedFileNames);
    calibResult.NumImagesRejected  = rejectedCount;
    calibResult.AcceptedFiles      = usedFileNames;
    calibResult.ImageSize          = imgSize;

    if ~isempty(options.SaveFilePath)
        [saveDir, ~, ~] = fileparts(options.SaveFilePath);
        if ~isempty(saveDir) && ~isfolder(saveDir)
            mkdir(saveDir);
        end
        intrinsics = cameraParams.Intrinsics; %#ok<NASGU>
        save(options.SaveFilePath, 'cameraParams', 'intrinsics', 'calibResult');
    end
end
