function envInfo = startup_project(verbose)
%STARTUP_PROJECT Inisialisasi environment Robust VSLAM & Mobile Streaming Suite
%   Menambahkan seluruh sub-folder proyek ke MATLAB search path, membuat
%   folder kerja yang dibutuhkan, dan memeriksa ketersediaan Toolbox/Add-On
%   pada instalasi MATLAB lokal.
%
%   Contoh penggunaan:
%       envInfo = startup_project();

    if nargin < 1
        verbose = true;
    end

    projectRoot = fileparts(mfilename('fullpath'));

    % Daftar sub-direktori wajib
    codeDirs = {
        projectRoot
        fullfile(projectRoot, 'src', 'streaming')
        fullfile(projectRoot, 'src', 'calibration')
        fullfile(projectRoot, 'src', 'fusion_outdoor')
        fullfile(projectRoot, 'src', 'vslam_indoor')
        fullfile(projectRoot, 'src', 'mapping_nav')
        fullfile(projectRoot, 'app')
        fullfile(projectRoot, 'demos')
        fullfile(projectRoot, 'tests')
    };

    workDirs = {
        fullfile(projectRoot, 'data')
        fullfile(projectRoot, 'data', 'sessions')
        fullfile(projectRoot, 'data', 'synthetic')
        fullfile(projectRoot, 'calibration_data')
        fullfile(projectRoot, 'output')
        fullfile(projectRoot, 'output', 'pointclouds')
        fullfile(projectRoot, 'output', 'maps')
        fullfile(projectRoot, 'output', 'figures')
    };

    for i = 1:numel(codeDirs)
        if ~isfolder(codeDirs{i})
            mkdir(codeDirs{i});
        end
        addpath(codeDirs{i});
    end

    for i = 1:numel(workDirs)
        if ~isfolder(workDirs{i})
            mkdir(workDirs{i});
        end
    end

    % Deteksi fitur & versi MATLAB
    v = ver('MATLAB');
    envInfo = struct();
    envInfo.ProjectRoot      = projectRoot;
    envInfo.MatlabRelease    = v.Release;
    envInfo.MatlabVersion    = v.Version;
    envInfo.HasCVT           = ~isempty(ver('vision'));
    envInfo.HasNav           = ~isempty(ver('nav'));
    envInfo.HasSFTT          = ~isempty(ver('fusion'));
    envInfo.HasMonoVSLAM     = (exist('monovslam', 'file') > 0) || (exist('monovslam', 'class') > 0);
    envInfo.HasFactorIMU     = (exist('factorIMUParameters', 'file') > 0) || (exist('factorIMUParameters', 'class') > 0);
    envInfo.HasAllanVar      = (exist('allanvar', 'file') > 0);
    envInfo.HasINSAsync      = (exist('insfilterAsync', 'file') > 0) || (exist('insfilterAsync', 'class') > 0);
    envInfo.HasIPCam         = (exist('ipcam', 'file') > 0) || (exist('ipcam', 'class') > 0);
    envInfo.HasWebcam        = (exist('webcam', 'file') > 0) || (exist('webcam', 'class') > 0);
    % Cek support package sungguhan (karena mobiledev.m bawaan MATLAB adalah stub!)
    envInfo.HasMobileDev = false;
    try
        spInstalled = matlabshared.supportpkg.getInstalled;
        if ~isempty(spInstalled)
            spNames = string({spInstalled.Name});
            envInfo.HasMobileDev = any(contains(spNames, 'Android Sensors', 'IgnoreCase', true)) || ...
                                   any(contains(spNames, 'iOS Sensors', 'IgnoreCase', true));
        end
    catch
        envInfo.HasMobileDev = false;
    end
    envInfo.HasPoseGraph3D   = (exist('poseGraph3D', 'file') > 0) || (exist('poseGraph3D', 'class') > 0);
    envInfo.HasIMUFilter     = (exist('imufilter', 'file') > 0) || (exist('imufilter', 'class') > 0);
    envInfo.HasOccupancyMap  = (exist('occupancyMap', 'file') > 0) || (exist('occupancyMap', 'class') > 0);
    envInfo.HasAStarPlanner  = (exist('plannerAStarGrid', 'file') > 0) || (exist('plannerAStarGrid', 'class') > 0);

    % Cek apakah monovslam mendukung VIO (R2024a+ menerima factorIMUParameters)
    envInfo.HasMonoVIO = false;
    if envInfo.HasMonoVSLAM && envInfo.HasFactorIMU
        try
            testIntr = cameraIntrinsics([500 500], [320 240], [480 640]);
            testIMU  = factorIMUParameters('SampleRate', 100);
            tmpObj   = monovslam(testIntr, testIMU); %#ok<NASGU>
            clear tmpObj;
            envInfo.HasMonoVIO = true;
        catch
            envInfo.HasMonoVIO = false;
        end
    end

    if verbose
        fprintf('\n====================================================================\n');
        fprintf('  ROBUST VSLAM & MULTI-SENSOR FUSION SUITE (MATLAB + ANDROID)\n');
        fprintf('====================================================================\n');
        fprintf('  Project Root         : %s\n', envInfo.ProjectRoot);
        fprintf('  MATLAB Release       : %s (%s)\n', envInfo.MatlabRelease, envInfo.MatlabVersion);
        fprintf('--------------------------------------------------------------------\n');
        fprintf('  [%s] Computer Vision Toolbox\n', tfMark(envInfo.HasCVT));
        fprintf('  [%s] Navigation Toolbox (poseGraph3D + optimizePoseGraph + A*)\n', tfMark(envInfo.HasNav && envInfo.HasPoseGraph3D));
        fprintf('  [%s] Sensor Fusion & Tracking Toolbox (allanvar + imufilter)\n', tfMark(envInfo.HasSFTT && envInfo.HasIMUFilter));
        fprintf('  [%s] monovslam (Built-in C++ ORB-SLAM) | VIO Support: [%s]\n', ...
            tfMark(envInfo.HasMonoVSLAM), tfMark(envInfo.HasMonoVIO));
        fprintf('  [%s] MATLAB Mobile (mobiledev)        | USB Webcam : [%s]\n', ...
            tfMark(envInfo.HasMobileDev), tfMark(envInfo.HasWebcam));
        fprintf('====================================================================\n');
        fprintf('  Perintah Cepat (MathWorks Challenge Project #213):\n');
        fprintf('    1. RobustVSLAMApp             -> Buka GUI Dashboard Utama (5 Tab)\n');
        fprintf('    2. run_challenge213_workflow  -> Jalankan 5-Step Workflow Resmi #213\n');
        fprintf('    3. demo_live_matlab_mobile    -> Live Streaming dari HP MATLAB Mobile\n');
        fprintf('====================================================================\n\n');
    end
end

function s = tfMark(flag)
    if flag
        s = 'OK';
    else
        s = '--';
    end
end
