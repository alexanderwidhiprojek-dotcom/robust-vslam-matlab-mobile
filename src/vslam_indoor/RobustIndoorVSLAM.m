classdef RobustIndoorVSLAM < handle
%ROBUSTINDOORVSLAM Pipeline Visual / Visual-Inertial SLAM + Evaluasi ATE Akurat Berbasis viewIds
%   Menyempurnakan akurasi evaluasi & keandalan operasional:
%     1. Koreksi distorsi lensa (undistortImage) otomatis
%     2. Integrasi DynamicObjectFilter (3D Epipolar + Spatial Gradient Optical Flow)
%        dengan pelaporan metrik Precision/Recall terhadap Ground Truth bbox bila ada
%     3. Pelaporan eksplisit status VIO (tidak melakukan fallback diam-diam tanpa peringatan)
%     4. Evaluasi ATE RMSE memakai indeks frame keyframe asli (`viewIds` dari poses(vslam))
%        beserta pelaporan TrackingCoveragePct (bukan interpolasi linspace fiktif!)
%     5. Menyimpan keyframe images (`KeyFrameImages`) untuk verifikasi visual Loop Closure nyata.

    properties
        Intrinsics
        CameraParams = []
        IMUParams = []
        UseVisualInertial logical = false
        AutoGuardVirtualGyroVIO logical = true
        EnableDynamicFilter logical = true
        DeterministicFramePacing logical = true
        UsePriorDynamicBoxes logical = false

        % Parameter tuning monovslam
        ScaleFactor double = 1.2
        NumLevels double = 8
        MaxNumPoints double = 1000
        TrackFeatureRange double = [30, 120]
        SkipMaxFrames double = 20
        LoopClosureThreshold double = 110
        MaxConsecutiveLostFrames double = 15
    end

    properties (SetAccess = private)
        VSLAMObj = []
        VIOActive logical = false
        IsVirtualGyroDetected logical = false
        DynFilter
        FrameCount double = 0
        KeyFrameCount double = 0
        LostFrameCounter double = 0
        RecoveryCount double = 0
        SystemStatus char = 'Idle'

        % Thread-safe cache (diperbarui hanya pada hasNewKeyFrame atau setelah isDone)
        ActiveOriginTransform
        CachedLocalMapPoints double = zeros(0, 3)
        CachedLocalPoses = repmat(rigidtform3d, 0, 1)
        CachedLocalViewIds double = zeros(0, 1)
        ArchivedMapPoints double = zeros(0, 3)
        ArchivedKeyFramePoses = repmat(rigidtform3d, 0, 1)
        ArchivedViewIds double = zeros(0, 1)
        SubMapFrameOffset double = 0

        % Histori per-frame & metrik filter objek dinamis
        FrameTimestamps double = zeros(0, 1)
        FrameImagesCache cell = {}
        StaticFeatureCounts double = zeros(0, 1)
        RejectedFeatureCounts double = zeros(0, 1)
        DynTPCount double = 0
        DynFPCount double = 0
        DynFNCount double = 0
        StaticFrameFPCount double = 0
        StaticFrameTotalPts double = 0
        ProcessingTimesMS double = zeros(0, 1)
        LastOverlayRGB uint8 = uint8([])
    end

    methods
        function obj = RobustIndoorVSLAM(intrinsicsOrCamParams, imuParamsObj, options)
            if isa(intrinsicsOrCamParams, 'cameraParameters')
                obj.CameraParams = intrinsicsOrCamParams;
                obj.Intrinsics   = intrinsicsOrCamParams.Intrinsics;
            else
                obj.Intrinsics = intrinsicsOrCamParams;
            end

            if nargin >= 2 && ~isempty(imuParamsObj)
                if isstruct(imuParamsObj)
                    if isfield(imuParamsObj, 'FactorIMUParams')
                        obj.IMUParams = imuParamsObj.FactorIMUParams;
                    end
                    if isfield(imuParamsObj, 'IsVirtualGyroSuspected')
                        obj.IsVirtualGyroDetected = logical(imuParamsObj.IsVirtualGyroSuspected);
                    elseif isfield(imuParamsObj, 'GyroWhiteNoiseDensity')
                        gwd = double(imuParamsObj.GyroWhiteNoiseDensity(:)');
                        obj.IsVirtualGyroDetected = (max(gwd) / max(min(gwd), 1e-9)) > 35.0;
                    end
                else
                    obj.IMUParams = imuParamsObj;
                    try
                        if isprop(imuParamsObj, 'GyroscopeNoise')
                            gDiag = diag(double(imuParamsObj.GyroscopeNoise));
                            if numel(gDiag) == 3 && (max(gDiag) / max(min(gDiag), 1e-12)) > 400.0
                                obj.IsVirtualGyroDetected = true;
                            end
                        end
                    catch
                    end
                end
            end
            if nargin >= 3 && isstruct(options)
                fn = fieldnames(options);
                for i = 1:numel(fn)
                    if isprop(obj, fn{i})
                        obj.(fn{i}) = options.(fn{i});
                    end
                end
            end

            obj.DynFilter = DynamicObjectFilter('epipolar_flow');
            obj.reset();
        end

        function reset(obj)
            obj.releaseVSLAM();
            obj.DynFilter.reset();
            obj.FrameCount            = 0;
            obj.KeyFrameCount         = 0;
            obj.LostFrameCounter      = 0;
            obj.RecoveryCount         = 0;
            obj.SystemStatus          = 'Initializing';
            obj.ActiveOriginTransform = rigidtform3d();
            obj.CachedLocalMapPoints  = zeros(0, 3);
            obj.CachedLocalPoses      = repmat(rigidtform3d, 0, 1);
            obj.CachedLocalViewIds    = zeros(0, 1);
            obj.ArchivedMapPoints     = zeros(0, 3);
            obj.ArchivedKeyFramePoses = repmat(rigidtform3d, 0, 1);
            obj.ArchivedViewIds       = zeros(0, 1);
            obj.SubMapFrameOffset     = 0;
            obj.FrameTimestamps       = zeros(0, 1);
            obj.FrameImagesCache      = {};
            obj.StaticFeatureCounts   = zeros(0, 1);
            obj.RejectedFeatureCounts = zeros(0, 1);
            obj.DynTPCount            = 0;
            obj.DynFPCount            = 0;
            obj.DynFNCount            = 0;
            obj.StaticFrameFPCount    = 0;
            obj.StaticFrameTotalPts   = 0;
            obj.ProcessingTimesMS     = zeros(0, 1);
            obj.LastOverlayRGB        = uint8([]);
            obj.initNewVSLAMInstance();
        end

        function stepInfo = processPacket(obj, packet)
            tTimer = tic;
            rawFrame = packet.Frame;

            if ~isempty(obj.CameraParams)
                undistFrame = undistortImage(rawFrame, obj.CameraParams);
            elseif any(obj.Intrinsics.RadialDistortion ~= 0) || any(obj.Intrinsics.TangentialDistortion ~= 0)
                undistFrame = undistortImage(rawFrame, obj.Intrinsics);
            else
                undistFrame = rawFrame;
            end

            % Dynamic Object Filtering + evaluasi akurat terhadap DynamicGTBBox bila ada
            gtBox = [];
            if isfield(packet, 'DynamicGTBBox') && ~isempty(packet.DynamicGTBBox)
                gtBox = packet.DynamicGTBBox;
            end

            if obj.EnableDynamicFilter
                priorBox = [];
                if obj.UsePriorDynamicBoxes
                    priorBox = gtBox;
                end
                filtOut   = obj.DynFilter.processFrame(undistFrame, priorBox);
                slamInput = filtOut.SanitizedGray;
                obj.LastOverlayRGB = obj.DynFilter.renderOverlay(undistFrame, filtOut);
                nStatic   = filtOut.NumStaticFeatures;
                nRejected = filtOut.NumRejectedFeatures;
                obj.updateDynamicFilterAccuracy(filtOut, gtBox);
            else
                if size(undistFrame, 3) == 3
                    slamInput = im2gray(undistFrame);
                else
                    slamInput = undistFrame;
                end
                orbPts = detectORBFeatures(slamInput, 'ScaleFactor', obj.ScaleFactor, 'NumLevels', obj.NumLevels);
                nStatic   = min(orbPts.Count, obj.MaxNumPoints);
                nRejected = 0;
                if exist('insertMarker', 'file') > 0 && orbPts.Count > 0
                    visPts = orbPts.selectStrongest(min(250, orbPts.Count));
                    obj.LastOverlayRGB = insertMarker(undistFrame, visPts.Location, 'o', 'Color', 'green', 'Size', 3);
                else
                    obj.LastOverlayRGB = undistFrame;
                end
            end

            obj.FrameCount = obj.FrameCount + 1;
            obj.FrameImagesCache{obj.FrameCount, 1} = slamInput;

            if obj.VIOActive && ~isempty(obj.IMUParams) && size(packet.AccelSlice, 1) >= 2 && (obj.FrameCount - obj.SubMapFrameOffset) > 1
                addFrame(obj.VSLAMObj, slamInput, packet.GyroSlice, packet.AccelSlice);
            else
                addFrame(obj.VSLAMObj, slamInput);
            end

            % Cegah antrean internal C++ monovslam meluap (frame skipping) saat CPU sibuk / replay cepat!
            if obj.DeterministicFramePacing && mod(obj.FrameCount, 3) == 0
                tPace = tic;
                while ~isDone(obj.VSLAMObj) && toc(tPace) < 2.0
                    if hasNewKeyFrame(obj.VSLAMObj)
                        obj.syncKeyFrameCache();
                    end
                    pause(0.004);
                end
            end

            if hasNewKeyFrame(obj.VSLAMObj)
                obj.syncKeyFrameCache();
            end

            rawStatus = checkStatus(obj.VSLAMObj);
            obj.SystemStatus = obj.statusToText(rawStatus);

            isLost = (isnumeric(rawStatus) && double(rawStatus) == 3) || ...
                     contains(lower(obj.SystemStatus), 'lost');
            if isLost
                obj.LostFrameCounter = obj.LostFrameCounter + 1;
                if obj.LostFrameCounter >= obj.MaxConsecutiveLostFrames
                    obj.triggerSubMapRecovery();
                end
            else
                obj.LostFrameCounter = 0;
            end

            [allPoses, ~] = obj.getAllCameraPoses();
            obj.KeyFrameCount = numel(allPoses);
            currPosWorld = [0, 0, 0];
            if ~isempty(allPoses)
                currPosWorld = double(allPoses(end).Translation);
            end

            procMs = toc(tTimer) * 1000.0;
            tStamp = packet.Timestamp;
            if isnan(tStamp), tStamp = obj.FrameCount; end

            obj.FrameTimestamps(end+1, 1)       = tStamp;
            obj.StaticFeatureCounts(end+1, 1)   = nStatic;
            obj.RejectedFeatureCounts(end+1, 1) = nRejected;
            obj.ProcessingTimesMS(end+1, 1)     = procMs;

            stepInfo = struct( ...
                'FrameIndex', obj.FrameCount, ...
                'Timestamp', tStamp, ...
                'Status', obj.SystemStatus, ...
                'CurrentPosition', currPosWorld, ...
                'NumKeyFrames', obj.KeyFrameCount, ...
                'NumStaticFeatures', nStatic, ...
                'NumRejectedFeatures', nRejected, ...
                'ProcessingTimeMS', procMs, ...
                'OverlayRGB', obj.LastOverlayRGB);
        end

        function finishProcessing(obj)
            if ~isempty(obj.VSLAMObj)
                while ~isDone(obj.VSLAMObj)
                    if hasNewKeyFrame(obj.VSLAMObj)
                        obj.syncKeyFrameCache();
                    end
                end
                obj.syncKeyFrameCache();
            end
        end

        function xyzWorld = getAllMapPoints(obj)
            xyzActive = zeros(0, 3);
            if ~isempty(obj.CachedLocalMapPoints)
                xyzActive = transformPointsForward(obj.ActiveOriginTransform, obj.CachedLocalMapPoints);
            end
            xyzWorld = [obj.ArchivedMapPoints; xyzActive];
        end

        function [camPosesWorld, viewIdsGlobal] = getAllCameraPoses(obj)
            activeWorld = repmat(rigidtform3d, 0, 1);
            pLocal = obj.CachedLocalPoses;
            if ~isempty(pLocal)
                activeWorld = repmat(rigidtform3d, numel(pLocal), 1);
                for i = 1:numel(pLocal)
                    activeWorld(i) = rigidtform3d(obj.ActiveOriginTransform.A * pLocal(i).A);
                end
            end
            camPosesWorld = [obj.ArchivedKeyFramePoses(:); activeWorld(:)];
            viewIdsGlobal = [obj.ArchivedViewIds(:); obj.CachedLocalViewIds(:) + obj.SubMapFrameOffset];
        end

        function kfImages = getKeyFrameImages(obj)
        %GETKEYFRAMEIMAGES Mengambil citra grayscale asli untuk setiap keyframe (untuk visual loop closure)
            [~, vids] = obj.getAllCameraPoses();
            kfImages = cell(numel(vids), 1);
            for i = 1:numel(vids)
                idx = min(max(1, round(vids(i))), numel(obj.FrameImagesCache));
                if idx <= numel(obj.FrameImagesCache)
                    kfImages{i} = obj.FrameImagesCache{idx};
                end
            end
        end

        function forceSubMapSplit(obj)
        %FORCESUBMAPSPLIT Memicu mekanisme sub-map recovery secara eksplisit (untuk uji unit)
            obj.triggerSubMapRecovery();
        end

        function evalMetrics = evaluateAgainstGroundTruth(obj, dataset)
        %EVALUATEAGAINSTGROUNDTRUTH Penyelarasan Sim(3) Umeyama EKSPLISIT pada indeks frame keyframe asli (viewIds)
            obj.finishProcessing();
            [camPoses, viewIds] = obj.getAllCameraPoses();
            mapPts = obj.getAllMapPoints();
            gtTraj = dataset.GroundTruthPos;
            nFrames = size(gtTraj, 1);

            % Hitung metrik akurasi DynamicObjectFilter terhadap GT bounding box
            dynMetrics = struct( ...
                'DynamicRecall', obj.DynTPCount / max(1, obj.DynTPCount + obj.DynFNCount), ...
                'DynamicPrecision', obj.DynTPCount / max(1, obj.DynTPCount + obj.DynFPCount), ...
                'StaticFrameFalsePositiveRate', obj.StaticFrameFPCount / max(1, obj.StaticFrameTotalPts), ...
                'TP', obj.DynTPCount, 'FP', obj.DynFPCount, 'FN', obj.DynFNCount);

            % Filter viewIds yang valid pada rentang Ground Truth
            validMask = (viewIds >= 1) & (viewIds <= nFrames);
            validIds  = viewIds(validMask);
            validPoses = camPoses(validMask);

            if numel(validIds) < 4 || isempty(gtTraj)
                evalMetrics = struct( ...
                    'Initialized', false, ...
                    'VIOActive', obj.VIOActive, ...
                    'ATE_RMSE_m', Inf, ...
                    'ATE_Mean_m', Inf, ...
                    'ATE_Max_m', Inf, ...
                    'ATE_PerKeyFrame_m', inf(numel(validIds), 1), ...
                    'TrackingCoveragePct', 0.0, ...
                    'KeyFrameViewIds', validIds, ...
                    'ScaleFactor', 1.0, ...
                    'AlignmentRotation', eye(3), ...
                    'AlignmentTranslation', [0, 0, 0], ...
                    'AlignedTrajectory', zeros(0, 3), ...
                    'GroundTruthAtKeyFrames', zeros(0, 3), ...
                    'GroundTruthTrajectory', gtTraj, ...
                    'AlignedMapPoints', mapPts, ...
                    'AlignedCameraPoses', validPoses, ...
                    'NumKeyFrames', numel(validPoses), ...
                    'NumMapPoints', size(mapPts, 1), ...
                    'MeanFPS', 1000.0 / max(1e-3, mean(obj.ProcessingTimesMS)), ...
                    'TotalRejectedDynamicFeatures', sum(obj.RejectedFeatureCounts), ...
                    'DynamicMaskMetrics', dynMetrics, ...
                    'RecoveryCount', obj.RecoveryCount);
                return;
            end

            P_est = vertcat(validPoses.Translation);
            P_gt  = gtTraj(validIds, :);

            [s, R_align, t_align] = obj.umeyamaSim3Alignment(double(P_est), double(P_gt), ~obj.VIOActive);

            alignedKF = bsxfun(@plus, s * (double(P_est) * R_align'), t_align);
            ateErrors = vecnorm(alignedKF - P_gt, 2, 2);
            ateRMSE   = sqrt(mean(ateErrors.^2));

            if ~isempty(mapPts)
                alignedPts = bsxfun(@plus, s * (double(mapPts) * R_align'), t_align);
            else
                alignedPts = zeros(0, 3);
            end

            alignedPoses = repmat(rigidtform3d, numel(validPoses), 1);
            for k = 1:numel(validPoses)
                R_k = R_align * double(validPoses(k).R);
                t_k = (s * (R_align * double(validPoses(k).Translation(:))) + t_align(:))';
                alignedPoses(k) = rigidtform3d(R_k, t_k);
            end

            coveragePct = 100.0 * (max(validIds) - min(validIds) + 1) / max(1, nFrames);

            evalMetrics = struct( ...
                'Initialized', true, ...
                'VIOActive', obj.VIOActive, ...
                'ATE_RMSE_m', ateRMSE, ...
                'ATE_Mean_m', mean(ateErrors), ...
                'ATE_Max_m', max(ateErrors), ...
                'ATE_PerKeyFrame_m', ateErrors, ...
                'TrackingCoveragePct', coveragePct, ...
                'KeyFrameViewIds', validIds, ...
                'ScaleFactor', s, ...
                'AlignmentRotation', R_align, ...
                'AlignmentTranslation', t_align, ...
                'AlignedTrajectory', alignedKF, ...
                'GroundTruthAtKeyFrames', P_gt, ...
                'GroundTruthTrajectory', gtTraj, ...
                'AlignedMapPoints', alignedPts, ...
                'AlignedCameraPoses', alignedPoses, ...
                'NumKeyFrames', numel(validPoses), ...
                'NumMapPoints', size(alignedPts, 1), ...
                'MeanFPS', 1000.0 / max(1e-3, mean(obj.ProcessingTimesMS)), ...
                'TotalRejectedDynamicFeatures', sum(obj.RejectedFeatureCounts), ...
                'DynamicMaskMetrics', dynMetrics, ...
                'RecoveryCount', obj.RecoveryCount);
        end

        function releaseVSLAM(obj)
            if ~isempty(obj.VSLAMObj)
                try
                    tWait = tic;
                    while ~isDone(obj.VSLAMObj) && toc(tWait) < 3.0
                        pause(0.01);
                    end
                    delete(obj.VSLAMObj);
                catch
                end
                obj.VSLAMObj = [];
            end
        end

        function delete(obj)
            obj.releaseVSLAM();
        end
    end

    methods (Access = private)
        function syncKeyFrameCache(obj)
            ptsTmp = mapPoints(obj.VSLAMObj);
            if ~isempty(ptsTmp)
                obj.CachedLocalMapPoints = double(ptsTmp);
            end
            [posesTmp, viewIdsTmp] = poses(obj.VSLAMObj);
            if ~isempty(posesTmp)
                obj.CachedLocalPoses   = posesTmp;
                obj.CachedLocalViewIds = double(viewIdsTmp(:));
            end
        end

        function updateDynamicFilterAccuracy(obj, filtOut, gtBox)
            if isempty(gtBox)
                obj.StaticFrameFPCount  = obj.StaticFrameFPCount + filtOut.NumRejectedFeatures;
                obj.StaticFrameTotalPts = obj.StaticFrameTotalPts + filtOut.NumStaticFeatures + filtOut.NumRejectedFeatures;
                return;
            end
            % Cek titik fitur yang benar-benar berada di dalam GT bounding box objek bergerak
            inBox = @(pts) (pts.Count > 0) & ...
                (pts.Location(:, 1) >= gtBox(1) - 10) & (pts.Location(:, 1) <= gtBox(1) + gtBox(3) + 10) & ...
                (pts.Location(:, 2) >= gtBox(2) - 10) & (pts.Location(:, 2) <= gtBox(2) + gtBox(4) + 10);

            if filtOut.RejectedORBPoints.Count > 0
                rejIn = inBox(filtOut.RejectedORBPoints);
                obj.DynTPCount = obj.DynTPCount + sum(rejIn);
                obj.DynFPCount = obj.DynFPCount + sum(~rejIn);
            end
            if filtOut.StaticORBPoints.Count > 0
                statIn = inBox(filtOut.StaticORBPoints);
                obj.DynFNCount = obj.DynFNCount + sum(statIn);
            end
        end

        function initNewVSLAMInstance(obj)
            obj.VIOActive = false;
            if obj.UseVisualInertial
                if isempty(obj.IMUParams)
                    warning('RobustIndoorVSLAM:MissingIMUParams', ...
                        'UseVisualInertial=true tetapi IMUParams kosong; beralih ke mode Visual-Only.');
                elseif obj.AutoGuardVirtualGyroVIO && obj.IsVirtualGyroDetected
                    warning('RobustIndoorVSLAM:VirtualGyroGuard', ...
                        ['Virtual/Software-Fused Gyroscope terdeteksi! Pre-integrasi VIO dinonaktifkan otomatis ', ...
                         '(beralih ke Visual-Only monovslam) untuk mencegah divergensi skala/pose.']);
                else
                    try
                        obj.VSLAMObj = monovslam(obj.Intrinsics, obj.IMUParams, ...
                            'ScaleFactor', obj.ScaleFactor, ...
                            'NumLevels', obj.NumLevels, ...
                            'MaxNumPoints', obj.MaxNumPoints, ...
                            'TrackFeatureRange', obj.TrackFeatureRange, ...
                            'SkipMaxFrames', obj.SkipMaxFrames, ...
                            'LoopClosureThreshold', obj.LoopClosureThreshold);
                        obj.VIOActive = true;
                        return;
                    catch ME
                        warning('RobustIndoorVSLAM:VIOFallback', ...
                            'Inisialisasi VIO monovslam gagal (%s); beralih ke mode Visual-Only.', ME.message);
                    end
                end
            end

            obj.VSLAMObj = monovslam(obj.Intrinsics, ...
                'ScaleFactor', obj.ScaleFactor, ...
                'NumLevels', obj.NumLevels, ...
                'MaxNumPoints', obj.MaxNumPoints, ...
                'TrackFeatureRange', obj.TrackFeatureRange, ...
                'SkipMaxFrames', obj.SkipMaxFrames, ...
                'LoopClosureThreshold', obj.LoopClosureThreshold);
        end

        function triggerSubMapRecovery(obj)
            obj.finishProcessing();
            currPts = obj.getAllMapPoints();
            [currPoses, currVids] = obj.getAllCameraPoses();
            obj.ArchivedMapPoints     = currPts;
            obj.ArchivedKeyFramePoses = currPoses;
            obj.ArchivedViewIds       = currVids;

            if ~isempty(currPoses)
                obj.ActiveOriginTransform = currPoses(end);
            end

            obj.SubMapFrameOffset    = obj.FrameCount;
            obj.CachedLocalMapPoints = zeros(0, 3);
            obj.CachedLocalPoses     = repmat(rigidtform3d, 0, 1);
            obj.CachedLocalViewIds   = zeros(0, 1);
            obj.releaseVSLAM();
            obj.initNewVSLAMInstance();
            obj.LostFrameCounter = 0;
            obj.RecoveryCount    = obj.RecoveryCount + 1;
            obj.SystemStatus     = sprintf('Relocalizing (Sub-Map #%d - Monocular scale reset)', obj.RecoveryCount + 1);
        end

        function txt = statusToText(~, st)
            if isnumeric(st)
                switch double(st)
                    case 0, txt = 'Waiting for Frames';
                    case 1, txt = 'Initializing Map';
                    case 2, txt = 'Tracking OK';
                    case 3, txt = 'Track Lost';
                    otherwise, txt = sprintf('Status %d', double(st));
                end
            else
                txt = char(string(st));
            end
        end
    end

    methods (Static)
        function [scale, R, t] = umeyamaSim3Alignment(srcNx3, dstNx3, estimateScale)
            if nargin < 3, estimateScale = true; end
            muSrc = mean(srcNx3, 1);
            muDst = mean(dstNx3, 1);
            X = bsxfun(@minus, srcNx3, muSrc);
            Y = bsxfun(@minus, dstNx3, muDst);
            n = size(X, 1);
            Sigma = (Y' * X) / n;
            [U, D, V] = svd(Sigma);
            S = eye(3);
            if det(U) * det(V) < 0
                S(3, 3) = -1;
            end
            R = U * S * V';
            varSrc = sum(sum(X.^2, 2)) / n;
            if estimateScale && varSrc > 1e-9
                scale = trace(D * S) / varSrc;
            else
                scale = 1.0;
            end
            t = muDst - scale * (muSrc * R');
        end
    end
end
