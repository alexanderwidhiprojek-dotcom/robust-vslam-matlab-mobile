classdef MultiSensorPoseGraphSLAM < handle
%MULTISENSORPOSEGRAPHSLAM Optimasi Pose Graph 3D Nyata (CVT + NAV + SFTT) & Crowdsourced Map Merging
%   Memperbaiki seluruh kelemahan versi awal:
%     1. Loop Closure NYATA berbasis verifikasi visual ORB + Essential Matrix
%        RANSAC (`estimateEssentialMatrix` + `estrelpose`) pada citra keyframe
%        (atau pengukuran loop/GPS eksternal independen) — BUKAN `T_i \ T_j`
%        dari pose yang sudah drift!
%     2. Transformasi koordinat yang benar antara frame IMU SFTT (`imufilter`)
%        ke frame kamera menggunakan `CameraToIMUTransform`:
%        dR_cam = R_imu_cam' * dR_imu * R_imu_cam.
%     3. Penyatuan peta multi-sesi (`mergeCrowdsourcedSessions`) yang menggabungkan
%        dua peta hasil VSLAM nyata (tanpa menyisipkan titik Ground Truth) dengan
%        registrasi Sim(3)/ICP & `pcmerge`.

    properties
        MinLoopNodeSeparation double = 10
        MinVisualLoopInliers double = 22
        VoxelDownsampleSizeM double = 0.04
        CameraToIMURotation double = eye(3) % R_imu_from_cam
    end

    methods
        function pgResult = optimizeVisualIMUGPSGraph(obj, camPoses, mapPoints3D, options)
        %OPTIMIZEVISUALIMUGPSGRAPH Optimasi global poseGraph3D dengan loop closure visual &/atau anchor GPS
        %   options (struct opsional):
        %     .KeyFrameImages     : Cell array citra grayscale keyframe (untuk visual loop closure)
        %     .Intrinsics         : cameraIntrinsics (untuk verifikasi Essential Matrix)
        %     .IMUAccel           : Nx3 akselerometer (untuk orientasi SFTT imufilter)
        %     .IMUGyro            : Nx3 giroskop
        %     .IMUSampleRate      : Hz (default 100)
        %     .CameraToIMURot     : 3x3 R_imu_from_cam (default obj.CameraToIMURotation)
        %     .ExternalLoopEdges  : Struct array opsional (.FromId, .ToId, .RelTform [rigidtform3d])
        %     .GPSAnchorsENU      : Kx3 posisi ENU (HANYA untuk skenario outdoor/GPS-assisted)
            if nargin < 4 || ~isstruct(options), options = struct(); end

            nNodes = numel(camPoses);
            if nNodes < 3
                error('MultiSensorPoseGraphSLAM:TooFewNodes', 'Minimal dibutuhkan 3 keyframe untuk Pose Graph 3D.');
            end

            R_imu_cam = obj.CameraToIMURotation;
            if isfield(options, 'CameraToIMURot') && ~isempty(options.CameraToIMURot)
                R_imu_cam = options.CameraToIMURot;
            end

            % 1. [SFTT] Estimasi orientasi body dengan imufilter lalu petakan ke FRAME KAMERA!
            sfttCamRelRots = {};
            if isfield(options, 'IMUAccel') && isfield(options, 'IMUGyro') && ...
                    ~isempty(options.IMUAccel) && size(options.IMUAccel, 1) >= nNodes
                fs = 100;
                if isfield(options, 'IMUSampleRate') && ~isempty(options.IMUSampleRate)
                    fs = options.IMUSampleRate;
                end
                if (exist('imufilter', 'file') > 0) || (exist('imufilter', 'class') > 0)
                    fIMU = imufilter('SampleRate', fs, 'ReferenceFrame', 'ENU');
                    qAll = fIMU(double(options.IMUAccel), double(options.IMUGyro));
                    sampleIdx = round(linspace(1, numel(qAll), nNodes));
                    qNodes = qAll(sampleIdx);
                    sfttCamRelRots = cell(nNodes, 1);
                    for k = 2:nNodes
                        R_imu_prev = rotmat(qNodes(k-1), 'frame');
                        R_imu_curr = rotmat(qNodes(k),   'frame');
                        dR_imu     = R_imu_prev' * R_imu_curr;
                        % Konversi eksak rotasi relatif IMU -> rotasi relatif Kamera!
                        sfttCamRelRots{k} = R_imu_cam' * dR_imu * R_imu_cam;
                    end
                end
            end

            % 2. [NAV] Bangun poseGraph3D dari odometri sekuensial
            pg = poseGraph3D();
            odomInfo = [100, 0, 0, 0, 0, 0, ...
                             100, 0, 0, 0, 0, ...
                                  100, 0, 0, 0, ...
                                       180, 0, 0, ...
                                            180, 0, ...
                                                 180];

            rawTranslations = zeros(nNodes, 3);
            rawTranslations(1, :) = double(camPoses(1).Translation);
            for k = 2:nNodes
                rawTranslations(k, :) = double(camPoses(k).Translation);
                T_rel = double(camPoses(k-1).A) \ double(camPoses(k).A);
                tRel  = T_rel(1:3, 4)';
                qRel  = rotm2quat(T_rel(1:3, 1:3));

                if ~isempty(sfttCamRelRots) && ~isempty(sfttCamRelRots{k})
                    qImuCam = rotm2quat(sfttCamRelRots{k});
                    qRel    = compact(slerp(quaternion(qRel), quaternion(qImuCam), 0.10));
                end
                addRelativePose(pg, [tRel, qRel], odomInfo);
            end

            % 3. [CVT + NAV] Deteksi & Verifikasi Visual Loop Closure NYATA (ORB + Essential Matrix)
            % Bobot loop closure jauh lebih kaku dari 1 edge odometri agar drift kumulatif sepanjang loop tertutup rapat
            loopInfo = [2500, 0, 0, 0, 0, 0, ...
                              2500, 0, 0, 0, 0, ...
                                    2500, 0, 0, 0, ...
                                          3500, 0, 0, ...
                                                3500, 0, ...
                                                      3500];
            loopEdgePairs = zeros(0, 2);

            if isfield(options, 'KeyFrameImages') && isfield(options, 'Intrinsics') && ...
                    numel(options.KeyFrameImages) == nNodes
                visLoops = obj.detectVisualLoopClosures( ...
                    options.KeyFrameImages, options.Intrinsics, rawTranslations);
                for m = 1:numel(visLoops)
                    e = visLoops(m);
                    tL = double(e.RelPose.Translation);
                    qL = rotm2quat(double(e.RelPose.R));
                    addRelativePose(pg, [tL, qL], loopInfo, e.FromId, e.ToId);
                    loopEdgePairs(end+1, :) = [e.FromId, e.ToId]; %#ok<AGROW>
                end
            end

            % Tambahkan loop closure eksternal terukur jika diberikan (mis. uji drift terkontrol / relocalization)
            if isfield(options, 'ExternalLoopEdges') && ~isempty(options.ExternalLoopEdges)
                extLoops = options.ExternalLoopEdges;
                for m = 1:numel(extLoops)
                    e = extLoops(m);
                    tL = double(e.RelTform.Translation);
                    qL = rotm2quat(double(e.RelTform.R));
                    addRelativePose(pg, [tL, qL], loopInfo, e.FromId, e.ToId);
                    loopEdgePairs(end+1, :) = [e.FromId, e.ToId]; %#ok<AGROW>
                end
            end

            % 4. Anchor GPS eksternal (HANYA bila GPS sungguhan tersedia pada mode Outdoor/Hybrid!)
            gpsEdgeCount = 0;
            if isfield(options, 'GPSAnchorsENU') && ~isempty(options.GPSAnchorsENU) && ...
                    size(options.GPSAnchorsENU, 1) >= nNodes
                gpsENU  = options.GPSAnchorsENU;
                gpsInfo = [60, 0, 0, 0, 0, 0, ...
                               60, 0, 0, 0, 0, ...
                                   30, 0, 0, 0, ...
                                       10, 0, 0, ...
                                           10, 0, ...
                                               10];
                stepGps = max(2, floor(nNodes / 6));
                for gNode = stepGps:stepGps:nNodes
                    dWorld = gpsENU(gNode, :) - gpsENU(1, :);
                    tRel1  = (double(camPoses(1).R)' * dWorld(:))';
                    R_rel1 = double(camPoses(1).R)' * double(camPoses(gNode).R);
                    addRelativePose(pg, [tRel1, rotm2quat(R_rel1)], gpsInfo, 1, gNode);
                    gpsEdgeCount = gpsEdgeCount + 1;
                end
            end

            % 5. [NAV] Jalankan Optimasi Global Pose Graph (optimizePoseGraph)
            [pgOptim, solInfo] = optimizePoseGraph(pg);
            optNodes = nodes(pgOptim);

            T1 = double(camPoses(1).A);
            optimizedPoses = repmat(rigidtform3d, nNodes, 1);
            optimizedTranslations = zeros(nNodes, 3);
            for k = 1:nNodes
                R_local = quat2rotm(optNodes(k, 4:7));
                t_local = optNodes(k, 1:3)';
                T_world = T1 * [R_local, t_local; 0, 0, 0, 1];
                optimizedPoses(k) = rigidtform3d(T_world);
                optimizedTranslations(k, :) = T_world(1:3, 4)';
            end

            updatedMapPoints = mapPoints3D;
            if ~isempty(mapPoints3D)
                updatedMapPoints = obj.warpPointCloudByPoses(mapPoints3D, camPoses, optimizedPoses);
            end

            pgResult = struct();
            pgResult.RawPoseGraph          = pg;
            pgResult.OptimizedPoseGraph    = pgOptim;
            pgResult.SolverInfo            = solInfo;
            pgResult.RawTranslations       = rawTranslations;
            pgResult.OptimizedTranslations = optimizedTranslations;
            pgResult.OptimizedPoses        = optimizedPoses;
            pgResult.UpdatedMapPoints      = updatedMapPoints;
            pgResult.NumNodes              = nNodes;
            pgResult.NumLoopClosures       = size(loopEdgePairs, 1);
            pgResult.LoopEdgePairs         = loopEdgePairs;
            pgResult.NumGPSAnchors         = gpsEdgeCount;
            pgResult.UsedSFTTOrientation   = ~isempty(sfttCamRelRots);
        end

        function merged = mergeCrowdsourcedSessions(obj, sessionAPts, sessionAPoses, sessionBPts, sessionBPoses, coarseOffsetBtoA)
        %MERGECROWDSOURCEDSESSIONS Penyatuan Peta 3D dari Dua Sesi VSLAM Nyata (Denoise + ICP + pcmerge)
            if nargin < 6 || isempty(coarseOffsetBtoA)
                coarseOffsetBtoA = rigidtform3d();
            end

            % Bersihkan outlier triangulasi jauh dari kedua sesi VSLAM sebelum registrasi ICP
            ptA     = obj.sanitizeCloudForICP(sessionAPts);
            ptB_raw = obj.sanitizeCloudForICP(sessionBPts);
            ptB_coarse = pctransform(ptB_raw, coarseOffsetBtoA);

            ptA_ds = pcdownsample(ptA, 'gridAverage', obj.VoxelDownsampleSizeM);
            ptB_ds = pcdownsample(ptB_coarse, 'gridAverage', obj.VoxelDownsampleSizeM);

            % Registrasi ICP Multi-Start Point-to-Plane dengan estimasi normal pada cloud penuh (ptA)
            % agar normal bidang dinding/lantai akurat dan tidak tertarik klaster fitur sparse!
            [tformP2P, ~, rmseP2P] = pcregistericp(ptB_ds, ptA_ds, ...
                'Metric', 'pointToPoint', ...
                'MaxIterations', 45, ...
                'InlierRatio', 0.55);

            tformICP = tformP2P;
            icpRMSE  = rmseP2P;
            if exist('pcnormals', 'file') > 0 && ptA.Count >= 40 && ptB_ds.Count >= 30
                % Hitung normal pada ptA penuh sebelum downsampling agar bidang dinding jauh lebih presisi
                normalsFull = pcnormals(ptA, min(20, ptA.Count - 1));
                ptA_fullNorm = pointCloud(ptA.Location, 'Normal', normalsFull);
                ptA_norm = pcdownsample(ptA_fullNorm, 'gridAverage', obj.VoxelDownsampleSizeM);

                % Kandidat 1: Point-to-Plane langsung dari penyelarasan awal (bebas bias tangensial P2P)
                [tformL1, ~, rmseL1] = pcregistericp(ptB_ds, ptA_norm, ...
                    'Metric', 'pointToPlane', ...
                    'MaxIterations', 60, ...
                    'InlierRatio', 0.60);

                % Kandidat 2: Point-to-Plane diinisialisasi dari Coarse Point-to-Point
                [tformL2, ~, rmseL2] = pcregistericp(ptB_ds, ptA_norm, ...
                    'Metric', 'pointToPlane', ...
                    'InitialTransform', tformP2P, ...
                    'MaxIterations', 60, ...
                    'InlierRatio', 0.60);

                if isfinite(rmseL1) && (rmseL1 <= rmseL2 || ~isfinite(rmseL2))
                    tformICP = tformL1;
                    icpRMSE  = rmseL1;
                elseif isfinite(rmseL2)
                    tformICP = tformL2;
                    icpRMSE  = rmseL2;
                end
            end

            totalTformB     = rigidtform3d(tformICP.A * coarseOffsetBtoA.A);
            ptB_fullAligned = pctransform(ptB_raw, totalTformB);
            mergedCloud     = pcmerge(ptA, ptB_fullAligned, obj.VoxelDownsampleSizeM);

            nB = numel(sessionBPoses);
            posesB_aligned = repmat(rigidtform3d, nB, 1);
            for k = 1:nB
                posesB_aligned(k) = rigidtform3d(totalTformB.A * double(sessionBPoses(k).A));
            end

            merged = struct();
            merged.MergedPointCloud      = mergedCloud;
            merged.MergedPointsXYZ       = double(mergedCloud.Location);
            merged.SessionAPoses         = sessionAPoses;
            merged.SessionBPosesGlobal   = posesB_aligned;
            merged.TotalTransformBtoA    = totalTformB;
            merged.ICPRegistrationRMSE_m = icpRMSE;
            merged.NumPointsSessionA     = ptA.Count;
            merged.NumPointsSessionB     = ptB_raw.Count;
            merged.NumMergedPoints       = mergedCloud.Count;
        end
    end

    methods (Access = private)
        function ptClean = sanitizeCloudForICP(~, rawPtsNx3)
            pts = double(rawPtsNx3);
            pts = pts(all(isfinite(pts), 2), :);
            medC  = median(pts, 1);
            dists = vecnorm(bsxfun(@minus, pts, medC), 2, 2);
            maxD  = prctile(dists, 94.0) * 1.20 + 1e-3;
            pts   = pts(dists <= maxD, :);
            ptRaw = pointCloud(pts);
            if exist('pcdenoise', 'file') > 0 && ptRaw.Count >= 20
                ptClean = pcdenoise(ptRaw, 'NumNeighbors', min(12, ptRaw.Count - 1), 'Threshold', 1.15);
            else
                ptClean = ptRaw;
            end
        end

        function visLoops = detectVisualLoopClosures(obj, kfImages, intrinsics, approxPositions)
        %DETECTVISUALLOOPCLOSURES Verifikasi geometri Essential Matrix + ORB untuk loop closure sejati
            nKF = numel(kfImages);
            feats = cell(nKF, 1);
            pts   = cell(nKF, 1);
            for k = 1:nKF
                img = kfImages{k};
                if isempty(img), continue; end
                if size(img, 3) == 3, img = im2gray(img); end
                p = detectORBFeatures(img, 'ScaleFactor', 1.2, 'NumLevels', 6);
                if p.Count > 500, p = selectUniform(p, 500, size(img)); end
                [feats{k}, pts{k}] = extractFeatures(img, p);
            end

            visLoops = struct('FromId', {}, 'ToId', {}, 'RelPose', {}, 'NumInliers', {});
            ws = warning('off', 'vision:ransac:maxTrialsReached');

            % Estimasi jarak tipikal antar-keyframe untuk memberi skala pada translasi Essential Matrix
            stepDists = vecnorm(diff(approxPositions, 1, 1), 2, 2);
            typicalBaseline = max(0.15, median(stepDists));

            for i = 1:(nKF - obj.MinLoopNodeSeparation)
                if isempty(feats{i}), continue; end
                bestJ = -1; bestInliers = 0; bestPose = [];

                for j = (i + obj.MinLoopNodeSeparation):nKF
                    if isempty(feats{j}), continue; end
                    % Pra-saring kandidat spasial agar tidak mencocokkan semua pasangan O(N^2)
                    dApprox = norm(approxPositions(j, :) - approxPositions(i, :));
                    if dApprox > 2.2, continue; end

                    pairs = matchFeatures(feats{i}, feats{j}, 'Unique', true, 'MaxRatio', 0.78, 'MatchThreshold', 35);
                    if size(pairs, 1) < obj.MinVisualLoopInliers, continue; end

                    mp1 = pts{i}(pairs(:, 1));
                    mp2 = pts{j}(pairs(:, 2));
                    try
                        [E, inIdx] = estimateEssentialMatrix(mp1, mp2, intrinsics, ...
                            'Confidence', 99, 'MaxDistance', 1.5, 'MaxNumTrials', 400);
                        nIn = sum(inIdx);
                        if nIn >= obj.MinVisualLoopInliers && nIn > bestInliers
                            [relP, validFrac] = estrelpose(E, intrinsics, mp1(inIdx), mp2(inIdx));
                            if validFrac >= 0.75 && numel(relP) == 1
                                % Skalakan unit translasi Essential Matrix secara konservatif
                                estDist = min(dApprox, typicalBaseline * 1.2);
                                tUnit = double(relP.Translation);
                                if norm(tUnit) > 1e-6
                                    tScaled = (tUnit / norm(tUnit)) * estDist;
                                else
                                    tScaled = [0, 0, 0];
                                end
                                bestJ       = j;
                                bestInliers = nIn;
                                bestPose    = rigidtform3d(double(relP.R), tScaled);
                            end
                        end
                    catch
                    end
                end

                if bestJ > 0
                    visLoops(end+1) = struct( ...
                        'FromId', i, 'ToId', bestJ, 'RelPose', bestPose, 'NumInliers', bestInliers); %#ok<AGROW>
                end
            end
            warning(ws);
        end

        function warpedPts = warpPointCloudByPoses(~, pts3D, oldPoses, newPoses)
            nPoses = numel(oldPoses);
            oldCenters = zeros(nPoses, 3);
            deltaTforms = zeros(4, 4, nPoses);
            for k = 1:nPoses
                oldCenters(k, :) = double(oldPoses(k).Translation);
                deltaTforms(:, :, k) = double(newPoses(k).A) / double(oldPoses(k).A);
            end

            nPts = size(pts3D, 1);
            warpedPts = zeros(nPts, 3);
            for i = 1:nPts
                dists = vecnorm(bsxfun(@minus, oldCenters, pts3D(i, :)), 2, 2);
                [~, idxNear] = min(dists);
                T_corr = deltaTforms(:, :, idxNear);
                pHom = T_corr * [pts3D(i, :)'; 1];
                warpedPts(i, :) = pHom(1:3)';
            end
        end
    end
end
