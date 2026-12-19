classdef DynamicObjectFilter < handle
%DYNAMICOBJECTFILTER Deteksi & Masking Objek Dinamis (Manusia / Objek Bergerak) untuk VSLAM
%   Membuang fitur ORB yang jatuh pada objek bergerak sebelum masuk ke
%   estimasi pose & Bundle Adjustment agar peta VSLAM hanya merekonstruksi
%   geometri ruangan statis.
%
%   Mendukung dua metode deteksi:
%     1. 'epipolar_flow' (Default, 100% bebas model eksternal, cepat di CPU):
%        Mengestimasi model gerak latar belakang statis menggunakan RANSAC
%        Fundamental Matrix pada titik korespondensi + Dense Farneback Optical
%        Flow untuk mensegmentasi klaster piksel yang bergerak independen dari
%        kamera.
%     2. 'acf_people_plus_flow' : Menggabungkan detektor pejalan kaki bawaan
%        Computer Vision Toolbox (peopleDetectorACF) dengan konsistensi aliran
%        optik epipolar.

    properties
        DetectionMode char = 'epipolar_flow'
        SafetyMarginPx double = 12          % Margin ekspansi bbox agar tepi objek tidak jadi corner ORB
        MinDynamicAreaPx double = 1800      % Luas minimum objek bergerak (piksel^2)
        FlowDeviationThresh double = 2.4    % Ambang simpangan aliran optik latar (piksel/frame)
        EpipolarThreshPx double = 3.2       % Ambang jarak epipolar Sampson (piksel)
    end

    properties (SetAccess = private)
        PrevGray uint8 = uint8([])
        PrevPoints = []
        PrevFeatures = []
        PeopleDetector = []
        OpticFlowObj = []
    end

    methods
        function obj = DynamicObjectFilter(mode)
            if nargin >= 1 && ~isempty(mode)
                obj.DetectionMode = lower(char(mode));
            end
            obj.reset();
        end

        function reset(obj)
            obj.PrevGray     = uint8([]);
            obj.PrevPoints   = [];
            obj.PrevFeatures = [];
            obj.OpticFlowObj = opticalFlowFarneback('NumPyramidLevels', 3, 'NeighborhoodSize', 7, 'FilterSize', 15);
            if contains(obj.DetectionMode, 'people') && exist('peopleDetectorACF', 'file') > 0
                try
                    obj.PeopleDetector = peopleDetectorACF();
                catch
                    obj.PeopleDetector = [];
                end
            end
        end

        function out = processFrame(obj, imgInput, optionalPriorBBox)
        %PROCESSFRAME Mendeteksi mask objek bergerak, menekan gradien fitur dinamis, & memisahkan fitur ORB
            if size(imgInput, 3) == 3
                gray = im2gray(imgInput);
            else
                gray = imgInput;
            end
            [H, W] = size(gray);

            % Deteksi semua kandidat ORB pada gambar asli untuk analisis & visualisasi
            rawORB = detectORBFeatures(gray, 'ScaleFactor', 1.2, 'NumLevels', 8);
            if rawORB.Count > 1200
                rawORB = selectUniform(rawORB, 1200, [H, W]);
            end
            [currFeat, currPts] = extractFeatures(gray, rawORB);

            dynMask  = false(H, W);
            bboxes   = zeros(0, 4);

            % Aliran optik padat antar-frame
            flow = estimateFlow(obj.OpticFlowObj, gray);

            if ~isempty(obj.PrevGray) && ~isempty(obj.PrevFeatures) && currPts.Count >= 30 && obj.PrevPoints.Count >= 30
                [dynMask, bboxes] = obj.segmentIndependentMotion(gray, currFeat, currPts, flow);
            end

            % Opsional: tambahkan detektor manusia ACF jika mode diaktifkan
            if ~isempty(obj.PeopleDetector) && size(imgInput, 3) == 3
                try
                    [pBoxes, pScores] = detect(obj.PeopleDetector, imgInput);
                    pBoxes = pBoxes(pScores > 15, :);
                    if ~isempty(pBoxes)
                        bboxes = [bboxes; pBoxes];
                        for b = 1:size(pBoxes, 1)
                            dynMask = obj.fillBoxInMask(dynMask, pBoxes(b, :), obj.SafetyMarginPx);
                        end
                    end
                catch
                end
            end

            % Opsional: jika simulator/detector eksternal menyuplai ROI tambahan
            if nargin >= 3 && ~isempty(optionalPriorBBox)
                for b = 1:size(optionalPriorBBox, 1)
                    dynMask = obj.fillBoxInMask(dynMask, optionalPriorBBox(b, :), obj.SafetyMarginPx);
                end
                if isempty(bboxes)
                    bboxes = optionalPriorBBox;
                end
            end

            % Partisi titik ORB: Statis (Hijau) vs Ditolak/Dinamis (Merah)
            if currPts.Count > 0 && any(dynMask(:))
                locs = round(currPts.Location);
                locs(:, 1) = min(max(locs(:, 1), 1), W);
                locs(:, 2) = min(max(locs(:, 2), 1), H);
                linIdx = sub2ind([H, W], locs(:, 2), locs(:, 1));
                isDynPt = dynMask(linIdx);
                staticPts  = currPts(~isDynPt);
                dynamicPts = currPts(isDynPt);
            else
                staticPts  = currPts;
                dynamicPts = currPts([]);
            end

            % Hasilkan gambar bersih tanpa gradien tajam di dalam area objek bergerak
            % sehingga monovslam C++ tidak mengekstrak satupun corner FAST/ORB di area dinamis!
            sanitizedGray = gray;
            if any(dynMask(:))
                bgMean = uint8(median(double(gray(~dynMask))));
                smoothPatch = imgaussfilt(gray, 9);
                fillPatch   = uint8(0.85 * double(bgMean) + 0.15 * double(smoothPatch));
                % Haluskan batas transisi mask agar tepi kotak mask sendiri tidak membentuk garis/sudut baru!
                softAlpha = imgaussfilt(double(dynMask), 4.0);
                softAlpha = min(1.0, softAlpha * 1.35);
                sanitizedGray = uint8((1.0 - softAlpha) .* double(gray) + softAlpha .* double(fillPatch));
            end

            % Simpan hanya fitur STATIS sebagai referensi frame berikutnya
            obj.PrevGray = gray;
            if staticPts.Count >= 30
                [obj.PrevFeatures, obj.PrevPoints] = extractFeatures(gray, staticPts);
            else
                obj.PrevFeatures = currFeat;
                obj.PrevPoints   = currPts;
            end

            out = struct();
            out.SanitizedGray       = sanitizedGray;
            out.OriginalGray        = gray;
            out.DynamicMask         = dynMask;
            out.DynamicBBoxes       = bboxes;
            out.StaticORBPoints     = staticPts;
            out.RejectedORBPoints   = dynamicPts;
            out.NumStaticFeatures   = staticPts.Count;
            out.NumRejectedFeatures = dynamicPts.Count;
        end

        function visRGB = renderOverlay(~, frameInput, filterOutput)
        %RENDEROVERLAY Membuat citra visualisasi: BBox objek dinamis + Fitur Statis (Hijau) & Dibuang (Merah)
            if size(frameInput, 3) == 1
                visRGB = repmat(frameInput, [1, 1, 3]);
            else
                visRGB = frameInput;
            end

            % Tint merah transparan pada area mask objek bergerak
            if any(filterOutput.DynamicMask(:))
                rChan = visRGB(:, :, 1);
                gChan = visRGB(:, :, 2);
                bChan = visRGB(:, :, 3);
                m = filterOutput.DynamicMask;
                rChan(m) = uint8(min(255, 0.55 * double(rChan(m)) + 110));
                gChan(m) = uint8(0.65 * double(gChan(m)));
                bChan(m) = uint8(0.65 * double(bChan(m)));
                visRGB = cat(3, rChan, gChan, bChan);
            end

            % Gambar kotak bounding box objek dinamis jika insertShape tersedia
            if ~isempty(filterOutput.DynamicBBoxes) && exist('insertShape', 'file') > 0
                visRGB = insertShape(visRGB, 'Rectangle', filterOutput.DynamicBBoxes, ...
                    'Color', 'red', 'LineWidth', 2);
            end

            if exist('insertMarker', 'file') > 0
                if filterOutput.StaticORBPoints.Count > 0
                    visRGB = insertMarker(visRGB, filterOutput.StaticORBPoints.Location, 'o', ...
                        'Color', 'green', 'Size', 3);
                end
                if filterOutput.RejectedORBPoints.Count > 0
                    visRGB = insertMarker(visRGB, filterOutput.RejectedORBPoints.Location, 'x', ...
                        'Color', 'red', 'Size', 5);
                end
            end
        end
    end

    methods (Access = private)
        function [mask, bboxes] = segmentIndependentMotion(obj, gray, currFeat, currPts, flow)
            [H, W] = size(gray);
            mask   = false(H, W);
            bboxes = zeros(0, 4);

            pairs = matchFeatures(obj.PrevFeatures, currFeat, 'Unique', true, 'MaxRatio', 0.85, 'MatchThreshold', 40);
            if size(pairs, 1) < 16
                return;
            end

            p1 = obj.PrevPoints(pairs(:, 1)).Location;
            p2 = currPts(pairs(:, 2)).Location;

            % 1. Estimasi Fundamental Matrix dominan (latar ruangan statis)
            ws = warning('off', 'vision:ransac:maxTrialsReached');
            try
                [F, inliersF] = estimateFundamentalMatrix(p1, p2, ...
                    'Method', 'MSAC', 'NumTrials', 400, 'Confidence', 98, ...
                    'DistanceThreshold', obj.EpipolarThreshPx);
            catch
                warning(ws);
                return;
            end
            warning(ws);

            if sum(inliersF) < 10
                return;
            end

            % 2. Modelkan medan aliran optik latar belakang dengan polinomial 2D kuadratik pada inlier statis
            p2In  = p2(inliersF, :);
            duIn  = p2(inliersF, 1) - p1(inliersF, 1);
            dvIn  = p2(inliersF, 2) - p1(inliersF, 2);

            uNorm = (p2In(:, 1) - W/2) / (W/2);
            vNorm = (p2In(:, 2) - H/2) / (H/2);
            A_bg  = [ones(size(uNorm)), uNorm, vNorm, uNorm.^2, uNorm.*vNorm, vNorm.^2];
            if rank(A_bg) < 6
                A_bg = [ones(size(uNorm)), uNorm, vNorm];
                useLinear = true;
            else
                useLinear = false;
            end
            coefU = A_bg \ duIn;
            coefV = A_bg \ dvIn;

            % Evaluasi residual aliran optik HANYA pada piksel bertekstur (mencegah aperture problem
            % di mana dinding polos bergradien nol menghasilkan flow=0 yang menyatu seukuran layar!)
            step = 4;
            [Xg, Yg] = meshgrid(1:step:W, 1:step:H);
            ugN = (Xg(:) - W/2) / (W/2);
            vgN = (Yg(:) - H/2) / (H/2);
            if useLinear
                Ag = [ones(size(ugN)), ugN, vgN];
            else
                Ag = [ones(size(ugN)), ugN, vgN, ugN.^2, ugN.*vgN, vgN.^2];
            end
            predVx = reshape(Ag * coefU, size(Xg));
            predVy = reshape(Ag * coefV, size(Yg));

            [gradMagFull, ~] = imgradient(gray);
            gradMagSub   = gradMagFull(1:step:H, 1:step:W);
            texturedMask = (gradMagSub > 18.0) & (flow.Magnitude(1:step:H, 1:step:W) > 0.6);

            measVx  = flow.Vx(1:step:H, 1:step:W);
            measVy  = flow.Vy(1:step:H, 1:step:W);
            flowRes = hypot(measVx - predVx, measVy - predVy) .* double(texturedMask);

            % Verifikasi juga outlier epipolar & kinematika pada seluruh titik fitur tercocokkan
            uAllN = (p2(:, 1) - W/2) / (W/2);
            vAllN = (p2(:, 2) - H/2) / (H/2);
            if useLinear
                Aall = [ones(size(uAllN)), uAllN, vAllN];
            else
                Aall = [ones(size(uAllN)), uAllN, vAllN, uAllN.^2, uAllN.*vAllN, vAllN.^2];
            end
            duAll = (p2(:, 1) - p1(:, 1)) - Aall * coefU;
            dvAll = (p2(:, 2) - p1(:, 2)) - Aall * coefV;
            ptFlowErr = hypot(duAll, dvAll);

            % Geometri 3D Sejati: Paralaks kedalaman (1/Z) meja dekat vs dinding jauh TIDAK melanggar
            % garis epipolar (epiDist ~ 0), sedangkan objek yang bergerak independen memotong garis
            % epipolar memiliki epiDist besar! Gunakan pelanggaran epipolar murni sebagai biji deteksi:
            epiLines = epipolarLine(F, p1);
            epiDist  = abs(sum([p2, ones(size(p2, 1), 1)] .* epiLines, 2)) ./ hypot(epiLines(:, 1), epiLines(:, 2));
            outlierPts = p2((epiDist > obj.EpipolarThreshPx * 1.15) & (ptFlowErr > obj.FlowDeviationThresh), :);

            if size(outlierPts, 1) < 4
                return;
            end

            oc = min(size(Xg, 2), max(1, round(outlierPts(:, 1) / step)));
            or = min(size(Xg, 1), max(1, round(outlierPts(:, 2) / step)));
            sparseSeed = false(size(Xg));
            sparseSeed(sub2ind(size(Xg), or, oc)) = true;
            % Hanya pertahankan klaster spasial rapat (>= 4 titik outlier epipolar dalam jendela lokal)
            localCount = conv2(double(sparseSeed), ones(11, 11), 'same');
            coreSeeds  = sparseSeed & (localCount >= 4);
            if ~any(coreSeeds(:))
                return;
            end
            sparseBlob = imdilate(coreSeeds, strel('disk', 5));

            % Haluskan batas objek hanya di sekitar biji epipolar menggunakan diskontinuitas aliran optik lokal
            nearRegion = imdilate(sparseBlob, strel('disk', 3));
            coarseMask = sparseBlob | (nearRegion & (flowRes > obj.FlowDeviationThresh * 1.4));
            coarseMask = imclose(coarseMask, strel('disk', 3));
            coarseMask = imfill(coarseMask, 'holes');
            fullMask   = imresize(coarseMask, [H, W], 'nearest');

            stats = regionprops(fullMask, 'Area', 'BoundingBox');
            cleanMask = false(H, W);
            for k = 1:numel(stats)
                if stats(k).Area >= obj.MinDynamicAreaPx && stats(k).Area < 0.25 * H * W
                    bb = round(stats(k).BoundingBox);
                    bboxes(end+1, :) = bb; %#ok<AGROW>
                    cleanMask = obj.fillBoxInMask(cleanMask, bb, obj.SafetyMarginPx);
                end
            end
            mask = cleanMask;
        end

        function mask = fillBoxInMask(~, mask, bbox, pad)
            [H, W] = size(mask);
            c1 = max(1, round(bbox(1) - pad));
            r1 = max(1, round(bbox(2) - pad));
            c2 = min(W, round(bbox(1) + bbox(3) + pad));
            r2 = min(H, round(bbox(2) + bbox(4) + pad));
            mask(r1:r2, c1:c2) = true;
        end
    end
end
