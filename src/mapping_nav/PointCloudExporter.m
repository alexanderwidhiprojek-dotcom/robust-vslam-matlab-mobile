classdef PointCloudExporter
%POINTCLOUDEXPORTER Pembersihan, Penyelarasan Skala Metrik, & Ekspor 3D Point Cloud
%   Menuntaskan Step 4 dari MathWorks Challenge #213 yang belum tersedia
%   pada repo Hazem maupun repo Jayanth:
%     1. Statistical Outlier Removal menggunakan pcdenoise
%     2. Normalisasi skala metrik otomatis berbasis tinggi kamera (jika Monocular)
%     3. Pewarnaan elevasi (elevation colormap) agar siap dibuka di CloudCompare,
%        MeshLab, Blender, atau engine Augmented Reality (Unity / Unreal)
%     4. Ekspor ke format standar industri .ply, .pcd, dan trajektori kamera
%        format benchmark TUM (timestamp tx ty tz qx qy qz qw).

    methods (Static)
        function out = processAndExport(rawXYZ, camPoses, timestamps, outputPrefix, options)
            if nargin < 4
                outputPrefix = '';
            end
            if nargin < 5 || ~isstruct(options)
                options = struct();
            end
            if ~isfield(options, 'DenoiseNeighbors'),  options.DenoiseNeighbors = 14;    end
            if ~isfield(options, 'DenoiseThreshold'),  options.DenoiseThreshold = 1.25;  end
            if ~isfield(options, 'AssumedCamHeightM'), options.AssumedCamHeightM = 1.30; end
            if ~isfield(options, 'AutoMetricScale'),   options.AutoMetricScale = false;  end
            if ~isfield(options, 'Encoding'),          options.Encoding = 'ascii';       end

            if isempty(rawXYZ) || size(rawXYZ, 1) < 5
                error('PointCloudExporter:EmptyCloud', 'Jumlah titik 3D terlalu sedikit untuk diekspor.');
            end

            % Buang NaN / Inf & outlier jarak ekstrem (robust percentile clipping)
            validMask = all(isfinite(rawXYZ), 2);
            pts = double(rawXYZ(validMask, :));

            medCenter = median(pts, 1);
            dists     = vecnorm(bsxfun(@minus, pts, medCenter), 2, 2);
            maxDist   = prctile(dists, 98.5) * 1.35 + 1e-3;
            pts       = pts(dists <= maxDist, :);

            % Ekstrak posisi kamera dari array rigidtform3d
            nPoses = numel(camPoses);
            trajXYZ = zeros(nPoses, 3);
            for k = 1:nPoses
                trajXYZ(k, :) = double(camPoses(k).Translation);
            end

            % Penyelarasan skala metrik opsional (jika monocular murni tanpa VIO)
            appliedScale = 1.0;
            if options.AutoMetricScale && ~isempty(trajXYZ)
                floorZ = prctile(pts(:, 3), 5);
                camZ   = median(trajXYZ(:, 3));
                estH   = abs(camZ - floorZ);
                if estH > 0.05
                    appliedScale = options.AssumedCamHeightM / estH;
                    pts     = pts * appliedScale;
                    trajXYZ = trajXYZ * appliedScale;
                end
            end

            % Denoise menggunakan Computer Vision Toolbox pcdenoise
            ptRaw = pointCloud(pts);
            if exist('pcdenoise', 'file') > 0 && ptRaw.Count >= 20
                kNeighbors = min(options.DenoiseNeighbors, ptRaw.Count - 1);
                [ptClean, inlierIdx] = pcdenoise(ptRaw, ...
                    'NumNeighbors', kNeighbors, ...
                    'Threshold', options.DenoiseThreshold);
                cleanPts = double(ptClean.Location);
                numRemoved = ptRaw.Count - ptClean.Count;
                [~] = inlierIdx;
            else
                cleanPts   = pts;
                numRemoved = 0;
            end

            % Beri warna RGB berdasarkan elevasi sumbu-Z agar struktur ruangan jelas di 3D viewer
            zVals = cleanPts(:, 3);
            zMin  = prctile(zVals, 2);
            zMax  = max(zMin + 0.1, prctile(zVals, 98));
            zNorm = min(1.0, max(0.0, (zVals - zMin) / (zMax - zMin)));
            cmap  = turbo(256);
            cIdx  = max(1, min(256, round(1 + zNorm * 255)));
            rgbColors = uint8(round(cmap(cIdx, :) * 255));

            ptColored = pointCloud(cleanPts, 'Color', rgbColors);

            plyPath = '';
            pcdPath = '';
            tumPath = '';

            if ~isempty(outputPrefix)
                [outDir, baseName, ~] = fileparts(outputPrefix);
                if ~isempty(outDir) && ~isfolder(outDir)
                    mkdir(outDir);
                end
                plyPath = fullfile(outDir, [baseName, '.ply']);
                pcdPath = fullfile(outDir, [baseName, '.pcd']);
                tumPath = fullfile(outDir, [baseName, '_trajectory_tum.txt']);

                pcwrite(ptColored, plyPath, 'Encoding', options.Encoding);
                pcwrite(ptColored, pcdPath, 'Encoding', options.Encoding);

                if nPoses > 0
                    PointCloudExporter.writeTUMTrajectory(tumPath, camPoses, timestamps, appliedScale);
                end
            end

            out = struct();
            out.PointCloud       = ptColored;
            out.CleanPoints      = cleanPts;
            out.TrajectoryXYZ    = trajXYZ;
            out.NumRawPoints     = size(rawXYZ, 1);
            out.NumCleanPoints   = size(cleanPts, 1);
            out.NumOutliersRemoved = numRemoved;
            out.AppliedScale     = appliedScale;
            out.PLYFilePath      = plyPath;
            out.PCDFilePath      = pcdPath;
            out.TUMFilePath      = tumPath;
        end

        function writeTUMTrajectory(filePath, camPoses, timestamps, scaleFactor)
        %WRITETUMTRAJECTORY Menulis pose kamera dalam format standar evaluasi TUM RGB-D / evo
            if nargin < 4, scaleFactor = 1.0; end
            n = numel(camPoses);
            if nargin < 3 || isempty(timestamps) || numel(timestamps) < n
                tVec = (0:(n-1))';
            else
                tVec = timestamps(1:n);
            end

            fid = fopen(filePath, 'w');
            fprintf(fid, '# timestamp tx ty tz qx qy qz qw\n');
            for i = 1:n
                t = double(camPoses(i).Translation) * scaleFactor;
                q = rotm2quat(double(camPoses(i).R)); % MATLAB: [qw qx qy qz]
                fprintf(fid, '%.6f %.6f %.6f %.6f %.6f %.6f %.6f %.6f\n', ...
                    tVec(i), t(1), t(2), t(3), q(2), q(3), q(4), q(1));
            end
            fclose(fid);
        end
    end
end
