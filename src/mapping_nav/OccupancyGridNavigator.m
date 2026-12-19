classdef OccupancyGridNavigator
%OCCUPANCYGRIDNAVIGATOR Konversi Peta 3D VSLAM ke 2D Occupancy Grid & Path Planning A*
%   Mengubah titik 3D hasil pemindaian kamera smartphone beserta lintasan
%   pose kamera menjadi peta denah navigasi robot (occupancyMap 2D):
%     1. Penyaringan pita ketinggian rintangan (membuang ubin lantai & plafon)
%     2. Probabilistic 2D Raycasting (insertRay) dari tiap posisi kamera menuju
%        titik dinding/furnitur untuk menandai area bebas (Free Space) vs Dinding
%     3. Inflasi radius aman robot (inflate) & pencarian rute optimal bebas
%        tabrakan menggunakan algoritma A* (plannerAStarGrid).

    methods (Static)
        function navResult = buildMapAndPlanPath(cleanPoints3D, trajXYZ, options)
            if nargin < 3 || ~isstruct(options)
                options = struct();
            end
            if ~isfield(options, 'ResolutionCellsPerM'), options.ResolutionCellsPerM = 10;   end % 10 cm/sel
            if ~isfield(options, 'RobotRadiusM'),        options.RobotRadiusM = 0.22;        end
            if ~isfield(options, 'FloorQuantile'),       options.FloorQuantile = 8;          end
            if ~isfield(options, 'CeilingQuantile'),     options.CeilingQuantile = 92;       end
            if ~isfield(options, 'StartXY'),             options.StartXY = [];               end
            if ~isfield(options, 'GoalXY'),              options.GoalXY = [];                end

            % 1. Saring titik obstacle pada ketinggian badan robot (buang lantai & atap)
            zFloor = prctile(cleanPoints3D(:, 3), options.FloorQuantile);
            zCeil  = prctile(cleanPoints3D(:, 3), options.CeilingQuantile);
            zSpan  = max(0.3, zCeil - zFloor);
            obsMask = (cleanPoints3D(:, 3) >= zFloor + 0.12 * zSpan) & ...
                      (cleanPoints3D(:, 3) <= zFloor + 0.88 * zSpan);
            obsXY = cleanPoints3D(obsMask, 1:2);
            if size(obsXY, 1) < 15
                obsXY = cleanPoints3D(:, 1:2);
            end

            allXY = [obsXY; trajXYZ(:, 1:2)];
            marginM = 1.0;
            minXY = min(allXY, [], 1) - marginM;
            maxXY = max(allXY, [], 1) + marginM;
            widthM  = max(3.0, ceil((maxXY(1) - minXY(1)) * 2) / 2);
            heightM = max(3.0, ceil((maxXY(2) - minXY(2)) * 2) / 2);

            occMap = occupancyMap(widthM, heightM, options.ResolutionCellsPerM);
            occMap.GridLocationInWorld = minXY;

            % 2. Probabilistic Raycasting dari posisi kamera ke titik obstacle terdekat
            maxRange = hypot(widthM, heightM);
            if ~isempty(trajXYZ)
                % Sub-sample pose kamera agar raycasting cepat & bersih
                poseStep = max(1, floor(size(trajXYZ, 1) / 35));
                rayStep  = max(1, floor(size(obsXY, 1) / 350));
                obsSub   = obsXY(1:rayStep:end, :);

                for p = 1:poseStep:size(trajXYZ, 1)
                    camXY = trajXYZ(p, 1:2);
                    dVec  = bsxfun(@minus, obsSub, camXY);
                    dists = hypot(dVec(:, 1), dVec(:, 2));
                    nearMask = (dists > 0.25) & (dists < min(5.5, maxRange));
                    ptsHit = obsSub(nearMask, :);
                    if ~isempty(ptsHit)
                        angles = atan2(ptsHit(:, 2) - camXY(2), ptsHit(:, 1) - camXY(1));
                        ranges = dists(nearMask);
                        insertRay(occMap, [camXY, 0], ranges, angles, maxRange);
                    end
                end

                % Pastikan koridor lintasan tempat kamera sendiri berjalan bebas dari noise palsu
                setOccupancy(occMap, trajXYZ(:, 1:2), 0.05);
            end

            % Tegaskan titik obstacle dinding/furnitur yang teramati konsisten
            setOccupancy(occMap, obsXY, 0.88);

            % 3. Buat peta terinflasi untuk perencanaan jalur A*
            inflatedMap = copy(occMap);
            inflate(inflatedMap, options.RobotRadiusM);

            % Pastikan titik Start & Goal berada di sel bebas (Free Space)
            if ~isempty(options.StartXY)
                startXY = options.StartXY(:)';
            elseif ~isempty(trajXYZ)
                startXY = trajXYZ(1, 1:2);
            else
                startXY = minXY + [widthM, heightM] * 0.25;
            end

            if ~isempty(options.GoalXY)
                goalXY = options.GoalXY(:)';
            elseif size(trajXYZ, 1) >= 4
                % Pilih titik terjauh secara Euclidean pada trajektori agar rute A* melintasi ruangan!
                dFromStart = vecnorm(bsxfun(@minus, trajXYZ(:, 1:2), startXY), 2, 2);
                [~, idxFar] = max(dFromStart);
                goalXY = trajXYZ(idxFar, 1:2);
            else
                goalXY = minXY + [widthM, heightM] * 0.75;
            end

            % Bebaskan radius kecil tepat di sekitar Start & Goal jika terkena tepi inflasi
            startGrid = world2grid(inflatedMap, startXY);
            goalGrid  = world2grid(inflatedMap, goalXY);
            setOccupancy(inflatedMap, startGrid, 0.05, 'grid');
            setOccupancy(inflatedMap, goalGrid,  0.05, 'grid');

            % 4. Jalankan A* Grid Path Planner
            pathWorld  = zeros(0, 2);
            pathGrid   = zeros(0, 2);
            pathFound  = false;
            pathLength = 0.0;

            if (exist('plannerAStarGrid', 'file') > 0) || (exist('plannerAStarGrid', 'class') > 0)
                planner = plannerAStarGrid(inflatedMap);
                wsWarn = warning('off', 'all');
                try
                    [pGrid, debugInfo] = plan(planner, startGrid, goalGrid); %#ok<ASGLU>
                    if ~isempty(pGrid) && size(pGrid, 1) >= 2 && all(isfinite(pGrid(:)))
                        pathGrid  = pGrid;
                        pathWorld = grid2world(inflatedMap, pGrid);
                        pathFound = true;
                    end
                catch
                    pathFound = false;
                end
                warning(wsWarn);
            end

            % Fallback jika koridor terputus oleh unknown cells: buka koridor tipis sepanjang trajektori kamera
            if ~pathFound && ~isempty(trajXYZ) && ((exist('plannerAStarGrid', 'file') > 0) || (exist('plannerAStarGrid', 'class') > 0))
                fallbackMap = copy(occMap);
                % Interpolasi rapat titik trajektori kamera sebagai ruang bebas terjamin
                tOrig = linspace(0, 1, size(trajXYZ, 1));
                tDense = linspace(0, 1, max(200, size(trajXYZ, 1) * 5));
                denseTraj = interp1(tOrig, trajXYZ(:, 1:2), tDense, 'linear');
                setOccupancy(fallbackMap, denseTraj, 0.02);
                planner = plannerAStarGrid(fallbackMap);
                try
                    pGrid = plan(planner, world2grid(fallbackMap, startXY), world2grid(fallbackMap, goalXY));
                    if ~isempty(pGrid) && size(pGrid, 1) >= 2
                        pathGrid  = pGrid;
                        pathWorld = grid2world(fallbackMap, pGrid);
                        pathFound = true;
                    end
                catch
                end
            end

            if pathFound && size(pathWorld, 1) >= 2
                diffs = diff(pathWorld, 1, 1);
                pathLength = sum(hypot(diffs(:, 1), diffs(:, 2)));
            end

            navResult = struct();
            navResult.OccupancyMap     = occMap;
            navResult.InflatedMap      = inflatedMap;
            navResult.ObstaclePointsXY = obsXY;
            navResult.StartWorldXY     = startXY;
            navResult.GoalWorldXY      = goalXY;
            navResult.PathFound        = pathFound;
            navResult.PathWorldXY      = pathWorld;
            navResult.PathGridIJ       = pathGrid;
            navResult.PathLengthM      = pathLength;
        end
    end
end
