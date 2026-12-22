function strResults = BenchmarkTriangleBatchQueries(charMeshFile, charCacheFile, charResultsFile, kwargs)
%% SIGNATURE
% strResults = BenchmarkTriangleBatchQueries(charMeshFile,charCacheFile,charResultsFile,Name=Value)
% -------------------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Measure complete public batch calls on exact truth geometry from a simulation output pack. Load the sole
% variable's objDataGuidance.strDataGuidance.target vertices (Nv,3) and faces (Nf,3), preserving km units and
% source order. Cache only prepared numeric geometry, then reuse identical seeded workloads across processes.
% Run every invocation under an external total-system RAM watchdog. Use matlab -batch, adding
% -singleCompThread for the one-thread timing. Set SIMGEARS_TRIANGLE_THREADS before invoking this function.
% Timings include facade dispatch and the selected kernel's complete warm call, excluding preparation,
% warmup and saving. Current batch MEX builds reuse a snapshot; older builds copy geometry on every call.
% Occlusion rays start at isotropic points 1--5 km from the centre and end just short of random centroids,
% ignoring their own triangle. Shadow rays start at those centroids towards the fixed unit vector [1;2;3].
% Nearest queries use isotropic points 0.5--5 km from the centre. No mesh approximation or decimation is used.
% -------------------------------------------------------------------------------------------------------------
%% INPUT
% charMeshFile       Read-only output pack containing the truth geometry.
% charCacheFile      Prepared cache destination; reuse only when its recorded input path matches.
% charResultsFile    MAT receipt destination, including complete outputs for cross-thread comparisons.
% kwargs.ui32RayCount Number of rays per workload; default 1000000.
% kwargs.ui32PointCount Number of nearest-point queries; default 100000.
% kwargs.ui32Repetitions Number of timed ray batches; report their median, default three.
% kwargs.bRunShadow  Include the shadow workload; default true.
% kwargs.bRunNearest Include the nearest-point workload; default true, measured once after warmup.
% -------------------------------------------------------------------------------------------------------------
%% OUTPUT
% strResults         Build time, exact payload/tree bytes, complete-call timings, rates and full query outputs.
% -------------------------------------------------------------------------------------------------------------
%% CHANGELOG
% 17-11-2026  Pietro Califano, Codex (GPT-6.1)  Benchmark exact truth-mesh batches reproducibly.
% 17-11-2026  Pietro Califano, Codex (GPT-6.1)  Clarify warm-call timing with persistent geometry builds.
% -------------------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% BuildTriangleRayData, ValidateTriangleRayData, both batch query APIs and their generated MEX kernels.
% -------------------------------------------------------------------------------------------------------------
arguments (Input)
    charMeshFile (1,:) char
    charCacheFile (1,:) char
    charResultsFile (1,:) char
    kwargs.ui32RayCount (1,1) uint32 {mustBePositive} = uint32(1000000)
    kwargs.ui32PointCount (1,1) uint32 {mustBePositive} = uint32(100000)
    kwargs.ui32Repetitions (1,1) uint32 {mustBePositive} = uint32(3)
    kwargs.bRunShadow (1,1) logical = true
    kwargs.bRunNearest (1,1) logical = true
end
arguments (Output)
    strResults (1,1) struct
end

%% Function code
% Require compiled kernels so an absent path cannot silently turn a production benchmark into a flat host job.
assert(exist('TraceTriangleRayBatch_MEX_kernel', 'file') == 3 && ...
    exist('QueryTriangleNearestPointBatch_MEX_kernel', 'file') == 3, ...
    'BenchmarkTriangleBatchQueries:MissingMex', 'Add both generated batch MEX directories first.');

% Load or build the prepared geometry and start the result record
strPrepared = Prepare_(charMeshFile, charCacheFile);
strData = strPrepared.strRayData;
strResults = rmfield(strPrepared, 'strRayData');
strResults.charMatlabVersion = version;
strResults.charThreadSetting = getenv('SIMGEARS_TRIANGLE_THREADS');
strResults.ui32RayCount = kwargs.ui32RayCount;
strResults.ui32PointCount = kwargs.ui32PointCount;
strResults.dSunDirection = [1;2;3] / norm([1;2;3]);

% Preserve caller state while making every thread setting consume exactly the same workload.
strRng = rng;
objRngCleanup = onCleanup(@() rng(strRng));
rng(20261117, 'twister');
dRayCount = double(kwargs.ui32RayCount);
ui32Sources = uint32(randi(double(strData.ui32TriangleCount), 1, dRayCount));
dCentroids = strData.dVertex0(:, ui32Sources) + ...
    (strData.dEdge1(:, ui32Sources) + strData.dEdge2(:, ui32Sources)) / 3;
dOrigins = randn(3, dRayCount);
dOrigins = dOrigins ./ vecnorm(dOrigins) .* (1 + 4 * rand(1, dRayCount));
dDirections = dCentroids - dOrigins;
dTargetDistances = vecnorm(dDirections);
dDirections = dDirections ./ dTargetDistances;
dMaxDistances = dTargetDistances - max(1e-10, 64 * eps * dTargetDistances);

% Time the full public any-hit API; retain every output to verify determinism across processes.
[strResults.dOcclusionSeconds, strResults.bOcclusionHit, strResults.dOcclusionDistances, ...
    strResults.ui32OcclusionIds] = MeasureRays_(strData, dOrigins, dDirections, ...
        dMaxDistances, ui32Sources, kwargs.ui32Repetitions);
strResults.dOcclusionPerSecond = dRayCount / median(strResults.dOcclusionSeconds);
fprintf('OCCLUSION rays=%u threads=%s seconds=%.6f rate=%.3f hits=%u\n', ...
    kwargs.ui32RayCount, strResults.charThreadSetting, median(strResults.dOcclusionSeconds), ...
    strResults.dOcclusionPerSecond, nnz(strResults.bOcclusionHit));

% Time the shadow rays from the centroids towards the fixed Sun direction
if kwargs.bRunShadow
    dShadowDirections = repmat(strResults.dSunDirection, 1, dRayCount);
    [strResults.dShadowSeconds, strResults.bShadowHit, strResults.dShadowDistances, ...
        strResults.ui32ShadowIds] = MeasureRays_(strData, dCentroids, dShadowDirections, ...
            inf(1, dRayCount), ui32Sources, kwargs.ui32Repetitions);
    strResults.dShadowPerSecond = dRayCount / median(strResults.dShadowSeconds);
    fprintf('SHADOW rays=%u threads=%s seconds=%.6f rate=%.3f hits=%u\n', ...
        kwargs.ui32RayCount, strResults.charThreadSetting, median(strResults.dShadowSeconds), ...
        strResults.dShadowPerSecond, nnz(strResults.bShadowHit));
end

if kwargs.bRunNearest
    % Warm the nearest-point kernel separately, including any one-time snapshot preparation.
    dPoints = randn(3, double(kwargs.ui32PointCount));
    dPoints = dPoints ./ vecnorm(dPoints) .* (0.5 + 4.5 * rand(1, double(kwargs.ui32PointCount)));
    QueryTriangleNearestPointBatch(strData, dPoints(:, 1:min(16, size(dPoints, 2))));
    ui64Timer = tic;
    [strResults.dNearestDistances, strResults.dNearestPoints, strResults.ui32NearestIds] = ...
        QueryTriangleNearestPointBatch(strData, dPoints);
    strResults.dNearestSeconds = toc(ui64Timer);
    strResults.dNearestPerSecond = double(kwargs.ui32PointCount) / strResults.dNearestSeconds;
    fprintf('NEAREST points=%u threads=%s seconds=%.6f rate=%.3f\n', kwargs.ui32PointCount, ...
        strResults.charThreadSetting, strResults.dNearestSeconds, strResults.dNearestPerSecond);
end

% Save the complete results
save(charResultsFile, 'strResults', '-v7.3');
fprintf('BENCHMARK_PASS %s\n', charResultsFile);
end

function strPrepared = Prepare_(charMeshFile, charCacheFile)
%% SIGNATURE
% strPrepared = Prepare_(charMeshFile,charCacheFile)
% -------------------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Load exact truth geometry, time only the maintained BVH builder, validate once and cache numeric data.
% Report both total prepared bytes and tree/permutation bytes; keep the original pack read-only.
% -------------------------------------------------------------------------------------------------------------
%% INPUT
% charMeshFile/charCacheFile  Original output pack and disposable prepared-cache paths.
% -------------------------------------------------------------------------------------------------------------
%% OUTPUT
% strPrepared    Prepared payload, source identity, timing and memory measurements.
% -------------------------------------------------------------------------------------------------------------
%% CHANGELOG
% 17-11-2026  Pietro Califano, Codex (GPT-6.1)  Keep preparation separate from complete-call timing.
% -------------------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% BuildTriangleRayData, ValidateTriangleRayData.
% -------------------------------------------------------------------------------------------------------------
arguments (Input)
    charMeshFile (1,:) char
    charCacheFile (1,:) char
end
arguments (Output)
    strPrepared (1,1) struct
end

%% Function code
% Reuse a prepared cache made from the same input pack
if isfile(charCacheFile)
    strPrepared = load(charCacheFile);
    assert(strcmp(strPrepared.charMeshFile, charMeshFile), ...
        'BenchmarkTriangleBatchQueries:CacheIdentity', 'Prepared cache belongs to another input pack.');
    fprintf('PREPARED_CACHE_LOADED %s\n', charCacheFile);
    return
end

% Read the truth vertices and faces from the single output-pack variable
strPack = load(charMeshFile);
cellNames = fieldnames(strPack);
assert(isscalar(cellNames), 'BenchmarkTriangleBatchQueries:Pack', 'Expected exactly one output-pack variable.');
strTarget = strPack.(cellNames{1}).objDataGuidance.strDataGuidance.target;
dVertices = strTarget.vertices;
ui32Faces = uint32(strTarget.faces.');
clear strPack strTarget
ui32VertexCount = uint32(size(dVertices, 1));
ui32TriangleCount = uint32(size(ui32Faces, 2));
fprintf('MESH_LOADED vertices=%u triangles=%u\n', ui32VertexCount, ui32TriangleCount);

% Gather the three corners of each face
dFaceVertices = zeros(3, 3, ui32TriangleCount);
for dCorner = 1:3
    dFaceVertices(:, dCorner, :) = reshape(dVertices(ui32Faces(dCorner, :), :).', 3, 1, []);
end
clear dVertices ui32Faces

% Time the BVH build and measure the payload and tree sizes
ui64Timer = tic;
strRayData = BuildTriangleRayData(dFaceVertices, true);
dBuildSeconds = toc(ui64Timer);
strMemory = whos('strRayData');
dBvhBytes = strMemory.bytes;
dTreeBytes = 64 * size(strRayData.dNodeMin, 2) + 4 * numel(strRayData.ui32TriangleOrder);
clear dFaceVertices
fprintf('BVH_BUILT triangles=%u nodes=%u seconds=%.6f payload_bytes=%.0f tree_bytes=%.0f\n', ...
    ui32TriangleCount, strRayData.ui32NodeCount, dBuildSeconds, dBvhBytes, dTreeBytes);

% Time the validation, then save the prepared cache
ui64Timer = tic;
ValidateTriangleRayData(strRayData);
dValidationSeconds = toc(ui64Timer);
strPrepared = struct('charMeshFile', charMeshFile, 'ui32VertexCount', ui32VertexCount, ...
    'ui32TriangleCount', ui32TriangleCount, 'ui32NodeCount', strRayData.ui32NodeCount, ...
    'dBuildSeconds', dBuildSeconds, 'dValidationSeconds', dValidationSeconds, ...
    'dBvhBytes', dBvhBytes, 'dTreeBytes', dTreeBytes, 'strRayData', strRayData);
save(charCacheFile, '-struct', 'strPrepared', '-v7.3');
fprintf('PREPARED_CACHE_SAVED %s\n', charCacheFile);
end

function [dSeconds, bHit, dDistance, ui32Id] = MeasureRays_( ...
    strData, dOrigins, dDirections, dMaxDistances, ui32Ignore, ui32Repetitions)
%% SIGNATURE
% [dSeconds,bHit,dDistance,ui32Id] = MeasureRays_(strData,dOrigins,dDirections,dMaxDistances,ui32Ignore,repetitions)
% -------------------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Warm once, then measure complete any-hit batches and require identical outputs on every timed repetition.
% -------------------------------------------------------------------------------------------------------------
%% INPUT
% strData/dOrigins/dDirections/dMaxDistances/ui32Ignore  Exact prepared geometry and ray workload.
% ui32Repetitions    Number of timed complete calls.
% -------------------------------------------------------------------------------------------------------------
%% OUTPUT
% dSeconds         Per-repetition complete-call seconds.
% bHit/dDistance/ui32Id Full outputs of the last identical batch.
% -------------------------------------------------------------------------------------------------------------
%% CHANGELOG
% 17-11-2026  Pietro Califano, Codex (GPT-6.1)  Include marshalling and enforce repeated-call determinism.
% -------------------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% TraceTriangleRayBatch.
% -------------------------------------------------------------------------------------------------------------
arguments (Input)
    strData (1,1) struct
    dOrigins (3,:) double
    dDirections (3,:) double
    dMaxDistances (1,:) double
    ui32Ignore (1,:) uint32
    ui32Repetitions (1,1) uint32
end
arguments (Output)
    dSeconds (1,:) double
    bHit (1,:) logical
    dDistance (1,:) double
    ui32Id (1,:) uint32
end

%% Function code
% Warm the kernel on the first rays, including any snapshot preparation
dMinDistances = zeros(1, size(dOrigins, 2));
dWarm = 1:min(256, size(dOrigins, 2));
TraceTriangleRayBatch(strData, dOrigins(:, dWarm), dDirections(:, dWarm), ...
    dMinDistances(dWarm), dMaxDistances(dWarm), ui32Ignore(dWarm), true, true);

% Time each complete batch and require identical outputs across repetitions
dSeconds = zeros(1, ui32Repetitions);
bHit = false(1, 0);
dDistance = zeros(1, 0);
ui32Id = zeros(1, 0, 'uint32');
for dRepeat = 1:double(ui32Repetitions)
    ui64Timer = tic;
    [bNextHit, dNextDistance, ui32NextId] = TraceTriangleRayBatch(strData, dOrigins, dDirections, ...
        dMinDistances, dMaxDistances, ui32Ignore, true, true);
    dSeconds(dRepeat) = toc(ui64Timer);
    if dRepeat > 1
        assert(isequal(bHit, bNextHit) && isequal(dDistance, dNextDistance) && isequal(ui32Id, ui32NextId), ...
            'BenchmarkTriangleBatchQueries:Determinism', 'Repeated full-mesh batches changed an output.');
    end
    bHit = bNextHit;
    dDistance = dNextDistance;
    ui32Id = ui32NextId;
end
end
