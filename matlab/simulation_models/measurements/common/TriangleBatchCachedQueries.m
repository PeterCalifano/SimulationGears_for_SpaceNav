function [bHit, dDistance, dClosestPoint, ui32TriangleId, bReady] = TriangleBatchCachedQueries( ...
    strRayData, ui64GeometryKey, bPrepare, bNearest, dOrigins, dDirections, ...
    dMinDistances, dMaxDistances, ui32IgnoreTriangles, bAnyHit, bTwoSided, ui32NumThreads) %#codegen
%% SIGNATURE
% [bHit,dDistance,dClosestPoint,ui32TriangleId,bReady] = TriangleBatchCachedQueries(...)
% -------------------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Own one prepared geometry snapshot per generated MEX. Replace it explicitly before querying a new key.
% Query calls pass an empty geometry payload and read the persistent arrays directly in the parallel loop.
% Reject an absent or mismatched cache through bReady, allowing the host facade to prepare and retry after
% a cleared MEX. The host retains the original MATLAB arrays while their storage addresses identify a cache.
% Keep every intersection, nearest-point predicate and traversal operation in the existing scalar routines.
% bNearest is a compile-time selector; the two generated binaries own separate caches.
% -------------------------------------------------------------------------------------------------------------
%% INPUT
% strRayData          Validated prepared payload on preparation; same-schema empty payload on queries.
% ui64GeometryKey     (1,23) storage identities, dimensions and active header values from the key entry point.
% bPrepare           Replace the snapshot with strRayData when true.
% bNearest           Compile-time selector: nearest points when true, ray batches otherwise.
% dOrigins           (3,N) ray origins or nearest-point queries.
% dDirections        (3,N) ray directions; empty for nearest points.
% dMinDistances/MaxDistances (1,N) ray interval bounds; empty for nearest points.
% ui32IgnoreTriangles (1,N) ignored source IDs; empty for nearest points.
% bAnyHit/bTwoSided   Ray query modes, unused for nearest points.
% ui32NumThreads      Positive OpenMP thread cap.
% -------------------------------------------------------------------------------------------------------------
%% OUTPUT
% bHit               (1,N) ray hit flags; empty for nearest points.
% dDistance          (1,N) ray parameters or unsigned nearest distances.
% dClosestPoint      (3,N) nearest points; empty for ray batches.
% ui32TriangleId     (1,N) original source IDs.
% bReady             The snapshot matches the supplied key and queries were evaluated.
% -------------------------------------------------------------------------------------------------------------
%% CHANGELOG
% 17-11-2026  Pietro Califano, Codex (GPT-6.1)  Retain prepared geometry across exact batch MEX queries.
% -------------------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% TraceTriangleRay, TraceTriangleRayArrays, QueryTriangleNearestPoint, TriangleBatchGeometryKey; MATLAB Coder.
% -------------------------------------------------------------------------------------------------------------
arguments (Input)
    strRayData (1,1) struct
    ui64GeometryKey (1,23) uint64
    bPrepare (1,1) logical
    bNearest (1,1) logical
    dOrigins (3,:) double
    dDirections (3,:) double
    dMinDistances (1,:) double
    dMaxDistances (1,:) double
    ui32IgnoreTriangles (1,:) uint32
    bAnyHit (1,1) logical
    bTwoSided (1,1) logical
    ui32NumThreads (1,1) uint32
end
arguments (Output)
    bHit (1,:) logical
    dDistance (1,:) double
    dClosestPoint (3,:) double
    ui32TriangleId (1,:) uint32
    bReady (1,1) logical
end

%% Function code
% Invalidate before replacement so an interrupted or failed preparation cannot expose a partial snapshot.
persistent strCachedData ui64CachedKey bHasData
if isempty(strCachedData)
    bHasData = false;
    strCachedData = strRayData;
    ui64CachedKey = ui64GeometryKey;
    bHasData = bPrepare;
elseif bPrepare
    bHasData = false;
    strCachedData = strRayData;
    ui64CachedKey = ui64GeometryKey;
    bHasData = true;
end

% Return an explicit cache miss without traversing absent or unrelated geometry.
dQueryCount = size(dOrigins, 2);
bHit = false(1, 0);
dDistance = zeros(1, dQueryCount);
dClosestPoint = zeros(3, 0);
ui32TriangleId = zeros(1, dQueryCount, 'uint32');
bReady = bHasData && isequal(ui64CachedKey, ui64GeometryKey);
if ~bReady
    return
end

% Reject a zero thread cap before the parallel loops
assert(ui32NumThreads > 0, 'TriangleBatchCachedQueries:Threads', 'Use a positive thread cap.');

% Read persistent geometry directly; copying it into local broadcast arrays would restore the original cost.
dNumThreads = double(ui32NumThreads);
if coder.target('MATLAB')
    dNumThreads = 0;
end

% Query nearest points, or check the ray batch sizes and trace the rays
if bNearest
    dClosestPoint = zeros(3, dQueryCount);
    parfor (dQuery = 1:dQueryCount, dNumThreads)
        [dDistance(dQuery), dClosestPoint(:, dQuery), ui32TriangleId(dQuery)] = ...
            QueryTriangleNearestPoint(strCachedData, dOrigins(:, dQuery));
    end
else
    assert(size(dDirections, 2) == dQueryCount && numel(dMinDistances) == dQueryCount && ...
        numel(dMaxDistances) == dQueryCount && numel(ui32IgnoreTriangles) == dQueryCount, ...
        'TraceTriangleRayBatch:BatchSize', 'Supply one direction, interval and ignored ID per origin.');
    bHit = false(1, dQueryCount);
    dDistance = -ones(1, dQueryCount);
    % Pass the complete snapshot through the existing scalar adapter as one read-only broadcast value.
    parfor (dQuery = 1:dQueryCount, dNumThreads)
        strQuery = struct('dDirection', dDirections(:, dQuery), 'bAnyHit', bAnyHit, ...
            'bTwoSided', bTwoSided, 'dMinDistance', dMinDistances(dQuery), ...
            'dMaxDistance', dMaxDistances(dQuery), 'ui32IgnoreTriangle', ui32IgnoreTriangles(dQuery));
        % Name the generated C struct type.
        coder.cstructname(strQuery, 'STriangleCachedRayQuery');
        [bHit(dQuery), dDistance(dQuery), ~, ui32TriangleId(dQuery)] = ...
            TraceTriangleRay(strCachedData, dOrigins(:, dQuery), strQuery);
    end
end
end
