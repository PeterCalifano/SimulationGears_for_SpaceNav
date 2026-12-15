function [bHit, dDistance, ui32TriangleId] = TraceTriangleRayBatchArrays( ...
    ui32TriangleCount, dVertex0, dEdge1, dEdge2, dNodeMin, dNodeMax, ...
    ui32NodeLeft, ui32NodeRight, ui32LeafStart, ui32LeafCount, ui32TriangleOrder, ...
    bUseBvh, dOrigins, dDirections, dMinDistances, dMaxDistances, ...
    ui32IgnoreTriangles, bAnyHit, bTwoSided, ui32NumThreads) %#codegen
%% SIGNATURE
% [bHit,dDistance,ui32TriangleId] = TraceTriangleRayBatchArrays(...)
% -------------------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Numeric-array batch entry point for CodegenTriangleTracing. Share all intersection and traversal arithmetic
% with TraceTriangleRayArrays. Import geometry only once per batch, with independent outputs per ray.
% MATLAB executes parfor with zero workers; generated code uses at most ui32NumThreads OpenMP threads.
% -------------------------------------------------------------------------------------------------------------
%% INPUT
% ui32TriangleCount        Active source count in the validated prepared payload.
% dVertex0/dEdge1/dEdge2   (3,T) triangle origins/edges.
% dNodeMin/dNodeMax       (3,M) conservative prepared node bounds.
% ui32NodeLeft/Right      (1,M) child IDs.
% ui32LeafStart/Count     (1,M) source-permutation spans.
% ui32TriangleOrder       (1,T) source IDs in traversal order.
% bUseBvh                 Prepared traversal selection.
% dOrigins/dDirections   (3,N) ray origins/directions.
% dMinDistances/MaxDistances (1,N) open lower/closed upper ray-parameter bounds.
% ui32IgnoreTriangles    (1,N) ignored IDs, zero for none.
% bAnyHit/bTwoSided      Scalar logical query modes.
% ui32NumThreads         Positive OpenMP thread cap; unused by the serial MATLAB fallback.
% -------------------------------------------------------------------------------------------------------------
%% OUTPUT
% bHit/dDistance/ui32TriangleId (1,N) hit flags, parameters (-1 on miss), source IDs (zero on miss).
% -------------------------------------------------------------------------------------------------------------
%% CHANGELOG
% 17-11-2026  Pietro Califano, Codex (GPT-6.1)  Reuse the numeric tracer in an independent OpenMP ray loop.
% -------------------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% TraceTriangleRayArrays.
% -------------------------------------------------------------------------------------------------------------
arguments (Input)
    ui32TriangleCount (1,1) uint32
    dVertex0 (3,:) double
    dEdge1 (3,:) double
    dEdge2 (3,:) double
    dNodeMin (3,:) double
    dNodeMax (3,:) double
    ui32NodeLeft (1,:) uint32
    ui32NodeRight (1,:) uint32
    ui32LeafStart (1,:) uint32
    ui32LeafCount (1,:) uint32
    ui32TriangleOrder (1,:) uint32
    bUseBvh (1,1) logical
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
    ui32TriangleId (1,:) uint32
end

%% Function code
% Reject unequal batches and a zero thread cap before indexing query columns
dRayCount = size(dOrigins, 2);
assert(size(dDirections, 2) == dRayCount && numel(dMinDistances) == dRayCount && ...
    numel(dMaxDistances) == dRayCount && numel(ui32IgnoreTriangles) == dRayCount, ...
    'TraceTriangleRayBatch:BatchSize', 'Supply one direction, interval and ignored ID per origin.');
assert(ui32NumThreads > 0, 'TraceTriangleRayBatch:Threads', 'Use a positive thread cap.');

% Initialize every ray as a miss: no hit, parameter -1 and source ID zero
bHit = false(1, dRayCount);
dDistance = -ones(1, dRayCount);
ui32TriangleId = zeros(1, dRayCount, 'uint32');

% Zero workers keeps MATLAB local and serial; Coder interprets the cap as OpenMP threads.
dNumThreads = double(ui32NumThreads);
if coder.target('MATLAB')
    dNumThreads = 0;
end
parfor (dRay = 1:dRayCount, dNumThreads)
    % Build the scalar query of this ray
    strQuery = struct('dDirection', dDirections(:, dRay), 'bAnyHit', bAnyHit, 'bTwoSided', bTwoSided, ...
        'dMinDistance', dMinDistances(dRay), 'dMaxDistance', dMaxDistances(dRay), ...
        'ui32IgnoreTriangle', ui32IgnoreTriangles(dRay));
    % Name the generated C struct type.
    coder.cstructname(strQuery, 'STriangleBatchRayQuery');

    % Trace this ray with the scalar numeric core
    [bHit(dRay), dDistance(dRay), ~, ui32TriangleId(dRay)] = TraceTriangleRayArrays( ...
        ui32TriangleCount, dVertex0, dEdge1, dEdge2, dNodeMin, dNodeMax, ...
        ui32NodeLeft, ui32NodeRight, ui32LeafStart, ui32LeafCount, ui32TriangleOrder, ...
        bUseBvh, dOrigins(:, dRay), strQuery);
end
end
