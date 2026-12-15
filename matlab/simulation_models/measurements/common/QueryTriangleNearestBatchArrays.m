function [dDistance, dClosestPoint, ui32TriangleId] = QueryTriangleNearestBatchArrays( ...
    ui32TriangleCount, dVertex0, dEdge1, dEdge2, dNodeMin, dNodeMax, ...
    ui32NodeLeft, ui32NodeRight, ui32LeafStart, ui32LeafCount, ui32TriangleOrder, ...
    ui32NodeCount, bUseBvh, dPoints, ui32NumThreads) %#codegen
%% SIGNATURE
% [dDistance,dClosestPoint,ui32TriangleId] = QueryTriangleNearestBatchArrays(...)
% -------------------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Numeric-array batch entry point for CodegenTriangleTracing. Reassemble the fixed prepared header once,
% sharing immutable geometry across independent QueryTriangleNearestPoint calls. Do not copy traversal or
% closest-point arithmetic. MATLAB uses zero parfor workers; generated code caps OpenMP threads explicitly.
% -------------------------------------------------------------------------------------------------------------
%% INPUT
% ui32TriangleCount        Active source count.
% dVertex0/dEdge1/dEdge2   (3,T) triangle origins/edges.
% dNodeMin/dNodeMax       (3,M) prepared bounds.
% ui32NodeLeft/Right      (1,M) child IDs.
% ui32LeafStart/Count     (1,M) source-permutation spans.
% ui32TriangleOrder       (1,T) source IDs in traversal order.
% ui32NodeCount/bUseBvh   Active node count and traversal selection.
% dPoints                (3,N) finite real query points.
% ui32NumThreads         Positive OpenMP thread cap; unused by the serial MATLAB fallback.
% -------------------------------------------------------------------------------------------------------------
%% OUTPUT
% dDistance              (1,N) unsigned distances.
% dClosestPoint          (3,N) nearest points.
% ui32TriangleId         (1,N) uint32 lowest source IDs on exact ties.
% -------------------------------------------------------------------------------------------------------------
%% CHANGELOG
% 17-11-2026  Pietro Califano, Codex (GPT-6.1)  Share the nearest-point core in an OpenMP point loop.
% -------------------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% QueryTriangleNearestPoint.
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
    ui32NodeCount (1,1) uint32
    bUseBvh (1,1) logical
    dPoints (3,:) double {mustBeReal, mustBeFinite}
    ui32NumThreads (1,1) uint32
end
arguments (Output)
    dDistance (1,:) double
    dClosestPoint (3,:) double
    ui32TriangleId (1,:) uint32
end

%% Function code
% Preserve BuildTriangleRayData's exact field shape and order, including the active node count.
strRayData = struct('ui32TriangleCount', ui32TriangleCount, 'dVertex0', dVertex0, ...
    'dEdge1', dEdge1, 'dEdge2', dEdge2, 'dNodeMin', dNodeMin, 'dNodeMax', dNodeMax, ...
    'ui32NodeLeft', ui32NodeLeft, 'ui32NodeRight', ui32NodeRight, 'ui32LeafStart', ui32LeafStart, ...
    'ui32LeafCount', ui32LeafCount, 'ui32TriangleOrder', ui32TriangleOrder, ...
    'ui32NodeCount', ui32NodeCount, 'bUseBvh', bUseBvh);
% Name the generated C struct type.
coder.cstructname(strRayData, 'STriangleNearestBatchData');

% Reject a zero thread cap and allocate one output column per point
assert(ui32NumThreads > 0, 'QueryTriangleNearestPointBatch:Threads', 'Use a positive thread cap.');
dPointCount = size(dPoints, 2);
dDistance = zeros(1, dPointCount);
dClosestPoint = zeros(3, dPointCount);
ui32TriangleId = zeros(1, dPointCount, 'uint32');

% Each point owns its traversal stack and output columns; geometry remains shared and immutable.
dNumThreads = double(ui32NumThreads);
if coder.target('MATLAB')
    dNumThreads = 0;
end
parfor (dPoint = 1:dPointCount, dNumThreads)
    [dDistance(dPoint), dClosestPoint(:, dPoint), ui32TriangleId(dPoint)] = ...
        QueryTriangleNearestPoint(strRayData, dPoints(:, dPoint));
end
end
