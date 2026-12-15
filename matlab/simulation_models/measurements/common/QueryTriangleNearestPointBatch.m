function [dDistance, dClosestPoint, ui32TriangleId] = QueryTriangleNearestPointBatch(strRayData, dPoints) %#codegen
%% SIGNATURE
% [dDistance,dClosestPoint,ui32TriangleId] = QueryTriangleNearestPointBatch(strRayData,dPoints)
% -------------------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Query independent points against the exact triangle union using QueryTriangleNearestPoint unchanged.
% Preserve unsigned distances, source IDs and lowest-ID exact ties. Validate immutable geometry once before
% repeated queries. Use QueryTriangleNearestPointBatch_MEX when present and the capacities fit, otherwise
% run serially in MATLAB without a parallel pool. Generated code uses OpenMP; the MEX thread cap comes from
% SIMGEARS_TRIANGLE_THREADS (positive integer, default 1). No sign or inside/outside classification is implied.
% Current generated facades retain prepared geometry and refresh it on changed storage or header values;
% repeated calls import only query points. The MATLAB fallback keeps its existing stateless behavior.
% -------------------------------------------------------------------------------------------------------------
%% INPUT
% strRayData       Validated payload from BuildTriangleRayData, in one frame and length unit.
% dPoints          (3,N) finite real query points in the geometry frame and length units.
% -------------------------------------------------------------------------------------------------------------
%% OUTPUT
% dDistance        (1,N) unsigned Euclidean distances.
% dClosestPoint    (3,N) nearest points in the same frame and length units.
% ui32TriangleId   (1,N) uint32 original source IDs, choosing the lowest ID on exact ties.
% -------------------------------------------------------------------------------------------------------------
%% CHANGELOG
% 17-11-2026  Pietro Califano, Codex (GPT-6.1)  Batch exact nearest points with bounded MEX dispatch.
% 17-11-2026  Pietro Califano, Codex (GPT-6.1)  Document transparent prepared-geometry MEX reuse.
% -------------------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% QueryTriangleNearestBatchArrays, QueryTriangleNearestPoint, TriangleBatchMexInfo (private).
% -------------------------------------------------------------------------------------------------------------
arguments (Input)
    strRayData (1,1) struct
    dPoints (3,:) double {mustBeReal, mustBeFinite}
end
arguments (Output)
    dDistance (1,:) double
    dClosestPoint (3,:) double
    ui32TriangleId (1,:) uint32
end

%% Function code
% Keep host-only discovery outside generated code; standalone generation defaults to one thread.
ui32NumThreads = uint32(1);
if coder.target('MATLAB')
    [bUseMex, ui32NumThreads] = TriangleBatchMexInfo( ...
        'QueryTriangleNearestPointBatch_MEX', strRayData, size(dPoints, 2));
    if bUseMex
        [dDistance, dClosestPoint, ui32TriangleId] = ...
            QueryTriangleNearestPointBatch_MEX(strRayData, dPoints, ui32NumThreads);
        return
    end
end

% Query serially in MATLAB, or with OpenMP in generated code
[dDistance, dClosestPoint, ui32TriangleId] = QueryTriangleNearestBatchArrays( ...
    strRayData.ui32TriangleCount, strRayData.dVertex0, strRayData.dEdge1, strRayData.dEdge2, ...
    strRayData.dNodeMin, strRayData.dNodeMax, strRayData.ui32NodeLeft, strRayData.ui32NodeRight, ...
    strRayData.ui32LeafStart, strRayData.ui32LeafCount, strRayData.ui32TriangleOrder, ...
    strRayData.ui32NodeCount, strRayData.bUseBvh, dPoints, ui32NumThreads);
end
