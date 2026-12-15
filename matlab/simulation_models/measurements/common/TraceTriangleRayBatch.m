function [bHit, dDistance, ui32TriangleId] = TraceTriangleRayBatch( ...
    strRayData, dOrigins, dDirections, dMinDistances, dMaxDistances, ...
    ui32IgnoreTriangles, bAnyHit, bTwoSided) %#codegen
%% SIGNATURE
% [bHit,dDistance,ui32TriangleId] = TraceTriangleRayBatch(strRayData,dOrigins,dDirections, ...
%     dMinDistances,dMaxDistances,ui32IgnoreTriangles,bAnyHit,bTwoSided)
% -------------------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Trace independent rays through the unchanged prepared numeric core. Preserve source IDs, any-hit traversal
% order, exact nearest-hit ties and the open lower/closed upper interval of TraceTriangleRay. Distances are
% ray parameters, equal to lengths only for unit directions. Validate immutable geometry once before use.
% Use the generated TraceTriangleRayBatch_MEX facade when present and its geometry/query capacities fit;
% otherwise evaluate serially in MATLAB without starting a parallel pool. Generated code uses OpenMP.
% Set SIMGEARS_TRIANGLE_THREADS to a positive integer to cap MEX threads per call (default 1).
% Current generated facades retain prepared geometry and invalidate their snapshot on changed array storage
% or header values; repeated calls do not import the full geometry. MATLAB fallback remains stateless.
% -------------------------------------------------------------------------------------------------------------
%% INPUT
% strRayData          Prepared payload from BuildTriangleRayData; validate before repeated queries.
% dOrigins           (3,N) origins in the stored geometry frame and length units.
% dDirections        (3,N) directions; do not normalize internally.
% dMinDistances      (1,N) open lower ray-parameter bounds.
% dMaxDistances      (1,N) closed upper ray-parameter bounds; Inf is supported.
% ui32IgnoreTriangles (1,N) uint32 source IDs; zero ignores no triangle.
% bAnyHit            Scalar logical; stop at the first accepted triangle when true.
% bTwoSided          Scalar logical; accept both triangle orientations when true.
% -------------------------------------------------------------------------------------------------------------
%% OUTPUT
% bHit               (1,N) logical accepted-hit flags.
% dDistance          (1,N) double ray parameters; -1 on a miss.
% ui32TriangleId     (1,N) uint32 original source IDs; zero on a miss.
% -------------------------------------------------------------------------------------------------------------
%% CHANGELOG
% 17-11-2026  Pietro Califano, Codex (GPT-6.1)  Batch exact rays with bounded MEX dispatch.
% 17-11-2026  Pietro Califano, Codex (GPT-6.1)  Document transparent prepared-geometry MEX reuse.
% -------------------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% TraceTriangleRayBatchArrays, TraceTriangleRayArrays, TriangleBatchMexInfo (private).
% -------------------------------------------------------------------------------------------------------------
arguments (Input)
    strRayData (1,1) struct
    dOrigins (3,:) double {mustBeReal, mustBeFinite}
    dDirections (3,:) double {mustBeReal, mustBeFinite}
    dMinDistances (1,:) double {mustBeReal}
    dMaxDistances (1,:) double {mustBeReal}
    ui32IgnoreTriangles (1,:) uint32
    bAnyHit (1,1) logical
    bTwoSided (1,1) logical
end
arguments (Output)
    bHit (1,:) logical
    dDistance (1,:) double
    ui32TriangleId (1,:) uint32
end

%% Function code
% Reject unequal batches before either implementation can index query columns.
dRayCount = size(dOrigins, 2);
assert(size(dDirections, 2) == dRayCount && numel(dMinDistances) == dRayCount && ...
    numel(dMaxDistances) == dRayCount && numel(ui32IgnoreTriangles) == dRayCount, ...
    'TraceTriangleRayBatch:BatchSize', 'Supply one direction, interval and ignored ID per origin.');

% Keep host-only discovery outside generated code; standalone generation defaults to one thread.
ui32NumThreads = uint32(1);
if coder.target('MATLAB')
    [bUseMex, ui32NumThreads] = TriangleBatchMexInfo('TraceTriangleRayBatch_MEX', strRayData, dRayCount);
    if bUseMex
        [bHit, dDistance, ui32TriangleId] = TraceTriangleRayBatch_MEX(strRayData, ...
            dOrigins, dDirections, dMinDistances, dMaxDistances, ui32IgnoreTriangles, ...
            bAnyHit, bTwoSided, ui32NumThreads);
        return
    end
end

% Trace serially in MATLAB, or with OpenMP in generated code
[bHit, dDistance, ui32TriangleId] = TraceTriangleRayBatchArrays( ...
    strRayData.ui32TriangleCount, strRayData.dVertex0, strRayData.dEdge1, strRayData.dEdge2, ...
    strRayData.dNodeMin, strRayData.dNodeMax, strRayData.ui32NodeLeft, strRayData.ui32NodeRight, ...
    strRayData.ui32LeafStart, strRayData.ui32LeafCount, strRayData.ui32TriangleOrder, ...
    strRayData.bUseBvh, dOrigins, dDirections, dMinDistances, dMaxDistances, ...
    ui32IgnoreTriangles, bAnyHit, bTwoSided, ui32NumThreads);
end
