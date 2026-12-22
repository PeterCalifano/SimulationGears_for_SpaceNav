function objTests = testPreparedTriangleTracing
%% SIGNATURE
% objTests = testPreparedTriangleTracing
% -------------------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Check the prepared triangle data and its ray queries: nearest hit, ray interval, ignored triangle, ties,
% edge hits, equality of the BVH with the loop over all triangles, rejected data, and the cache of a shape
% model.
% -------------------------------------------------------------------------------------------------------------
%% INPUT
% None.
% -------------------------------------------------------------------------------------------------------------
%% OUTPUT
% objTests    Function-based MATLAB tests.
% -------------------------------------------------------------------------------------------------------------
%% CHANGELOG
% 05-10-2026  Pietro Califano, Codex (GPT-6)  Add reusable prepared triangle tracing.
% 07-10-2026  Pietro Califano, Codex (GPT-6)  Check sensor misses, inclusive bounds and cache serialization.
% 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Convert to a test suite, so that the runner finds it, and
%                                              merge testPreparedTriangleRay.
% -------------------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% BuildTriangleRayData, ValidateTriangleRayData, TraceTriangleRay, CShapeModel, CBaseDatastruct.
% -------------------------------------------------------------------------------------------------------------
objTests = functiontests(localfunctions);
end

function testNearestHitAndQueryOptions(objTest)
% Ten parallel triangles at heights 9, 8, ..., 1 and again 1 need more than one leaf. The nearest one is late
% in the list; of two equal hits the first in the list is returned.
dHeights = [9:-1:1, 1];
dFaces = repmat([0, 1, 0; 0, 0, 1; 0, 0, 0], 1, 1, numel(dHeights));
dFaces(3, :, :) = repmat(reshape(dHeights, 1, 1, []), 1, 3, 1);
% Columns: changed query fields and expected distance and triangle (-1 and 0 for a miss)
cellCases = {{}, 1, 9; ...
    {'ui32IgnoreTriangle', uint32(9)}, 1, 10; ...
    {'dMinDistance', 1}, 2, 8; ...                          % The lower bound is open
    {'dMaxDistance', 1}, 1, 9; ...                          % The upper bound is closed
    {'dMaxDistance', 1 - eps}, -1, 0; ...
    {'dDirection', [0; 0; 2]}, 0.5, 9; ...                  % Distance in units of the direction length
    {'dDirection', [0; 0; -1]}, -1, 0; ...
    {'dDirection', [1; 0; 1e-18]}, -1, 0; ...               % Nearly parallel to the triangles
    {'bTwoSided', false}, -1, 0};                           % Normal +Z is a back face for this ray
for bUseBvh = [false, true]
    strData = BuildTriangleRayData(dFaces, bUseBvh);
    ValidateTriangleRayData(strData);
    for dCase = 1:height(cellCases)
        strQuery = Query_(cellCases{dCase, 1}{:});
        [bHit, dDistance, dPoint, ui32Id] = TraceTriangleRay(strData, [0.2; 0.2; 0], strQuery);
        objTest.verifyEqual(bHit, cellCases{dCase, 3} > 0);
        objTest.verifyEqual(dDistance, cellCases{dCase, 2});
        objTest.verifyEqual(ui32Id, uint32(cellCases{dCase, 3}));
        objTest.verifyEqual(dPoint, bHit * [0.2; 0.2; dDistance * strQuery.dDirection(3)]);
        strQuery.bAnyHit = true;
        objTest.verifyEqual(TraceTriangleRay(strData, [0.2; 0.2; 0], strQuery), bHit);
    end
    % From above, the first triangle is the nearest and shows its front face
    [bHit, dDistance, ~, ui32Id] = TraceTriangleRay(strData, [0.2; 0.2; 10], ...
        Query_('dDirection', [0; 0; -1], 'bTwoSided', false));
    objTest.verifyEqual({bHit, dDistance, ui32Id}, {true, 1, uint32(1)});
    % Rays through a vertex and an edge hit, a ray beside the triangles misses
    for dOrigin = [0, 1, 0.5; 0, 0, 0.5; 0, 0, 0]
        objTest.verifyTrue(TraceTriangleRay(strData, dOrigin, Query_()));
    end
    objTest.verifyFalse(TraceTriangleRay(strData, [2; 2; 0], Query_()));
end
objTest.verifyGreaterThan(strData.ui32NodeCount, uint32(1));
end

function testBvhEqualsLoopOverAllTriangles(objTest)
% Random rays toward 96 random triangles, in metres and kilometres and away from the origin.
strInitialRng = rng(58031, 'twister');
objTest.addTeardown(@() rng(strInitialRng));
dFaces = randn(3, 3, 96);
dOrigins = 3 * randn(3, 200);
dDirections = randn(3, 200) - dOrigins;
for dScale = [1e-3, 1, 1e3]
    dShift = [17; -9; 3] * dScale;
    strBvh = BuildTriangleRayData(dScale * dFaces + dShift, true);
    strFlat = strBvh;
    strFlat.bUseBvh = false;
    dResults = zeros(5, size(dOrigins, 2), 2);
    bAnyHits = false(size(dOrigins, 2), 2);
    for idR = 1:size(dOrigins, 2)
        dOrigin = dScale * dOrigins(:, idR) + dShift;
        strQuery = Query_('dDirection', dScale * dDirections(:, idR));
        strAnyQuery = Query_('dDirection', dScale * dDirections(:, idR), 'bAnyHit', true);
        [~, dBvh, dPointBvh, ui32Bvh] = TraceTriangleRay(strBvh, dOrigin, strQuery);
        [~, dFlat, dPointFlat, ui32Flat] = TraceTriangleRay(strFlat, dOrigin, strQuery);
        dResults(:, idR, 1) = [double(ui32Bvh); dBvh; dPointBvh / dScale];
        dResults(:, idR, 2) = [double(ui32Flat); dFlat; dPointFlat / dScale];
        bAnyHits(idR, :) = [TraceTriangleRay(strBvh, dOrigin, strAnyQuery), ...
            TraceTriangleRay(strFlat, dOrigin, strAnyQuery)];
    end
    objTest.verifyEqual(dResults(1, :, 1), dResults(1, :, 2));
    objTest.verifyEqual(dResults(2:5, :, 1), dResults(2:5, :, 2), 'AbsTol', 1e-11);
    objTest.verifyEqual(bAnyHits, repmat(dResults(1, :, 2).' > 0, 1, 2));
    objTest.verifyGreaterThan(nnz(bAnyHits(:, 1)), 100);
end
end

function testEmptyAndDegenerateMeshesMiss(objTest)
for dFaceCount = [0, 1]
    strData = BuildTriangleRayData(zeros(3, 3, dFaceCount), true);
    objTest.verifyFalse(TraceTriangleRay(strData, zeros(3, 1), Query_()));
end
end

function testCorruptedDataIsRejected(objTest)
% The compiled queries do not check their input, so the validator must find each inconsistency.
strData = BuildTriangleRayData(randn(RandStream('twister', 'Seed', 1), 3, 3, 20), true);
ValidateTriangleRayData(strData);
cellCases = {'dVertex0', @(dValue) dValue * NaN, 'Geometry'; ...
    'ui32TriangleCount', @double, 'IndexType'; ...
    'bUseBvh', @double, 'Counts'; ...
    'ui32TriangleCount', @(ui32Value) ui32Value + 1, 'Capacity'; ...
    'ui32TriangleOrder', @(ui32Value) [ui32Value(2), ui32Value(2:end)], 'Permutation'; ...
    'ui32LeafStart', @(ui32Value) ui32Value(1:end-1), 'NodeCapacity'; ...
    'ui32NodeCount', @(ui32Value) uint32(0), 'MissingTree'; ...
    'dNodeMax', @(dValue) dValue - 100, 'Bounds'; ...
    'dNodeMin', @(dValue) dValue + [0, ones(1, size(dValue, 2) - 1)], 'Bounds'; ...
    'ui32LeafStart', @(ui32Value) ui32Value + 20, 'Leaf'; ...
    'ui32NodeLeft', @(ui32Value) ones(size(ui32Value), 'uint32'), 'Topology'; ...
    'ui32LeafCount', @(ui32Value) ui32Value - uint32(ui32Value > 1), 'Topology'};  % Triangles in no leaf
for dCase = 1:height(cellCases)
    strBad = strData;
    strBad.(cellCases{dCase, 1}) = cellCases{dCase, 2}(strBad.(cellCases{dCase, 1}));
    objTest.verifyError(@() ValidateTriangleRayData(strBad), ...
        ['ValidateTriangleRayData:', cellCases{dCase, 3}], cellCases{dCase, 1});
end
objTest.verifyError(@() ValidateTriangleRayData(rmfield(strData, 'dEdge1')), 'ValidateTriangleRayData:Schema');
end

function testShapeModelCacheFollowsMesh(objTest)
% The shape model prepares its ray data once. The data are not exported or saved, and a changed length unit
% or a simplified mesh does not use the old data.
dTriangle = [0, 1, 0; 0, 0, 1; 0, 0, 0];
dFaces = cat(3, dTriangle + [0; 0; 5], dTriangle + [0; 0; 2], dTriangle - [0; 0; 1]);
objShape = CShapeModel('struct', struct('ui32triangVertexPtr', uint32(reshape(1:9, 3, [])), ...
    'dVerticesPos', reshape(dFaces, 3, [])), 'm', 'm', true, 'Fixture', true);
objShape = objShape.prepareRayTracingData(true);
strModel = objShape.getRayTracingModel();
[bHit, dRange] = TraceTriangleRay(strModel.strRayData, [0.2; 0.2; 0], Query_());
objTest.verifyTrue(bHit);
objTest.verifyEqual(dRange, 2);

strExport = CBaseDatastruct.toStructStatic(struct('objShape', objShape));
objTest.verifyTrue(isfield(strExport.objShape, 'dVerticesPos'));
objTest.verifyFalse(isfield(strExport.objShape, 'strRayCache_'));
objFolder = objTest.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
charFile = fullfile(objFolder.Folder, 'shape.mat');
save(charFile, 'objShape');
strLoaded = load(charFile, 'objShape');
objTest.verifyFalse(isfield(strLoaded.objShape.getRayTracingModel(), 'strRayData'));
objTest.verifyEqual(strLoaded.objShape.getShapeStruct(), objShape.getShapeStruct());

objShape.charTargetUnitOutput = 'km';
objTest.verifyError(@() objShape.getRayTracingModel(), 'CShapeModel:StaleRayUnits');
objShape.charTargetUnitOutput = 'm';
objShape = objShape.SimplifyMesh(100);
objTest.verifyFalse(isfield(objShape.getRayTracingModel(), 'strRayData'));
end

function strQuery = Query_(varargin)
%% DESCRIPTION
% Return a query along +Z for the nearest hit from either side, with the given fields changed.
% -------------------------------------------------------------------------------------------------------------
strQuery = struct('dDirection', [0; 0; 1], 'bAnyHit', false, 'bTwoSided', true, ...
    'dMinDistance', 0, 'dMaxDistance', Inf, 'ui32IgnoreTriangle', uint32(0));
for dField = 1:2:nargin
    strQuery.(varargin{dField}) = varargin{dField + 1};
end
end
