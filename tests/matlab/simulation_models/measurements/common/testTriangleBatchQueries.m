function objTests = testTriangleBatchQueries
%% SIGNATURE
% objTests = testTriangleBatchQueries
% -------------------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Compare both batch facades against the unchanged scalar implementations on seeded random and analytical
% meshes. Run this same suite with batch MEX directories absent and present, then with thread caps 1, 4 and 8.
% Cover flat/BVH traversal, all ray modes, nonunit directions, intervals, exclusions, exact ties, degenerate
% nearest-point primitives, empty batches and immutable inputs. No production assets are needed.
% Alternate equal-size prepared meshes, including a moved vertex, and revisit them after empty queries.
% -------------------------------------------------------------------------------------------------------------
%% INPUT
% None; add the maintained MATLAB source and test directories to the path.
% -------------------------------------------------------------------------------------------------------------
%% OUTPUT
% objTests    Function-based MATLAB tests.
% -------------------------------------------------------------------------------------------------------------
%% CHANGELOG
% 17-11-2026  Pietro Califano, Codex (GPT-6.1)  Specify exact batch/scalar parity and host contracts.
% 17-11-2026  Pietro Califano, Codex (GPT-6.1)  Reject stale geometry across equal-size replacements.
% -------------------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% BuildTriangleRayData, ValidateTriangleRayData, both scalar and batch triangle query APIs; matlab.unittest.
% -------------------------------------------------------------------------------------------------------------
% MATLAB's functiontests discovery forbids argument validation on its entry function.
objTests = functiontests(localfunctions);
end

function testRandomRayParity_(objTest)
% Exercise every mode with the same fully populated random query payload.
strBefore = rng;
objCleanup = onCleanup(@() rng(strBefore));
rng(173291, 'twister');
dFaces = randn(3, 3, 64);
dOrigins = 3 * randn(3, 128);
dDirections = randn(3, 128);
dMin = 0.2 * rand(1, 128);
dMax = 0.5 + 4 * rand(1, 128);
ui32Ignore = uint32(randi([0, 64], 1, 128));
for bBvh = [false, true]
    strData = BuildTriangleRayData(dFaces, bBvh);
    ValidateTriangleRayData(strData);
    for bAny = [false, true]
        for bTwo = [false, true]
            VerifyRays_(objTest, strData, dOrigins, dDirections, dMin, dMax, ui32Ignore, bAny, bTwo);
        end
    end
end
end

function testRayIntervalsAndIgnore_(objTest)
% Hand-placed surfaces make open lower bounds, closed upper bounds and ignored source IDs observable.
dTriangle = [0, 1, 0; 0, 0, 1; 0, 0, 0];
dFaces = cat(3, dTriangle + [0;0;1], dTriangle + [0;0;2]);
dOrigins = repmat([.2;.2;0], 1, 8);
dDirections = repmat([0;0;1], 1, 8);
dMin = [0, 1, 0, 0, 0, 2, 0, 0];
dMax = [1, 2, 1-eps, 2, 2, 2, 0, 1];
ui32Ignore = uint32([0, 0, 0, 1, 2, 0, 0, 1]);
for bBvh = [false, true]
    strData = BuildTriangleRayData(dFaces, bBvh);
    for bAny = [false, true]
        VerifyRays_(objTest, strData, dOrigins, dDirections, dMin, dMax, ui32Ignore, bAny, true);
        [bHit, dDistance, ui32Id] = TraceTriangleRayBatch( ...
            strData, dOrigins, dDirections, dMin, dMax, ui32Ignore, bAny, true);
        objTest.verifyEqual(bHit, logical([1, 1, 0, 1, 1, 0, 0, 0]));
        objTest.verifyEqual(dDistance, [1, 2, -1, 2, 1, -1, -1, -1]);
        objTest.verifyEqual(ui32Id, uint32([1, 2, 0, 2, 1, 0, 0, 0]));
    end
end
end

function testRayTiesSidednessAndMisses_(objTest)
% Duplicate faces span multiple leaves; nearest ties must retain source ID one.
dTriangle = [0, 1, 0; 0, 0, 1; 1, 1, 1];
dOrigins = [.2, .2, 2, .2, .2; .2, .2, 2, .2, .2; 0, 2, 0, 0, 0];
dDirections = [0, 0, 0, 0, 0; 0, 0, 0, 0, 0; 1, -1, 1, 2, 0];
for bBvh = [false, true]
    strData = BuildTriangleRayData(repmat(dTriangle, 1, 1, 17), bBvh);
    for bAny = [false, true]
        for bTwo = [false, true]
            VerifyRays_(objTest, strData, dOrigins, dDirections, zeros(1, 5), inf(1, 5), ...
                zeros(1, 5, 'uint32'), bAny, bTwo);
        end
    end
    [~, dDistance, ui32Id] = TraceTriangleRayBatch(strData, dOrigins, dDirections, ...
        zeros(1, 5), inf(1, 5), zeros(1, 5, 'uint32'), false, true);
    objTest.verifyEqual(dDistance, [1, 1, -1, .5, -1]);
    objTest.verifyEqual(ui32Id, uint32([1, 1, 0, 1, 0]));
end
end

function testRandomNearestParity_(objTest)
% Random triangles and points: each batch output must equal the scalar nearest-point query.
strBefore = rng;
objCleanup = onCleanup(@() rng(strBefore));
rng(912317, 'twister');
dFaces = randn(3, 3, 73);
dPoints = 4 * randn(3, 96);
for bBvh = [false, true]
    strData = BuildTriangleRayData(dFaces, bBvh);
    ValidateTriangleRayData(strData);
    VerifyPoints_(objTest, strData, dPoints);
end
end

function testNearestTiesAndDegeneracy_(objTest)
% Match the scalar tie rule across leaves, then include collapsed and very thin primitives.
dTriangle = [0, 1, 0; 0, 0, 1; 1, 1, 1];
dFaces = repmat(dTriangle, 1, 1, 17);
dPoints = [.2, .5, -1; .2, 0, 0; 0, 1, 1];
for bBvh = [false, true]
    strData = BuildTriangleRayData(dFaces, bBvh);
    VerifyPoints_(objTest, strData, dPoints);
    [dDistance, ~, ui32Id] = QueryTriangleNearestPointBatch(strData, dPoints);
    objTest.verifyEqual(dDistance, [1, 0, 1]);
    objTest.verifyEqual(ui32Id, ones(1, 3, 'uint32'));
    dSpecial = cat(3, repmat([2;0;0], 1, 3), [0, 1, 2; 0, 0, 0; 0, 0, 0], ...
        [0, 1, 0; 0, 0, 1e-12; 0, 0, 0]);
    VerifyPoints_(objTest, BuildTriangleRayData(dSpecial, bBvh), [0, 2, .2; 1, 1, 1e-13; 0, 0, 1]);
end
end

function testEmptyBatchesAndEmptyRayMesh_(objTest)
% An empty mesh gives misses for every ray, and empty batches give empty outputs of the right shape.
strEmpty = BuildTriangleRayData(zeros(3, 3, 0), true);
[bHit, dDistance, ui32Id] = TraceTriangleRayBatch(strEmpty, zeros(3, 2), ones(3, 2), ...
    zeros(1, 2), inf(1, 2), zeros(1, 2, 'uint32'), false, true);
objTest.verifyEqual(bHit, false(1, 2));
objTest.verifyEqual(dDistance, -ones(1, 2));
objTest.verifyEqual(ui32Id, zeros(1, 2, 'uint32'));
[bHit, dDistance, ui32Id] = TraceTriangleRayBatch(strEmpty, zeros(3, 0), zeros(3, 0), ...
    zeros(1, 0), zeros(1, 0), zeros(1, 0, 'uint32'), true, false);
objTest.verifySize(bHit, [1, 0]);
objTest.verifySize(dDistance, [1, 0]);
objTest.verifySize(ui32Id, [1, 0]);
[dDistance, dClosest, ui32Id] = QueryTriangleNearestPointBatch(strEmpty, zeros(3, 0));
objTest.verifySize(dDistance, [1, 0]);
objTest.verifySize(dClosest, [3, 0]);
objTest.verifySize(ui32Id, [1, 0]);
end

function testBatchSizeRejection_(objTest)
% A direction, interval or ignored-ID count that differs from the origin count raises BatchSize.
strData = BuildTriangleRayData(zeros(3, 3, 1), false);
objTest.verifyError(@() TraceTriangleRayBatch(strData, zeros(3, 2), ones(3, 1), ...
    zeros(1, 2), ones(1, 2), zeros(1, 2, 'uint32'), false, true), 'TraceTriangleRayBatch:BatchSize');
objTest.verifyError(@() TraceTriangleRayBatch(strData, zeros(3, 2), ones(3, 2), ...
    0, ones(1, 2), zeros(1, 2, 'uint32'), false, true), 'TraceTriangleRayBatch:BatchSize');
objTest.verifyError(@() TraceTriangleRayBatch(strData, zeros(3, 2), ones(3, 2), ...
    zeros(1, 2), 1, zeros(1, 2, 'uint32'), false, true), 'TraceTriangleRayBatch:BatchSize');
objTest.verifyError(@() TraceTriangleRayBatch(strData, zeros(3, 2), ones(3, 2), ...
    zeros(1, 2), ones(1, 2), uint32(0), false, true), 'TraceTriangleRayBatch:BatchSize');
end

function testPayloadAndRngUnchanged_(objTest)
% The queries change neither the prepared payload nor the random number generator state.
strData = BuildTriangleRayData(repmat([0, 1, 0; 0, 0, 1; 0, 0, 0], 1, 1, 17), true);
strBefore = strData;
strRng = rng;
TraceTriangleRayBatch(strData, [.2;.2;1], [0;0;-1], 0, Inf, uint32(0), false, true);
QueryTriangleNearestPointBatch(strData, [.2;.2;1]);
objTest.verifyEqual(strData, strBefore);
objTest.verifyEqual(rng, strRng);
end

function testSameSizeGeometryChanges_(objTest)
% Moving one vertex changes both query answers without changing any prepared array's dimensions.
dFaces = repmat([0, 1, 0; 0, 0, 1; 0, 0, 0], 1, 1, 17);
dMovedFaces = dFaces;
dMovedFaces(3, 1, 1) = 2;
for bBvh = [false, true]
    cellGeometry = {BuildTriangleRayData(dFaces, bBvh), BuildTriangleRayData(dMovedFaces, bBvh)};
    for cellField = fieldnames(cellGeometry{1}).'
        charField = cellField{1};
        objTest.verifySize(cellGeometry{2}.(charField), size(cellGeometry{1}.(charField)));
    end

    % Repeated and alternating calls exercise unchanged data, replacement and return to older geometry.
    for dGeometry = [1, 1, 2, 2, 1, 2, 1]
        strData = cellGeometry{dGeometry};
        dExpected = 3;
        dExpectedPoint = [0;0;0];
        if dGeometry == 2
            dExpected = 1;
            dExpectedPoint = [0;0;2];
        end
        [bHit, dRayDistance, ui32RayId] = TraceTriangleRayBatch( ...
            strData, [0;0;3], [0;0;-1], 0, Inf, uint32(0), false, true);
        [dPointDistance, dClosest, ui32PointId] = QueryTriangleNearestPointBatch(strData, [0;0;3]);
        objTest.verifyTrue(bHit);
        objTest.verifyEqual(dRayDistance, dExpected);
        objTest.verifyEqual(dPointDistance, dExpected);
        objTest.verifyEqual(dClosest, dExpectedPoint);
        objTest.verifyEqual(ui32RayId, uint32(1));
        objTest.verifyEqual(ui32PointId, uint32(1));
    end
end
end

function testThreadSettingRejected_(objTest)
% Zero, negative, fractional, NaN, Inf and text thread settings raise TriangleBatchMexInfo:Threads.
charBefore = getenv('SIMGEARS_TRIANGLE_THREADS');
objCleanup = onCleanup(@() setenv('SIMGEARS_TRIANGLE_THREADS', charBefore));
strData = BuildTriangleRayData(zeros(3, 3, 1), false);
for cellSetting = {'0', '-1', '1.5', 'NaN', 'Inf', 'invalid'}
    setenv('SIMGEARS_TRIANGLE_THREADS', cellSetting{1});
    objTest.verifyError(@() QueryTriangleNearestPointBatch(strData, zeros(3, 0)), ...
        'TriangleBatchMexInfo:Threads');
end
end

function testClearedMexRecovery_(objTest)
% Host and MEX state can be cleared independently; each following call must recover the same answers.
strData = BuildTriangleRayData(repmat([0, 1, 0; 0, 0, 1; 0, 0, 0], 1, 1, 17), true);
for dAttempt = 1:3
    [bHit, dDistance, ui32Id] = TraceTriangleRayBatch( ...
        strData, [.2;.2;1], [0;0;-1], 0, Inf, uint32(0), false, true);
    objTest.verifyTrue(bHit);
    objTest.verifyEqual(dDistance, 1);
    objTest.verifyEqual(ui32Id, uint32(1));
    [dDistance, dClosest, ui32Id] = QueryTriangleNearestPointBatch(strData, [.2;.2;1]);
    objTest.verifyEqual(dDistance, 1);
    objTest.verifyEqual(dClosest, [.2;.2;0]);
    objTest.verifyEqual(ui32Id, uint32(1));
    if dAttempt == 1
        clear TraceTriangleRayBatch_MEX_kernel QueryTriangleNearestPointBatch_MEX_kernel
    elseif dAttempt == 2
        clear TraceTriangleRayBatch_MEX QueryTriangleNearestPointBatch_MEX
    end
end
end

function testInPlaceGeometryChange_(objTest)
% Updating one retained MATLAB field must detach its buffer and refresh both MEX snapshots.
strData = BuildTriangleRayData(reshape([0;0;0;1;0;0;0;1;0], 3, 3, 1), false);
for dHeight = [0, 1, -2, 0]
    strData.dVertex0(3, 1) = dHeight;
    [dDistance, dClosest, ui32Id] = QueryTriangleNearestPointBatch(strData, [0;0;3]);
    objTest.verifyEqual(dDistance, 3 - dHeight);
    objTest.verifyEqual(dClosest, [0;0;dHeight]);
    objTest.verifyEqual(ui32Id, uint32(1));
    [bHit, dDistance, ui32Id] = TraceTriangleRayBatch( ...
        strData, [0;0;3], [0;0;-1], 0, Inf, uint32(0), false, true);
    objTest.verifyTrue(bHit);
    objTest.verifyEqual(dDistance, 3 - dHeight);
    objTest.verifyEqual(ui32Id, uint32(1));
end
end

function testBitwiseGeometryRoundTrip_(objTest)
% Exact bits must survive warm calls and a snapshot replacement, including nontrivial floating results.
strBefore = rng;
objCleanup = onCleanup(@() rng(strBefore));
rng(291117, 'twister');
dFaces = randn(3, 3, 32);
dOrigins = 3 * randn(3, 64);
dDirections = randn(3, 64);
dMin = zeros(1, 64);
dMax = inf(1, 64);
ui32Ignore = zeros(1, 64, 'uint32');
for bBvh = [false, true]
    strData = BuildTriangleRayData(dFaces, bBvh);
    strOther = BuildTriangleRayData(dFaces + [0;0;1], bBvh);
    for bAny = [false, true]
        [bBefore, dBefore, ui32Before] = TraceTriangleRayBatch( ...
            strData, dOrigins, dDirections, dMin, dMax, ui32Ignore, bAny, true);
        TraceTriangleRayBatch(strOther, dOrigins, dDirections, dMin, dMax, ui32Ignore, bAny, true);
        [bAfter, dAfter, ui32After] = TraceTriangleRayBatch( ...
            strData, dOrigins, dDirections, dMin, dMax, ui32Ignore, bAny, true);
        objTest.verifyEqual(bAfter, bBefore);
        objTest.verifyEqual(typecast(dAfter, 'uint64'), typecast(dBefore, 'uint64'));
        objTest.verifyEqual(ui32After, ui32Before);
    end
    [dBefore, dPointBefore, ui32Before] = QueryTriangleNearestPointBatch(strData, dOrigins);
    QueryTriangleNearestPointBatch(strOther, dOrigins);
    [dAfter, dPointAfter, ui32After] = QueryTriangleNearestPointBatch(strData, dOrigins);
    objTest.verifyEqual(typecast(dAfter, 'uint64'), typecast(dBefore, 'uint64'));
    objTest.verifyEqual(typecast(dPointAfter(:), 'uint64'), typecast(dPointBefore(:), 'uint64'));
    objTest.verifyEqual(ui32After, ui32Before);
end
end

function testTraversalSelectionChange_(objTest)
% Keep every BVH buffer available while changing only the header's traversal-selection policy.
dFaces = repmat([0, 1, 0; 0, 0, 1; 0, 0, 0], 1, 1, 17);
dFaces(3, :, :) = repmat(reshape(17:-1:1, 1, 1, []), 1, 3, 1);
strData = BuildTriangleRayData(dFaces, true);
strQuery = struct('dDirection', [0;0;1], 'bAnyHit', true, 'bTwoSided', true, ...
    'dMinDistance', 0, 'dMaxDistance', Inf, 'ui32IgnoreTriangle', uint32(0));
strFlat = strData;
strFlat.bUseBvh = false;
[~, dFlatDistance, ~, ui32FlatId] = TraceTriangleRay(strFlat, [.2;.2;0], strQuery);
[~, dBvhDistance, ~, ui32BvhId] = TraceTriangleRay(strData, [.2;.2;0], strQuery);
objTest.verifyNotEqual(ui32FlatId, ui32BvhId);

% A key based only on array addresses would incorrectly reuse the previous selection here.
for bBvh = [true, false, true, false]
    strData.bUseBvh = bBvh;
    dExpected = dFlatDistance;
    ui32Expected = ui32FlatId;
    if bBvh
        dExpected = dBvhDistance;
        ui32Expected = ui32BvhId;
    end
    [bHit, dDistance, ui32Id] = TraceTriangleRayBatch( ...
        strData, [.2;.2;0], [0;0;1], 0, Inf, uint32(0), true, true);
    objTest.verifyTrue(bHit);
    objTest.verifyEqual(dDistance, dExpected);
    objTest.verifyEqual(ui32Id, ui32Expected);
    VerifyPoints_(objTest, strData, [.2;.2;0]);
end
end

function VerifyRays_(objTest, strData, dOrigins, dDirections, dMin, dMax, ui32Ignore, bAny, bTwo)
%% SIGNATURE
% VerifyRays_(objTest,strData,dOrigins,dDirections,dMin,dMax,ui32Ignore,bAny,bTwo)
% -------------------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Compare one complete batch with the independent unchanged scalar API, including source IDs for any-hit.
% -------------------------------------------------------------------------------------------------------------
%% INPUT
% objTest       Test context.
% strData       Prepared fixture.
% dOrigins/dDirections/dMin/dMax/ui32Ignore/bAny/bTwo  Complete ray batch.
% -------------------------------------------------------------------------------------------------------------
%% OUTPUT
% None; record parity assertions.
% -------------------------------------------------------------------------------------------------------------
%% CHANGELOG
% 17-11-2026  Pietro Califano, Codex (GPT-6.1)  Use the scalar production API as the batch reference.
% -------------------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% TraceTriangleRayBatch, TraceTriangleRay.
% -------------------------------------------------------------------------------------------------------------
arguments (Input)
    objTest (1,1) matlab.unittest.TestCase
    strData (1,1) struct
    dOrigins (3,:) double
    dDirections (3,:) double
    dMin (1,:) double
    dMax (1,:) double
    ui32Ignore (1,:) uint32
    bAny (1,1) logical
    bTwo (1,1) logical
end
[bHit, dDistance, ui32Id] = TraceTriangleRayBatch( ...
    strData, dOrigins, dDirections, dMin, dMax, ui32Ignore, bAny, bTwo);
for dRay = 1:size(dOrigins, 2)
    strQuery = struct('dDirection', dDirections(:, dRay), 'bAnyHit', bAny, 'bTwoSided', bTwo, ...
        'dMinDistance', dMin(dRay), 'dMaxDistance', dMax(dRay), 'ui32IgnoreTriangle', ui32Ignore(dRay));
    [bExpected, dExpected, ~, ui32Expected] = TraceTriangleRay(strData, dOrigins(:, dRay), strQuery);
    objTest.verifyEqual(bHit(dRay), bExpected);
    objTest.verifyEqual(dDistance(dRay), dExpected, 'AbsTol', 1e-12);
    objTest.verifyEqual(ui32Id(dRay), ui32Expected);
end
end

function VerifyPoints_(objTest, strData, dPoints)
%% SIGNATURE
% VerifyPoints_(objTest,strData,dPoints)
% -------------------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Compare unsigned distances, closest points and exact source IDs against the unchanged scalar query.
% -------------------------------------------------------------------------------------------------------------
%% INPUT
% objTest/strData/dPoints  Test context, prepared fixture and point columns.
% -------------------------------------------------------------------------------------------------------------
%% OUTPUT
% None; record parity assertions.
% -------------------------------------------------------------------------------------------------------------
%% CHANGELOG
% 17-11-2026  Pietro Califano, Codex (GPT-6.1)  Compare all nearest-point outputs.
% -------------------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% QueryTriangleNearestPointBatch, QueryTriangleNearestPoint.
% -------------------------------------------------------------------------------------------------------------
arguments (Input)
    objTest (1,1) matlab.unittest.TestCase
    strData (1,1) struct
    dPoints (3,:) double
end
[dDistance, dClosest, ui32Id] = QueryTriangleNearestPointBatch(strData, dPoints);
for dPoint = 1:size(dPoints, 2)
    [dExpected, dExpectedPoint, ui32Expected] = QueryTriangleNearestPoint(strData, dPoints(:, dPoint));
    objTest.verifyEqual(dDistance(dPoint), dExpected, 'AbsTol', 1e-12);
    objTest.verifyEqual(dClosest(:, dPoint), dExpectedPoint, 'AbsTol', 1e-12);
    objTest.verifyEqual(ui32Id(dPoint), ui32Expected);
end
end
