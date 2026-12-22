function objTests = testLaserRangefinderModel
%% SIGNATURE
% objTests = testLaserRangefinderModel
% -------------------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Check the laser rangefinder on triangles with known ranges: nearest forward return, acquisition interval of
% the true range, range noise, misses and invalid outputs. The raw mesh, the prepared mesh and the array
% interface that is compiled must agree.
% -------------------------------------------------------------------------------------------------------------
%% INPUT
% None.
% -------------------------------------------------------------------------------------------------------------
%% OUTPUT
% objTests    Function-based MATLAB tests.
% -------------------------------------------------------------------------------------------------------------
%% CHANGELOG
% 24-08-2026  Pietro Califano, Codex gpt-5.6     First implementation.
% 28-10-2026  Pietro Califano, Codex (GPT-6)  Cover physical 3 km boundaries, units and sensor RNG consumption.
% 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Merge testLaserRangefinderValidity and
%                                              testLidarPhysicalValidity.
% -------------------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% LaserRangefinderModel, LaserRangefinderModelArrays, ApplyLidarMeasurementError, BuildTriangleRayData.
% -------------------------------------------------------------------------------------------------------------
objTests = functiontests(localfunctions);
end

function testTrueRangeDecidesValidity(objTestCase)
% The interval [80.9575, 3000] m is closed and applies to the true range: a bias that moves the reported
% range across a bound changes nothing. The three interfaces give the same return in metres and kilometres.
dTriangle_m = [0, 0, 0; -10, 10, 0; -10, -10, 10];
for dLengthScale = [1, 1e-3]
    strRayData = BuildTriangleRayData(dTriangle_m * dLengthScale, true);
    strRaw = struct('dVerticesPositions', dTriangle_m * dLengthScale, 'i32triangVertexPtrs', int32([1; 2; 3]));
    cellMeshes = {strRaw, struct('strRayData', strRayData)};
    dInterval = [80.9575; 3000] * dLengthScale;
    for dRange_m = [79.9575, 80.9575, 81.9575, 2999, 3000, 3001]
        for dBias_m = [-2, 2]
            dOrigin = [-dRange_m; 0; 0] * dLengthScale;
            for dInterface = 1:3
                if dInterface < 3
                    [dRange, bHit, bValid, dPoint, dError] = LaserRangefinderModel(cellMeshes{dInterface}, ...
                        [1; 0; 0], dOrigin, 0, dBias_m * dLengthScale, zeros(3, 1), dInterval, true, false, true);
                else
                    [dRange, bHit, bValid, dPoint, dError] = LaserRangefinderModelArrays( ...
                        strRayData.ui32TriangleCount, strRayData.dVertex0, strRayData.dEdge1, ...
                        strRayData.dEdge2, strRayData.dNodeMin, strRayData.dNodeMax, ...
                        strRayData.ui32NodeLeft, strRayData.ui32NodeRight, strRayData.ui32LeafStart, ...
                        strRayData.ui32LeafCount, strRayData.ui32TriangleOrder, strRayData.bUseBvh, ...
                        [1; 0; 0], dOrigin, 0, dBias_m * dLengthScale, dInterval, true, true);
                end
                objTestCase.verifyTrue(bHit);
                objTestCase.verifyEqual(bValid, dRange_m >= 80.9575 && dRange_m <= 3000);
                objTestCase.verifyEqual(dRange, (dRange_m + dBias_m) * dLengthScale, 'AbsTol', 1e-10);
                objTestCase.verifyEqual(dPoint, zeros(3, 1), 'AbsTol', 1e-12);
                objTestCase.verifyEqual(dError, dBias_m * dLengthScale, 'AbsTol', 1e-12);
            end
        end
    end
end
end

function testNearestForwardReturn(objTestCase)
% The nearer face is stored after a farther one, a third face is behind the sensor, and the nominal target
% centre is behind the sensor too.
dTriangle = [-1, -1, -1; -1, 1, 0; -1, -1, 1];
dFaces = cat(3, dTriangle + [4; 0; 0], dTriangle, dTriangle - [11; 0; 0]);
strRaw = struct('dVerticesPositions', reshape(dFaces, 3, []), ...
    'i32triangVertexPtrs', reshape(int32(1:9), 3, []));
for cellMesh = {strRaw, struct('strRayData', BuildTriangleRayData(dFaces, true))}
    [dRange, bHit, bValid, dPoint, dError] = LaserRangefinderModel( ...
        cellMesh{1}, [1; 0; 0], [-10; 0; 0], 0, 0, [-20; 0; 0], [0; 20], false, true, true);
    objTestCase.verifyTrue(bHit && bValid);
    objTestCase.verifyEqual(dRange, 9);
    objTestCase.verifyEqual(dPoint, [-1; 0; 0]);
    objTestCase.verifyEqual(dError, 0);
end
end

function testRangeNoiseHasRequestedBiasAndSigma(objTestCase)
% Mean and standard deviation of 4000 measurements must match within five standard errors, sigma/sqrt(N) and
% sigma/sqrt(2N). The hit point has no noise.
strInitialRng = rng(5, 'twister');
objTestCase.addTeardown(@() rng(strInitialRng));
strMesh = struct('dVerticesPositions', [-1, -1, -1; -1, 1, 0; -1, -1, 1], ...
    'i32triangVertexPtrs', int32([1; 2; 3]));
dSigma = 0.5;
dBias = 0.2;
dNumSamples = 4000;
dRangeError = zeros(1, dNumSamples);
for idS = 1:dNumSamples
    [dRange, bHit, bValid, dPoint, dError] = LaserRangefinderModel( ...
        strMesh, [1; 0; 0], [-10; 0; 0], dSigma, dBias, zeros(3, 1), [0; 20], true, false, true);
    dRangeError(idS) = dRange - 9;
    objTestCase.assertTrue(bHit && bValid);
    objTestCase.assertEqual(dPoint, [-1; 0; 0]);
    objTestCase.assertEqual(dError, dRangeError(idS), 'AbsTol', 1e-12);
end
objTestCase.verifyEqual(mean(dRangeError), dBias, 'AbsTol', 5 * dSigma / sqrt(dNumSamples));
objTestCase.verifyEqual(std(dRangeError), dSigma, 'AbsTol', 5 * dSigma / sqrt(2 * dNumSamples));
end

function testRandomStreamDependsOnlyOnHit(objTestCase)
% A hit takes one normal draw, also outside the interval or with zero sigma, so runs that differ in these
% settings keep the same stream. A miss takes none and stays invalid with the interval check off.
strInitialRng = rng(991, 'twister');
objTestCase.addTeardown(@() rng(strInitialRng));
strSeed = rng;
randn;
strOneDraw = rng;
for dTrueRange = [79, 81, 3001]
    for dSigma = [0, 1]
        rng(strSeed);
        ApplyLidarMeasurementError(dTrueRange, true, dSigma, 2, [80; 3000], true, true);
        objTestCase.verifyEqual(rng, strOneDraw);
    end
end
rng(strSeed);
strMesh = struct('dVerticesPositions', [-1, -1, -1; -1, 1, 0; -1, -1, 1], ...
    'i32triangVertexPtrs', int32([1; 2; 3]));
for bChecks = [false, true]
    [dRange, bHit, bValid, dPoint, dError] = LaserRangefinderModel( ...
        strMesh, [-1; 0; 0], [-10; 0; 0], 100, 100, zeros(3, 1), [0; 20], true, false, bChecks);
    objTestCase.verifyFalse(bHit || bValid);
    objTestCase.verifyEqual([dRange, dError], [-1, 0]);
    objTestCase.verifyEqual(dPoint, zeros(3, 1));
    objTestCase.verifyEqual(rng, strSeed);
end
end

function testNegativeOrNonFiniteRangeIsInvalid(objTestCase)
% The interval check is a separate switch: without it a range of 3001 m is valid, but a reported range that
% is negative, Inf or NaN is not, nor is a NaN true range.
for bChecks = [false, true]
    for dBias = [-2, Inf, NaN]
        [~, bValid] = ApplyLidarMeasurementError(1, true, 0, dBias, [0; 3000], true, bChecks);
        objTestCase.verifyFalse(bValid);
    end
    [~, bValid] = ApplyLidarMeasurementError(NaN, true, 0, 0, [0; 3000], false, bChecks);
    objTestCase.verifyFalse(bValid);
    [~, bValid] = ApplyLidarMeasurementError(3001, true, 0, -2, [0; 3000], true, bChecks);
    objTestCase.verifyEqual(bValid, ~bChecks);
end
end
