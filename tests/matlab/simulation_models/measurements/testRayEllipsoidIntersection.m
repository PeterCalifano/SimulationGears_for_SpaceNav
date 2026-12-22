function tests = testRayEllipsoidIntersection
%% SIGNATURE
% tests = testRayEllipsoidIntersection
% -------------------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Check ray/ellipsoid intersection behavior and origin/attitude Jacobians.
% Central differences perturb the input-frame origin or apply a positive local
% TF rotation at the estimated attitude. Cover entry/exit roots, nonzero attitude
% corrections, displaced centres, spheres, independent derivative flags and misses.
% -------------------------------------------------------------------------------------------------------------
%% INPUT
% None.
% -------------------------------------------------------------------------------------------------------------
%% OUTPUT
% tests    Function-based MATLAB test suite.
% -------------------------------------------------------------------------------------------------------------
%% CHANGELOG
% 09-09-2026  Pietro Califano, Codex gpt-6    Expand coverage with MathCore differentiation utilities.
% 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Merge the Jacobian and the unit-sphere cases; check the
%                                              surface equation instead of a copy of the root solver.
% -------------------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% RayEllipsoidIntersection, ComputeFiniteDiffJacobian, RotationVectorToDCM.
% -------------------------------------------------------------------------------------------------------------
tests = functiontests(localfunctions);
end

function testUnitSphereHitsMissesAndFailures(testCase)
% Columns: origin, direction, expected distance (0 without a hit), hit flag, failure flag.
% A tangent ray, a zero direction and a direction that is not a unit vector are failures.
cellCases = {[0; 0; 3], [0; 0; -1], 2, true, false; ...  % From outside: entry point
    [0; 0; 0], [1; 0; 0], 1, true, false; ...            % From inside: exit point
    [0; 0; 3], [0; 0; 1], 0, false, false; ...           % Sphere behind the origin
    [3; 0; 0], [0; 1; 0], 0, false, false; ...           % Ray passes beside the sphere
    [1; 0; 0], [0; 1; 0], 0, false, true; ...            % Tangent
    [0; 0; 0], [0; 0; 0], 0, false, true; ...            % Zero direction
    [0; 0; 3], [0; 0; -2], 0, false, true};              % Direction of norm 2
for dCase = 1:height(cellCases)
    [dOrigin, dDirection, dExpected, bExpectedHit, bExpectedFailure] = cellCases{dCase, :};
    [bHit, dDistance, bFailure, dPoint, dJacOrigin, dJacAtt] = ...
        RayEllipsoidIntersection(dOrigin, dDirection, zeros(3, 1), ones(3, 1));
    testCase.verifyEqual([bHit, bFailure], [bExpectedHit, bExpectedFailure]);
    testCase.verifyEqual(dDistance, dExpected, 'AbsTol', 1e-12);
    if bExpectedHit
        testCase.verifyEqual(dPoint, dOrigin + dExpected * dDirection, 'AbsTol', 1e-12);
    else
        testCase.verifyEqual([dPoint; dJacOrigin.'; dJacAtt.'], zeros(9, 1));
    end
end
end

function testHitPointLiesOnRotatedEllipsoid(testCase)
% The hit point is returned in the target frame. It lies on the ray and on the ellipsoid, and at the entry
% point the outward normal is against the ray.
[dOrigin, dDirection, dCentre, dInvDiag] = Geometry_();
dDCM_TFfromFrame = RotationVectorToDCM([0.2; -0.3; 0.5]);
[bHit, dDistance, bFailure, dPoint_TF] = ...
    RayEllipsoidIntersection(dOrigin, dDirection, dCentre, dInvDiag, dDCM_TFfromFrame, dDCM_TFfromFrame);
testCase.assertTrue(bHit && ~bFailure);
dFromCentre_TF = dPoint_TF - dDCM_TFfromFrame * dCentre;
testCase.verifyEqual(dPoint_TF, dDCM_TFfromFrame * (dOrigin + dDistance * dDirection), 'AbsTol', 1e-12);
testCase.verifyEqual(sum(dInvDiag .* dFromCentre_TF.^2), 1, 'AbsTol', 1e-12);
testCase.verifyLessThan((dInvDiag .* dFromCentre_TF).' * dDCM_TFfromFrame * dDirection, 0);
end

function testJacobiansMatchCentralDifferences(testCase)
% Entry point from outside and exit point from inside. The estimated attitude differs from the reference
% attitude, and the derivatives are taken at the estimate. Each derivative can be requested on its own.
[dOrigin, dDirection, dCentre, dInvDiag] = Geometry_();
dReference = RotationVectorToDCM([0.1; -0.2; 0.3]);
dEstimate = RotationVectorToDCM([0.12; 0.06; -0.06]) * dReference;
for dStart = [dOrigin, dCentre + [0.2; -0.3; 0.1]]
    [bHit, dDistance, bFailure, ~, dJacOrigin, dJacAtt] = RayEllipsoidIntersection( ...
        dStart, dDirection, dCentre, dInvDiag, dReference, dEstimate);
    testCase.assertTrue(bHit && ~bFailure);
    dNumericOrigin = ComputeFiniteDiffJacobian(@(dPosition) Distance_(dPosition, dDirection, dCentre, ...
        dInvDiag, dEstimate), dStart, 1e-6);
    dNumericAtt = ComputeFiniteDiffJacobian(@(dAngle) Distance_(dStart, dDirection, dCentre, dInvDiag, ...
        RotationVectorToDCM(dAngle) * dEstimate), zeros(3, 1), 1e-6);
    testCase.verifyEqual(dJacOrigin, dNumericOrigin, 'AbsTol', 5e-8);
    testCase.verifyEqual(dJacAtt, dNumericAtt, 'AbsTol', 5e-8);
    testCase.verifyGreaterThan(norm(dJacAtt), 1e-2);

    for bFlags = [false, true, false; false, false, true]
        [~, dDistanceFlag, ~, ~, dOriginFlag, dAttFlag] = RayEllipsoidIntersection( ...
            dStart, dDirection, dCentre, dInvDiag, dReference, dEstimate, bFlags.');
        testCase.verifyEqual(dDistanceFlag, dDistance);
        testCase.verifyEqual(dOriginFlag, bFlags(1) * dJacOrigin, 'AbsTol', 1e-14);
        testCase.verifyEqual(dAttFlag, bFlags(2) * dJacAtt, 'AbsTol', 1e-14);
    end
end
end

function testSphereAttitudeDerivativeIsZero(testCase)
% The range to a sphere does not depend on the target attitude.
[dOrigin, dDirection, dCentre] = Geometry_();
[bHit, ~, bFailure, ~, ~, dJacAtt] = RayEllipsoidIntersection( ...
    dOrigin, dDirection, dCentre, ones(3, 1) / 4, eye(3), RotationVectorToDCM([0.2; -0.4; 0.6]));
testCase.assertTrue(bHit && ~bFailure);
testCase.verifyEqual(dJacAtt, zeros(1, 3), 'AbsTol', 1e-14);
end

function [dOrigin, dDirection, dCentre, dInvDiag] = Geometry_()
%% DESCRIPTION
% Return a ray from outside to an ellipsoid of semi-axes 3, 2 and 1.2 with a displaced centre.
% -------------------------------------------------------------------------------------------------------------
dOrigin = [4; -1; 0.5];
dDirection = [-1; 0.2; -0.1] / norm([-1; 0.2; -0.1]);
dCentre = [0.5; -0.25; 0.2];
dInvDiag = [1/9; 1/4; 1/1.44];
end

function dDistance = Distance_(dOrigin, dDirection, dCentre, dInvDiag, dDCM)
%% DESCRIPTION
% Return the range for one perturbed geometry; the ray must still hit.
% -------------------------------------------------------------------------------------------------------------
[bHit, dDistance] = RayEllipsoidIntersection(dOrigin, dDirection, dCentre, dInvDiag, dDCM, dDCM, [false, false]);
assert(bHit, 'The perturbed ray misses the ellipsoid.');
end
