function tests = testPropagateTargetAttCovariance
%% SIGNATURE
% tests = testPropagateTargetAttCovariance
% -------------------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Verify frame-consistent analytic propagation of inertial left target-attitude uncertainty under a constant
% inertial angular velocity and one time-constant angular-rate error.
% -------------------------------------------------------------------------------------------------------------
%% INPUT
% None.
% -------------------------------------------------------------------------------------------------------------
%% OUTPUT
% tests    MATLAB unit-test suite.
% -------------------------------------------------------------------------------------------------------------
%% CHANGELOG
% 13-08-2026  Pietro Califano, Codex gpt-5.6     First implementation.
% 11-11-2026  Pietro Califano, Claude Opus 5.5   Readability pass.
% 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Merge the state-transition cases.
% -------------------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% PropagateTargetAttCovariance, RotationVectorToDCM, LogMap_SO3toR3, skewSymm.
% -------------------------------------------------------------------------------------------------------------

tests = functiontests(localfunctions);
end

function testMatchesAugmentedStateTransition(testCase)
% The matrix exponential of the joint attitude and rate-error dynamics gives the same attitude covariance.
% Columns: angular velocity [rad/s], elapsed time [s]. Cases: general, rotation below the series limit of the
% left Jacobian, several revolutions of a 12.13 h spin, no spin and no elapsed time.
dInitialAttCovariance_IN = [4.0e-6, 0.7e-6, -0.3e-6; ...
                            0.7e-6, 9.0e-6,  0.5e-6; ...
                           -0.3e-6, 0.5e-6, 16.0e-6];
dInitialAngVelCov_IN = [2.5e-13, -0.4e-13, 0.2e-13; ...
                       -0.4e-13,  4.0e-13, 0.3e-13; ...
                        0.2e-13,  0.3e-13, 6.0e-13];
dSpinAxis_IN = [0.2; -0.1; 1.0] / norm([0.2; -0.1; 1.0]);
cellCases = {[1.7e-4; -0.8e-4; 2.2e-4], 2735.0; ...
    [1.0e-8; -2.0e-8; 3.0e-8], 1000.0; ...
    2.0 * pi / (12.1324 * 3600.0) * dSpinAxis_IN, 337200.0; ...
    zeros(3, 1), 740.0; ...
    [1.0e-4; -2.0e-4; 3.0e-4], 0.0};
for dCase = 1:height(cellCases)
    [dNominalAngVel_IN, dElapsedTime] = cellCases{dCase, :};
    dTransition = expm([skewSymm(dNominalAngVel_IN), eye(3); zeros(3), zeros(3)] .* dElapsedTime);
    dExpectedCovariance = dTransition * blkdiag(dInitialAttCovariance_IN, dInitialAngVelCov_IN) * ...
        transpose(dTransition);
    dAttitudeCovariance_IN = PropagateTargetAttCovariance( ...
        dInitialAttCovariance_IN, dInitialAngVelCov_IN, dNominalAngVel_IN, dElapsedTime);
    verifyEqual(testCase, dAttitudeCovariance_IN, dExpectedCovariance(1:3, 1:3), ...
        'RelTol', 2.0e-12, 'AbsTol', 2.0e-18, sprintf('Case %d', dCase));
end
end

function testNonlinearRotationSamplesValidateLocalModel(testCase)
dInitialAttCovariance_IN = [4.0e-6, 0.7e-6, -0.3e-6; ...
                            0.7e-6, 9.0e-6,  0.5e-6; ...
                           -0.3e-6, 0.5e-6, 16.0e-6];
dInitialAngVelCov_IN = [2.5e-13, -0.4e-13, 0.2e-13; ...
                       -0.4e-13,  4.0e-13, 0.3e-13; ...
                        0.2e-13,  0.3e-13, 6.0e-13];
dNominalAngVel_IN = [1.7e-4; -0.8e-4; 2.2e-4];
dElapsedTime = 1800.0;
ui32SampleCount = uint32(50000);
objRandomStream = RandStream('mt19937ar', 'Seed', 24680);
dInitialAttCovSqrtLower = chol(dInitialAttCovariance_IN, 'lower');
dInitialAngVelCovSqrtLower = chol(dInitialAngVelCov_IN, 'lower');
dNominalDCM_INfromTB = RotationVectorToDCM(dElapsedTime .* dNominalAngVel_IN);
dPropagatedLeftErrors_IN = zeros(3, ui32SampleCount);

% Propagate sampled rotations through the nonlinear constant-spin model so this test validates the linearized
% marginal against the physical model.
for ui32SampleIdx = uint32(1):ui32SampleCount
    dInitialAttitudeError_IN = dInitialAttCovSqrtLower * randn(objRandomStream, 3, 1);
    dAngularVelocityError_IN = dInitialAngVelCovSqrtLower * randn(objRandomStream, 3, 1);
    dTrueDCM_INfromTB = RotationVectorToDCM(dElapsedTime .* (dNominalAngVel_IN + dAngularVelocityError_IN)) * ...
        RotationVectorToDCM(dInitialAttitudeError_IN);
    dPropagatedLeftErrors_IN(:, ui32SampleIdx) = LogMap_SO3toR3(dTrueDCM_INfromTB * ...
        transpose(dNominalDCM_INfromTB));
end

% Compare the sample covariance with the analytic one
dSampleCovariance_IN = cov(transpose(dPropagatedLeftErrors_IN), 1);
dExpectedCovariance_IN = PropagateTargetAttCovariance(dInitialAttCovariance_IN, ...
    dInitialAngVelCov_IN, ...
    dNominalAngVel_IN, ...
    dElapsedTime);
dRelativeSamplingError = norm(dSampleCovariance_IN - dExpectedCovariance_IN, 'fro') ./ ...
    norm(dExpectedCovariance_IN, 'fro');

verifyLessThan(testCase, dRelativeSamplingError, 0.03);
end

function testRejectsMalformedCovariance(testCase)
dAsymmetricCovariance = eye(3);
dAsymmetricCovariance(1, 2) = 0.2;
dNonfiniteCovariance = eye(3);
dNonfiniteCovariance(1, 1) = NaN;

verifyError(testCase, @() PropagateTargetAttCovariance(dAsymmetricCovariance, ...
    eye(3), ...
    zeros(3, 1), ...
    1.0), 'PropagateTargetAttCovariance:InvalidAttCovariance');
verifyError(testCase, @() PropagateTargetAttCovariance(eye(3), ...
    dNonfiniteCovariance, ...
    zeros(3, 1), ...
    1.0), 'PropagateTargetAttCovariance:InvalidAngVelCovariance');
end
