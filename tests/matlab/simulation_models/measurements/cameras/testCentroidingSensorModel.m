function objTests = testCentroidingSensorModel()
%% SIGNATURE
% objTests = testCentroidingSensorModel()
% -------------------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Check explicit draws, camera projection and elapsed-time centroid bias dynamics.
% -------------------------------------------------------------------------------------------------------------
%% INPUT
% None.
% -------------------------------------------------------------------------------------------------------------
%% OUTPUT
% objTests  MATLAB function-test suite.
% -------------------------------------------------------------------------------------------------------------
%% CHANGELOG
% 12-10-2026  Pietro Califano, Codex gpt-6.1  Specify owned centroid sensor behavior.
% 11-11-2026  Pietro Califano, Claude Opus 5.5  Add the standard header; readability pass; rename from
%                                               testCentroidSensorModel.
% 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Check the bias with literals from half-life time constants.
% -------------------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% CCentroidingSensorModel.
% -------------------------------------------------------------------------------------------------------------
objTests = functiontests(localfunctions);
end

function testProjectionAndExplicitErrors(testCase)
% Project [2;3;10] to [70;96], add white and constant errors, and leave the RNG untouched.
objSensor = CCentroidingSensorModel('dWhiteNoiseSigma', [2; 3], ...
    'dConstantBias', [4; -5]);
strRandomState = rng;

[objNext, dMeasurement, bValid, strDiagnostic] = objSensor.step(10, ...
    [2; 3; 10], [100, 0, 50; 0, 120, 60; 0, 0, 1], [1; -1], [0; 0]);

verifyTrue(testCase, bValid);
verifyEqual(testCase, strDiagnostic.dProjection, [70; 96], 'AbsTol', 1e-12);
verifyEqual(testCase, dMeasurement, [76; 88], 'AbsTol', 1e-12);
verifyEqual(testCase, rng, strRandomState);
verifyFalse(testCase, objSensor.bInitialized);
verifyTrue(testCase, objNext.bInitialized);
end

function testElapsedTimeBias(testCase)
% The time constants 2/ln(2) s and 4/ln(2) s halve the bias in 2 s and in 4 s. The driving sigma sqrt(ln(2))
% then gives the stationary variances 1 and 2 px^2. From a zero start the variance after 2 s is
% 1*(1 - 1/4) and 2*(1 - 1/2). The draw of the first sample has no effect.
objSensor = CCentroidingSensorModel('dBiasDrivingSigma', sqrt(log(2))*[1; 1], ...
    'dBiasTimeConstant', [2; 4]/log(2));
objSensor = objSensor.step(100, [0; 0; 10], eye(3), zeros(2, 1), [9; 9]);
verifyEqual(testCase, objSensor.dCorrelatedBias, zeros(2, 1));

[objNext, dMeasurement, ~, strDiagnostic] = objSensor.step(102, [0; 0; 10], eye(3), zeros(2, 1), [1; -1]);
verifyEqual(testCase, strDiagnostic.dBiasVariance, [0.75; 1], 'AbsTol', 1e-12);
verifyEqual(testCase, dMeasurement, [sqrt(0.75); -1], 'AbsTol', 1e-12);

objLater = objNext.step(106, [0; 0; 10], eye(3), zeros(2, 1), zeros(2, 1));
verifyEqual(testCase, objLater.dCorrelatedBias, [sqrt(0.75)/4; -0.5], 'AbsTol', 1e-12);
end

function testIndependentAxisAndInvalidVisibility(testCase)
% A disabled axis keeps zero bias; the enabled axis evolves while the target is behind the camera.
objSensor = CCentroidingSensorModel('dBiasDrivingSigma', [2; 0], ...
    'dBiasTimeConstant', [4; 0]);
objSensor = objSensor.step(0, [0; 0; 1], eye(3), zeros(2, 1), zeros(2, 1));

[objSensor, dMeasurement, bValid] = objSensor.step(1, [0; 0; -1], eye(3), zeros(2, 1), ones(2, 1));

verifyFalse(testCase, bValid);
verifyTrue(testCase, all(isnan(dMeasurement)));
verifyGreaterThan(testCase, objSensor.dCorrelatedBias(1), 0);
verifyEqual(testCase, objSensor.dCorrelatedBias(2), 0);
end

function testAdmissionAndReset(testCase)
% Reject a driven axis without a time constant, a zero focal length and a repeated timestamp. After a reset
% the same timestamp is a first sample again, with zero bias.
verifyError(testCase, @() CCentroidingSensorModel('dBiasDrivingSigma', [1; 0], ...
    'dBiasTimeConstant', [0; 0]), 'CCentroidingSensorModel:InvalidBiasTimeConstant');

objSensor = CCentroidingSensorModel('dBiasDrivingSigma', [1; 1], 'dBiasTimeConstant', [5; 5]);
verifyError(testCase, @() objSensor.step(1, [0; 0; 1], diag([0, 1, 1]), zeros(2, 1), zeros(2, 1)), ...
    'CCentroidingSensorModel:InvalidCalibration');
objSensor = objSensor.step(1, [0; 0; 1], eye(3), zeros(2, 1), zeros(2, 1));
objSensor = objSensor.step(2, [0; 0; 1], eye(3), zeros(2, 1), ones(2, 1));
verifyError(testCase, @() objSensor.step(2, [0; 0; 1], eye(3), zeros(2, 1), zeros(2, 1)), ...
    'CCentroidingSensorModel:NonMonotonicTimestamp');

[~, dMeasurement] = objSensor.reset().step(2, [0; 0; 1], eye(3), zeros(2, 1), ones(2, 1));
verifyEqual(testCase, dMeasurement, zeros(2, 1));
end
