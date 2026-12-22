classdef testGyrosModelStep < matlab.unittest.TestCase
%% DESCRIPTION
% Check GyrosModelStep, the gyroscope model behind GyrosModel: rate path without noise (mounting, misalignment,
% scale factor), statistics of the bias random walk and of the white rate noise, and random stream.
% -------------------------------------------------------------------------------------------------------------
%% CHANGELOG
% 29-10-2026  Pietro Califano, Claude Opus 5.5  First implementation.
% 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Check hand-computed rates and noise statistics instead of
%                                              copies of the formulas; remove the file-name check.
% -------------------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% GyrosModelStep.
% -------------------------------------------------------------------------------------------------------------

properties (Constant)
    dSamplingTime_s = 0.01
    % Angle and rate random walk of a MEMS gyroscope, 0.2 deg/sqrt(h) and 3 deg/h/sqrt(h)
    dAngleRandomWalk_rad_per_sqrt_s = 0.2 * pi / 180 / 60
    dRateRandomWalk_rad_per_s_per_sqrt_s = 3 * pi / 180 / 3600 / 60
end

methods (TestMethodSetup)
    function setRandomStream(testCase)
        strInitialRng = rng(2047, 'twister');
        testCase.addTeardown(@() rng(strInitialRng));
    end
end

methods (Test)
    function testRatePathWithoutNoise(testCase)
        % The mounting turns the body axes by 90 deg about Z, so the rate [1; 2; 3]e-2 is [2; -1; 3]e-2 in IMU
        % axes. The misalignment gives [1.993; -0.988; 3]e-2, then the scale factor and the bias are applied.
        dMount_IMUfromSCB = [0, 1, 0; -1, 0, 0; 0, 0, 1];
        dMisalignment = [1, 1e-3, -2e-3; 0, 1, 4e-3; 0, 0, 1];
        dPreviousBias = [1e-5; -2e-5; 3e-5];
        [dMeasured, dBias] = GyrosModelStep([0.01; 0.02; 0.03], [1e-3; -2e-3; 5e-4], dMisalignment, ...
            dMount_IMUfromSCB, 0, 0, dPreviousBias, testCase.dSamplingTime_s);
        testCase.verifyEqual(dBias, dPreviousBias);
        testCase.verifyEqual(dMeasured, [0.01995993; -0.00988024; 0.030045], 'AbsTol', 1e-15);
    end

    function testNoiseStatistics(testCase)
        % With the variances 2*K^2*Ts^2 and 2*N^2, each bias step has the variance K^2*Ts and the white noise
        % the variance N^2/Ts. The output uses the bias of the same sample. The tolerance is five standard
        % errors of a variance from 3*4000 samples.
        dTs = testCase.dSamplingTime_s;
        dK = testCase.dRateRandomWalk_rad_per_s_per_sqrt_s;
        dN = testCase.dAngleRandomWalk_rad_per_sqrt_s;
        dNumSamples = 4000;
        dBias = zeros(3, dNumSamples + 1);
        dWhiteNoise = zeros(3, dNumSamples);
        for idS = 1:dNumSamples
            [dMeasured, dBias(:, idS + 1)] = GyrosModelStep(zeros(3, 1), zeros(3, 1), eye(3), eye(3), ...
                2 * dK^2 * dTs^2, 2 * dN^2, dBias(:, idS), dTs);
            dWhiteNoise(:, idS) = dMeasured - dBias(:, idS + 1);
        end
        dTolerance = 5 * sqrt(2 / (3 * dNumSamples));
        dBiasSteps = diff(dBias, 1, 2);
        testCase.verifyEqual(mean(dBiasSteps(:).^2), dK^2 * dTs, 'RelTol', dTolerance);
        testCase.verifyEqual(mean(dWhiteNoise(:).^2), dN^2 / dTs, 'RelTol', dTolerance);

        [dMeasured, dNewBias] = GyrosModelStep(zeros(3, 1), zeros(3, 1), eye(3), eye(3), ...
            2 * dK^2 * dTs^2, 0, zeros(3, 1), dTs);
        testCase.verifyTrue(all(dNewBias ~= 0));
        testCase.verifyEqual(dMeasured, dNewBias);
    end

    function testZeroVarianceDrawsNothing(testCase)
        % A noise source that is off must not shift the random numbers of the rest of a simulation.
        strBefore = rng;
        GyrosModelStep(zeros(3, 1), zeros(3, 1), eye(3), eye(3), 0, 0, zeros(3, 1), testCase.dSamplingTime_s);
        testCase.verifyEqual(rng, strBefore);
    end
end
end
