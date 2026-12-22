classdef testGaussMarkovAccelSeq < matlab.unittest.TestCase
    %% DESCRIPTION
    % Check the generated Gauss-Markov acceleration sequence, its evaluation between grid points and
    % its contribution to the maximum-fidelity dynamics.
    % -------------------------------------------------------------------------------------------------------------
    %% CHANGELOG
    % 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Check process statistics and continuity instead of
    %                                                 field copies and a copied propagation formula.
    % -------------------------------------------------------------------------------------------------------------
    %% DEPENDENCIES
    % GenerateGaussMarkovAccelSeq, EvalGaussMarkovAccel, EvalRHS_InertialDynMaxFidelity.
    % -------------------------------------------------------------------------------------------------------------

    methods (Test)
        function testSeedControlsSequence(self)
            % One seed repeats the sequence, another changes it, and the global generator is untouched.
            fcnGenerate = @(ui32Seed) GenerateGaussMarkovAccelSeq( ...
                [10.0, 70.0], [1.0; 2.0; 3.0], [100.0; 120.0; 140.0], 10.0, ui32Seed);
            strGlobalRng = rng;
            strProfile = fcnGenerate(uint32(42));

            self.verifyEqual(fcnGenerate(uint32(42)), strProfile);
            self.verifyNotEqual(fcnGenerate(uint32(43)).dAccelGrid, strProfile.dAccelGrid);
            self.verifyEqual(rng, strGlobalRng);
        end

        function testLongSequenceHasStationaryStatistics(self)
            % Compare mean, standard deviation and one-step correlation with the process parameters.
            dSigma = [1.0; 2.0; 3.0];
            dMean = [5.0; -3.0; 0.0];
            dTimeConst = [10.0; 20.0; 5.0];
            strProfile = GenerateGaussMarkovAccelSeq([0.0, 2.0e5], dSigma, dTimeConst, 10.0, ...
                                                     uint32(7), ...
                                                     'dMeanAccel', dMean, ...
                                                     'bSampleInitialAccel', true);
            dDeviation = strProfile.dAccelGrid - dMean;
            dVariance = mean(dDeviation.^2, 2);
            dCorrelation = mean(dDeviation(:, 1:end-1) .* dDeviation(:, 2:end), 2) ./ dVariance;

            % Five standard errors are below 0.08 sigma for the slowest axis and 20000 steps.
            self.verifyLessThan(abs(mean(dDeviation, 2)), 0.08 * dSigma);
            self.verifyEqual(sqrt(dVariance), dSigma, 'RelTol', 0.05);
            self.verifyEqual(dCorrelation, exp(-10.0 ./ dTimeConst), 'AbsTol', 0.04);
        end

        function testEvaluationJoinsGridPoints(self)
            % The last segment is shorter than the step. Values are continuous and held outside the grid.
            strProfile = GenerateGaussMarkovAccelSeq([100.0, 125.0], [1.0; 2.0; 3.0], ...
                                                     [40.0; 50.0; 60.0], 10.0, uint32(7), ...
                                                     'dInitialAccel', [0.1; -0.2; 0.3], ...
                                                     'bSampleInitialAccel', false);
            self.verifyEqual(strProfile.dTimeGrid, [100.0, 110.0, 120.0, 125.0]);
            self.verifyEqual(strProfile.dAccelGrid(:, 1), [0.1; -0.2; 0.3]);

            for ui32Node = uint32(1):uint32(4)
                for dOffset = [-1e-9, 0.0, 1e-9]
                    dAccel_IN = EvalGaussMarkovAccel(strProfile.dTimeGrid(ui32Node) + dOffset, strProfile);
                    self.verifyEqual(dAccel_IN, strProfile.dAccelGrid(:, ui32Node), 'AbsTol', 1e-4);
                end
            end
            self.verifyEqual(EvalGaussMarkovAccel(95.0, strProfile), strProfile.dAccelGrid(:, 1));
            self.verifyEqual(EvalGaussMarkovAccel(130.0, strProfile), strProfile.dAccelGrid(:, 4));
        end

        function testMaxFidelityDynamicsAddSequence(self)
            % The enabled sequence adds its acceleration to the orbital dynamics and to the report.
            dStochasticAccel_IN = [1.0e-8; -2.0e-8; 3.0e-8];
            strDynParams = struct();
            strDynParams.strMainData = struct('dGM', 1.0, ...
                                              'dRefRadius', 1.0, ...
                                              'dSHcoeff', [], ...
                                              'ui16MaxSHdegree', uint16(0));
            strDynParams.strStochasticAccelData = GenerateGaussMarkovAccelSeq( ...
                [0.0, 20.0], zeros(3, 1), 100.0 * ones(3, 1), 10.0, uint32(1), ...
                'dInitialAccel', dStochasticAccel_IN, ...
                'bSampleInitialAccel', false);
            strFlags = struct('bIncludeThirdBodies', false, ...
                              'bIncludeSRP', false, ...
                              'bIncludeSphericalHarmonics', false, ...
                              'bIncludeStochasticAcceleration', true);

            [dxDerivative, strAccelInfo] = EvalRHS_InertialDynMaxFidelity( ...
                0.0, [4.0; 0.0; 0.0; 0.0; 0.2; 0.0], strDynParams, strFlags);

            self.verifyEqual(dxDerivative, [0.0; 0.2; 0.0; [-1.0 / 16.0; 0.0; 0.0] + dStochasticAccel_IN], ...
                'AbsTol', 1.0e-16);
            self.verifyEqual(strAccelInfo.dAccStochastic_IN, dStochasticAccel_IN);
        end
    end
end
