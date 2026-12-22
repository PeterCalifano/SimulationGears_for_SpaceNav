classdef testApplyImpulsiveDeltaVError < matlab.unittest.TestCase
    %% DESCRIPTION
    % Check the stochastic impulse-error model: error-free limits, Gaussian moments, exact finite
    % rotation, scale invariance and random-number use. Every test restores the caller's generator.
    % -------------------------------------------------------------------------------------------------------------
    %% CHANGELOG
    % 29-09-2026  Pietro Califano, Codex gpt-6  Generalize impulse scaling regressions.
    % 29-09-2026  Pietro Califano, Codex gpt-6  Cover exact finite-angle rotation.
    % 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Merge repeated cases; check the ensemble variance.
    % -------------------------------------------------------------------------------------------------------------
    %% DEPENDENCIES
    % ApplyImpulsiveDeltaVError.
    % -------------------------------------------------------------------------------------------------------------

    methods (TestMethodSetup)
        function preserveCallerRng(self)
            % Restore the caller's generator state after each test.
            strCallerRngState = rng;
            self.addTeardown(@() rng(strCallerRngState));
        end
    end

    methods (Test)
        function testErrorFreeLimitsReturnNominal(self)
            % Zero dispersions keep the impulse; a negligible impulse also draws no random numbers.
            dNominalDeltaV = [0.1; -0.05; 0.2];
            self.verifyEqual(ApplyImpulsiveDeltaVError(dNominalDeltaV, 0.0, 0.0), dNominalDeltaV, ...
                'AbsTol', eps);

            dNegligibleDeltaV = [eps / 2.0; 0.0; 0.0];
            strRngBefore = rng;
            self.verifyEqual(ApplyImpulsiveDeltaVError(dNegligibleDeltaV, 0.1, 1.0), dNegligibleDeltaV);
            self.verifyEqual(rng, strRngBefore);
        end

        function testEnsembleMomentsMatchGaussianModel(self)
            % Compare mean and variance with the closed-form moments of a Gaussian angle and scale.
            rng(20261222);
            dNumDraws = 10000;
            dNominalDeltaV = [1.0; 0.0; 0.0];
            dSigmaMagnitude = 0.05;
            dSigmaDirection = 0.8;
            dImpulseSamples = zeros(3, dNumDraws);
            for dDrawIdx = 1:dNumDraws
                dImpulseSamples(:, dDrawIdx) = ApplyImpulsiveDeltaVError( ...
                    dNominalDeltaV, dSigmaMagnitude, dSigmaDirection);
            end

            % E[cos(a)] = exp(-s^2/2) and E[cos(a)^2] = (1 + exp(-2 s^2))/2 for a ~ N(0, s^2).
            dMeanCosine = exp(-0.5 * dSigmaDirection^2);
            dSecondCosMoment = 0.5 * (1.0 + exp(-2.0 * dSigmaDirection^2));
            dSecondScaleMoment = 1.0 + dSigmaMagnitude^2;
            dVariance = [dSecondScaleMoment * dSecondCosMoment - dMeanCosine^2; ...
                0.5 * dSecondScaleMoment * (1.0 - dSecondCosMoment) * [1.0; 1.0]];

            self.verifyLessThan(abs(mean(dImpulseSamples, 2) - dMeanCosine * dNominalDeltaV), ...
                6.0 * sqrt(dVariance / dNumDraws));
            self.verifyEqual(var(dImpulseSamples, 0, 2), dVariance, 'RelTol', 0.1);
            self.verifyEqual(std(vecnorm(dImpulseSamples)), dSigmaMagnitude, 'RelTol', 0.05);
        end

        function testMagnitudeAndDirectionErrorsAreSeparate(self)
            % A magnitude error keeps the direction and a direction error keeps the magnitude.
            rng(7);
            dNominalDeltaV = [-0.3; 2.0; 1.5];
            for dDrawIdx = 1:20
                dScaledDeltaV = ApplyImpulsiveDeltaVError(dNominalDeltaV, 0.1, 0.0);
                self.verifyEqual(cross(dScaledDeltaV, dNominalDeltaV), zeros(3, 1), 'AbsTol', 1e-14);

                dRotatedDeltaV = ApplyImpulsiveDeltaVError(dNominalDeltaV, 0.0, 1.7);
                self.verifyEqual(norm(dRotatedDeltaV), norm(dNominalDeltaV), 'RelTol', 1e-14);
                self.verifyGreaterThan(norm(dRotatedDeltaV - dNominalDeltaV), 0.0);
            end
        end

        function testImpulseErrorIsScaleInvariant(self)
            % Equal draws give the same relative error for every impulse size.
            dNominalDeltaV = [0.3; -0.5; 0.8];
            rng(43);
            dReferenceDeltaV = ApplyImpulsiveDeltaVError(dNominalDeltaV, 0.05, 0.01);
            for dImpulseScale = [1e-7, 1e-3, 10.0]
                rng(43);
                dRealizedDeltaV = ApplyImpulsiveDeltaVError( ...
                    dImpulseScale * dNominalDeltaV, 0.05, 0.01);
                self.verifyEqual(dRealizedDeltaV / dImpulseScale, dReferenceDeltaV, 'AbsTol', 5e-15);
            end
        end

        function testFiniteAngleMatchesTrigOracle(self)
            % Replay the documented draw order and compare with the rotation about a normal axis.
            % Cover small angles, half a turn, more than a turn, and a scale that reverses the impulse.
            dNominalDeltaV = [0.3; -0.5; 0.8];
            rng(43);
            strReplayRng = rng;
            [dMagnitudeDraw, dUnitAxis, dAngularDraw] = ReadImpulseDraws_(dNominalDeltaV);
            self.assertLessThan(dMagnitudeDraw, 0.0, 'The reversed scale needs a negative draw.');

            for dSigmaMagnitude = [0.0, 0.1, 2.0 / abs(dMagnitudeDraw)]
                dSignedScale = 1.0 + dSigmaMagnitude * dMagnitudeDraw;
                for dTargetAngle = [1e-7, pi / 6, pi, 2.0 * pi + 0.4]
                    dSampleAngle = dTargetAngle * sign(dAngularDraw);
                    dExpectedDeltaV = dSignedScale * (cos(dSampleAngle) * dNominalDeltaV + ...
                        sin(dSampleAngle) * cross(dUnitAxis, dNominalDeltaV));

                    rng(strReplayRng);
                    dRealizedDeltaV = ApplyImpulsiveDeltaVError( ...
                        dNominalDeltaV, dSigmaMagnitude, dTargetAngle / abs(dAngularDraw));
                    self.verifyEqual(dRealizedDeltaV, dExpectedDeltaV, ...
                        'AbsTol', 64.0 * eps * norm(dNominalDeltaV));
                end
            end
        end
    end
end

function [dMagnitudeDraw, dUnitAxis, dAngularDraw] = ReadImpulseDraws_(dNominalDeltaV)
% Read one magnitude draw, the rotation axis normal to the impulse, and one angular draw.
arguments (Input)
    dNominalDeltaV (3, 1) double
end

arguments (Output)
    dMagnitudeDraw (1, 1) double
    dUnitAxis      (3, 1) double
    dAngularDraw   (1, 1) double
end

dMagnitudeDraw = randn(1, 1);
dAxisDraw = randn(3, 1);
dAngularDraw = randn(1, 1);

% Remove the axis part along the impulse with a double cross product.
dUnitImpulse = dNominalDeltaV / norm(dNominalDeltaV);
dUnitAxis = cross(dUnitImpulse, cross(dAxisDraw, dUnitImpulse));
dUnitAxis = dUnitAxis / norm(dUnitAxis);
end
