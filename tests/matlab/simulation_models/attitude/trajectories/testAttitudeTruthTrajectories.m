classdef testAttitudeTruthTrajectories < matlab.unittest.TestCase
    %% DESCRIPTION
    % Check the attitude truth trajectories: MRP spline, trapezoidal eigenaxis slew and piecewise
    % slerp. Attitudes are active body-to-inertial rotations with right-multiplied increments, and
    % rates are in body axes. Expected values come from closed-form motions, hand-computed slew
    % profiles and independent integration of dR/dt = R*skew(omega_B).
    % -------------------------------------------------------------------------------------------------------------
    %% CHANGELOG
    % 13-12-2026  Pietro Califano, Codex GPT-6  Add attitude truth trajectory regressions.
    % 13-12-2026  Pietro Califano, Claude Opus 5.5  Readability pass.
    % 13-12-2026  Codex, GPT-6  Cover long-path accuracy and slew timing edge cases.
    % 15-12-2026  Pietro Califano, Claude (Opus 5.5)  Cover the duration-constrained slew.
    % -------------------------------------------------------------------------------------------------------------

    methods (Test)
        function constantRate(self)
            % A constant body Z rate from a non-identity start. Spline and slerp must reproduce
            % the closed-form attitude and rate between the samples.
            dStartDCM = [1, 0, 0; 0, 0, -1; 0, 1, 0];
            dTimeSec = 20 + [0, 0.07, 0.16, 0.29, 0.44, 0.57, 0.7, 0.84, 1];
            dRate = 0.3;
            dSamples = zeros(3, 3, numel(dTimeSec));
            for dIdx = 1:numel(dTimeSec)
                dSamples(:, :, dIdx) = dStartDCM*YawDCM_(dRate*(dTimeSec(dIdx)-20));
            end
            strSpline = FitMrpAttitudeSpline(dTimeSec, dSamples);
            strSlerp = FitSlerpTruth(dTimeSec, dSamples);

            for dQuerySec = linspace(dTimeSec(1), dTimeSec(end), 41)
                dExpected = dStartDCM*YawDCM_(dRate*(dQuerySec-20));
                [dSpline, dSplineRate, dSplineAccel] = EvalMrpAttitudeSpline(strSpline, dQuerySec);
                [dSlerp, dSlerpRate] = EvalSlerpTruth(strSlerp, dQuerySec);
                self.verifyEqual(dSpline, dExpected, 'AbsTol', 1e-6);
                self.verifyEqual(dSplineRate, [0; 0; dRate], 'AbsTol', 1e-5);
                self.verifyEqual(dSplineAccel, zeros(3, 1), 'AbsTol', 1e-6);
                self.verifyEqual(dSlerp, dExpected, 'AbsTol', 2e-15);
                self.verifyEqual(dSlerpRate, [0; 0; dRate], 'AbsTol', 2e-15);
            end
        end

        function smoothNoncommutingSlew(self)
            % Vary pitch and yaw together. The analytic rate has all three body components.
            % The spline must pass through every sample.
            dTimeSec = linspace(-1.25, 1.25, 34);
            dTimeSec(2:2:end-1) = dTimeSec(2:2:end-1) - 0.011;
            dSamples = zeros(3, 3, numel(dTimeSec));
            for dIdx = 1:numel(dTimeSec)
                dSamples(:, :, dIdx) = SmoothTruth_(dTimeSec(dIdx));
            end
            strSpline = FitMrpAttitudeSpline(dTimeSec, dSamples);
            for dIdx = 1:numel(dTimeSec)
                dFitted = EvalMrpAttitudeSpline(strSpline, dTimeSec(dIdx));
                self.verifyEqual(dFitted, dSamples(:, :, dIdx), 'AbsTol', 2e-14);
            end

            % Compare between samples with closed-form derivatives in body axes.
            for dQuerySec = linspace(dTimeSec(1), dTimeSec(end), 103)
                [dExpected, dExpectedRate, dExpectedAccel] = SmoothTruth_(dQuerySec);
                [dFitted, dRate, dAccel] = EvalMrpAttitudeSpline(strSpline, dQuerySec);
                self.verifyEqual(dFitted, dExpected, 'AbsTol', 2e-5);
                self.verifyEqual(dRate, dExpectedRate, 'AbsTol', 1e-3);
                self.verifyEqual(dAccel, dExpectedAccel, 'AbsTol', 2e-2);
            end

            % Compare the attitude, rate and acceleration on both sides of each chart change.
            % Read the same padded boundary grid used by motion quadrature.
            dSplineBreaks = strSpline.dStartSec + strSpline.dDurationSec*strSpline.dKnots(5:end-4);
            self.verifyEqual(dSplineBreaks, dTimeSec(2:end-1), 'AbsTol', 5e-16);
            for dKnotSec = dTimeSec(2:end-1)
                [dAt, dAtRate, dAtAccel] = EvalMrpAttitudeSpline(strSpline, dKnotSec);
                for dOffsetSec = [-1e-8, 1e-8]
                    [dSide, dSideRate, dSideAccel] = EvalMrpAttitudeSpline(strSpline, ...
                        dKnotSec+dOffsetSec);
                    self.verifyEqual(dSide, dAt, 'AbsTol', 1e-8);
                    self.verifyEqual(dSideRate, dAtRate, 'AbsTol', 1e-8);
                    self.verifyEqual(dSideAccel, dAtAccel, 'AbsTol', 5e-8);
                end
            end
        end

        function longSlewChain(self)
            % The same seeded axes and cadence extend a two-leg fit to 60 smooth rest-to-rest slews.
            objStream = RandStream('mt19937ar', 'Seed', 3941);
            dAxes = randn(objStream, 3, 60);
            dAxes = dAxes ./ vecnorm(dAxes, 2, 1);
            dLengths = [2, 10, 30, 60];
            dStepsPerLeg = [80, 128];
            dErrorLimit = [1e-6, 2e-7];
            for dCadenceIdx = 1:numel(dStepsPerLeg)
                [dTimes, dTruth] = SlewChainTruth_(dAxes, dStepsPerLeg(dCadenceIdx));
                dMaxError = zeros(size(dLengths));
                for dIdx = 1:numel(dLengths)
                    dLast = 2*dStepsPerLeg(dCadenceIdx)*dLengths(dIdx) + 1;
                    dFitIdx = 1:2:dLast;
                    dQueryIdx = 2:2:dLast-1;
                    strSpline = FitMrpAttitudeSpline(dTimes(dFitIdx), dTruth(:, :, dFitIdx));
                    dMaxError(dIdx) = MaxAttitudeError_(strSpline, dTimes(dQueryIdx), ...
                        dTruth(:, :, dQueryIdx));
                    if dIdx == 1
                        strShort = strSpline;
                    end
                end
                self.log(matlab.unittest.Verbosity.Terse, ...
                    sprintf('Slew peak errors [rad] at %.6f s, 2/10/30/60 legs: %s', ...
                        dTimes(3), mat2str(dMaxError, 6)));
                self.verifyLessThan(max(dMaxError), dErrorLimit(dCadenceIdx), mat2str(dMaxError));
                self.verifyLessThan(max(dMaxError), 1.5*dMaxError(1), ...
                    sprintf('Length-dependent errors [rad]: %s', mat2str(dMaxError)));

                % Extending the sequence cannot change an interior span with the same samples.
                for dQuerySec = [25.1, 49.9, 50.1, 75.1]
                    [dShortDCM, dShortRate, dShortAccel] = EvalMrpAttitudeSpline(strShort, dQuerySec);
                    [dLongDCM, dLongRate, dLongAccel] = EvalMrpAttitudeSpline(strSpline, dQuerySec);
                    self.verifyEqual(dLongDCM, dShortDCM);
                    self.verifyEqual(dLongRate, dShortRate);
                    self.verifyEqual(dLongAccel, dShortAccel);
                end
            end
        end

        function longTorqueFreeTumble(self)
            % Independently integrate an asymmetric body at tighter tolerances than the fit target.
            dTimes = 0:0.5:3000;
            dInertia = [2; 3; 5];
            strOptions = odeset('RelTol', 3e-13, 'AbsTol', 1e-14);
            [~, dTruthState] = ode113(@(~, dState) TorqueFreeRhs_(dState, dInertia), ...
                dTimes, [1; 0; 0; 0; 0.06; -0.04; 0.09], strOptions);
            dTruth = zeros(3, 3, numel(dTimes));
            for dIdx = 1:numel(dTimes)
                dQuat = dTruthState(dIdx, 1:4).';
                dTruth(:, :, dIdx) = Quat2DCM(dQuat/norm(dQuat), false).';
            end

            dLengths = [100, 1000, 3000];
            dMaxError = zeros(size(dLengths));
            for dIdx = 1:numel(dLengths)
                dLast = 2*dLengths(dIdx) + 1;
                dFitIdx = 1:2:dLast;
                dQueryIdx = 2:2:dLast-1;
                strSpline = FitMrpAttitudeSpline(dTimes(dFitIdx), dTruth(:, :, dFitIdx));
                dMaxError(dIdx) = MaxAttitudeError_(strSpline, dTimes(dQueryIdx), ...
                    dTruth(:, :, dQueryIdx));
            end
            self.log(matlab.unittest.Verbosity.Terse, ...
                sprintf('Torque-free peak errors [rad], 100/1000/3000 s: %s', mat2str(dMaxError, 6)));
            self.verifyLessThan(max(dMaxError), 2e-7, mat2str(dMaxError));
            self.verifyLessThan(max(dMaxError), 1.5*dMaxError(1), ...
                sprintf('Length-dependent errors [rad]: %s', mat2str(dMaxError)));
        end

        function shadowAndFiniteDifference(self)
            % Rotate about Z by more than a full turn. The yaw passes pi and 3*pi, where the
            % principal MRP set switches to its shadow set.
            dTimeSec = 0:0.05:12;
            dSamples = zeros(3, 3, numel(dTimeSec));
            dYaw = 2.7 + 0.65*dTimeSec + 0.10*sin(dTimeSec);
            for dIdx = 1:numel(dTimeSec)
                dSamples(:, :, dIdx) = YawDCM_(dYaw(dIdx));
            end
            strSpline = FitMrpAttitudeSpline(dTimeSec, dSamples);

            % Check the input itself: the principal MRP jumps twice, and finite differences of
            % the wrapped yaw angle reach spurious rates.
            dPrincipal = atan2(reshape(dSamples(2, 1, :), 1, []), ...
                               reshape(dSamples(1, 1, :), 1, []));
            dPrincipalMrp = tan(dPrincipal/4);
            dFiniteDiff = diff(dPrincipal)./diff(dTimeSec);
            self.verifyEqual(nnz(abs(diff(dPrincipalMrp)) > 1.9), 2);
            self.verifyGreaterThan(max(abs(dFiniteDiff)), 100);

            % The fit must follow the closed-form yaw, yaw rate and yaw acceleration at the
            % midpoints between samples, with no spurious rate at the switches.
            dMidSec = (dTimeSec(1:end-1) + dTimeSec(2:end))/2;
            dFittedRate = zeros(size(dMidSec));
            for dIdx = 1:numel(dMidSec)
                [dFitted, dRate, dAccel] = EvalMrpAttitudeSpline(strSpline, dMidSec(dIdx));
                dFittedRate(dIdx) = dRate(3);
                dExpectedYaw = 2.7 + 0.65*dMidSec(dIdx) + 0.10*sin(dMidSec(dIdx));
                self.verifyEqual(dFitted, YawDCM_(dExpectedYaw), 'AbsTol', 2e-6);
                self.verifyEqual(dAccel, [0; 0; -0.1*sin(dMidSec(dIdx))], 'AbsTol', 1e-3);
            end
            self.verifyEqual(dFittedRate, 0.65 + 0.10*cos(dMidSec), 'AbsTol', 2e-4);
            self.verifyLessThan(max(abs(dFittedRate)), 0.76);
        end

        function sparseWindowCrossesPole(self)
            % Each adjacent arc is less than pi, but the endpoint window reaches the
            % antipode of its first lifted quaternion. A new reference keeps the fit finite.
            dTimeSec = 0:3;
            dSamples = zeros(3, 3, 4);
            for dIdx = 1:4
                dSamples(:, :, dIdx) = YawDCM_((dIdx-1)*2*pi/3);
            end
            strSpline = FitMrpAttitudeSpline(dTimeSec, dSamples);
            for dIdx = 1:4
                [dFitted, dRate, dAccel] = EvalMrpAttitudeSpline(strSpline, dTimeSec(dIdx));
                self.verifyEqual(dFitted, dSamples(:, :, dIdx), 'AbsTol', 3e-15);
                self.verifyTrue(all(isfinite([dRate; dAccel])));
            end
        end

        function trapezoidLimitsAndHolds(self)
            % A 2 rad slew limited to 0.5 rad/s and 0.5 rad/s^2: 1 s ramps around a 3 s coast,
            % from 10 s to 15 s.
            dStartDCM = [1, 0, 0; 0, 0, -1; 0, 1, 0];
            dEndDCM = dStartDCM*YawDCM_(2);
            strSlew = BuildTrapezoidSlew(dStartDCM, dEndDCM, 10, 0.5, 0.5);
            self.verifyEqual(strSlew.dEndSec, 15, 'AbsTol', 2e-14);

            % Hand-computed poses and rates resolve both ramps, the coast and the two holds.
            dQuerySec = [9, 10, 10.5, 11, 12.5, 14, 14.5, 15, 16];
            dAngle = [0, 0, 0.0625, 0.25, 1, 1.75, 1.9375, 2, 2];
            dRate = [0, 0, 0.25, 0.5, 0.5, 0.5, 0.25, 0, 0];
            dAccel = [0, 0.5, 0.5, 0, 0, -0.5, -0.5, 0, 0];
            for dIdx = 1:numel(dQuerySec)
                [dRotation, dOmegaB, dAlphaB] = EvalTrapezoidSlew(strSlew, dQuerySec(dIdx));
                self.verifyEqual(dRotation, dStartDCM*YawDCM_(dAngle(dIdx)), 'AbsTol', 2e-15);
                self.verifyEqual(dOmegaB, [0; 0; dRate(dIdx)], 'AbsTol', 2e-15);
                self.verifyEqual(dAlphaB, [0; 0; dAccel(dIdx)], 'AbsTol', 2e-15);
            end
        end

        function shortAndZeroSlews(self)
            % A half-radian command at 2 rad/s^2 reaches 1 rad/s with no coast.
            strShort = BuildTrapezoidSlew(eye(3), YawDCM_(-0.5), 0, 3, 2);
            self.verifyEqual(strShort.dDurationSec, 1, 'AbsTol', 1e-15);
            self.verifyEqual(strShort.dCoastSec, 0);
            [dMidDCM, dMidRate] = EvalTrapezoidSlew(strShort, 0.5);
            self.verifyEqual(dMidDCM, YawDCM_(-0.25), 'AbsTol', 1e-15);
            self.verifyEqual(dMidRate, [0; 0; -1], 'AbsTol', 1e-15);
            for dQuerySec = [0.25, 0.75]
                [~, ~, dRampAccel] = EvalTrapezoidSlew(strShort, dQuerySec);
                self.verifyEqual(dRampAccel, [0; 0; 2*sign(dQuerySec-0.5)], 'AbsTol', 1e-15);
            end
            [dEndDCM, dEndRate, dEndAccel] = EvalTrapezoidSlew(strShort, 1.01);
            self.verifyEqual(dEndDCM, YawDCM_(-0.5));
            self.verifyEqual(dEndRate, zeros(3, 1));
            self.verifyEqual(dEndAccel, zeros(3, 1));

            % Equal endpoints give a zero-length slew that holds the attitude at every epoch.
            dSameDCM = YawDCM_(0.3);
            strZero = BuildTrapezoidSlew(dSameDCM, dSameDCM, 3, 0.5, 2);
            for dQuerySec = [2, 3, 4]
                [dHold, dRate, dAccel] = EvalTrapezoidSlew(strZero, dQuerySec);
                self.verifyEqual(dHold, dSameDCM);
                self.verifyEqual(dRate, zeros(3, 1));
                self.verifyEqual(dAccel, zeros(3, 1));
            end
        end

        function largeEpochRoundoffSlew(self)
            % The quaternion round trip leaves a nonzero roundoff-sized relative angle.
            dStartDCM = RotationVectorToDCM([0.3; -0.2; 0.4]);
            dEndDCM = Quat2DCM(DCM2quat(dStartDCM.', false), false).';
            self.verifyNotEqual(dStartDCM, dEndDCM);
            dEpochSec = 8e8;
            strHold = BuildTrapezoidSlew(dStartDCM, dEndDCM, dEpochSec, 1, 1);
            self.verifyEqual(strHold.dDurationSec, 0);
            for dQuerySec = dEpochSec + [-eps(dEpochSec), 0, eps(dEpochSec)]
                [dHold, dRate, dAccel] = EvalTrapezoidSlew(strHold, dQuerySec);
                self.verifyEqual(dHold, dStartDCM);
                self.verifyEqual(dRate, zeros(3, 1));
                self.verifyEqual(dAccel, zeros(3, 1));
            end

            self.verifyError(@() BuildTrapezoidSlew(eye(3), YawDCM_(0.1), dEpochSec, 1e17, 1e17), ...
                'BuildTrapezoidSlew:Timing');
        end

        function durationConstrainedSlew(self)
            % A 1 rad yaw in exactly 4 s at 0.5 rad/s^2 solves w^2 - 2w + 0.5 = 0: w = 1 - 1/sqrt(2),
            % ramps of 2 - sqrt(2) s and a 2*sqrt(2) s coast. It ends at 4 s at rest.
            strSlew = BuildTrapezoidSlew(eye(3), YawDCM_(1), 10, 1, 0.5, 4);
            self.verifyFalse(strSlew.bSaturated);
            self.verifyEqual(strSlew.dPeakRate, 1 - 1/sqrt(2), 'AbsTol', 1e-15);
            self.verifyEqual(strSlew.dRampSec, 2 - sqrt(2), 'AbsTol', 1e-15);
            self.verifyEqual(strSlew.dCoastSec, 2*sqrt(2), 'AbsTol', 1e-14);
            self.verifyEqual(strSlew.dEndSec, 14);
            [dEndDCM, dEndRate] = EvalTrapezoidSlew(strSlew, 14);
            self.verifyEqual(dEndDCM, YawDCM_(1), 'AbsTol', 1e-15);
            self.verifyEqual(dEndRate, zeros(3, 1));

            % By symmetry the slew is half done at mid-time; 0.1 s before the end the rate is 0.05 rad/s.
            self.verifyEqual(EvalTrapezoidSlew(strSlew, 12), YawDCM_(0.5), 'AbsTol', 1e-15);
            [dLateDCM, dLateRate] = EvalTrapezoidSlew(strSlew, 13.9);
            self.verifyEqual(dLateRate, [0; 0; 0.05], 'AbsTol', 1e-14);
            self.verifyEqual(dLateDCM, YawDCM_(1 - 0.5*0.5*0.1^2), 'AbsTol', 1e-14);
        end

        function durationConstrainedBoundAndSaturation(self)
            % At theta = a*T^2/4 = 2 rad (a = 0.5 rad/s^2, T = 4 s) the profile is triangular with
            % peak a*T/2 = 1 rad/s.
            strTriangle = BuildTrapezoidSlew(eye(3), YawDCM_(2), 0, 2, 0.5, 4);
            self.verifyFalse(strTriangle.bSaturated);
            self.verifyEqual(strTriangle.dPeakRate, 1, 'AbsTol', 1e-7);
            self.verifyEqual(strTriangle.dCoastSec, 0, 'AbsTol', 1e-7);
            self.verifyEqual(EvalTrapezoidSlew(strTriangle, 4), YawDCM_(2), 'AbsTol', 1e-15);

            % 2.5 rad exceeds a*T^2/4: the record keeps the minimum-time slew of 2*sqrt(5) s.
            strLong = BuildTrapezoidSlew(eye(3), YawDCM_(2.5), 0, 2, 0.5, 4);
            self.verifyTrue(strLong.bSaturated);
            self.verifyEqual(strLong.dDurationSec, 2*sqrt(5), 'AbsTol', 1e-14);

            % A 0.2 rad/s cap is below the 1 - 1/sqrt(2) rad/s that 1 rad in 4 s needs. The minimum-
            % time slew takes 0.4 s ramps and a 4.6 s coast, 5.4 s in total.
            strCapped = BuildTrapezoidSlew(eye(3), YawDCM_(1), 0, 0.2, 0.5, 4);
            self.verifyTrue(strCapped.bSaturated);
            self.verifyEqual(strCapped.dDurationSec, 5.4, 'AbsTol', 1e-14);
        end

        function trapezoidHalfTurnAndBoundary(self)
            dStartDCM = [1, 0, 0; 0, 0, -1; 0, 1, 0];
            dHalfTurn = dStartDCM*diag([-1, -1, 1]);
            strHalf = BuildTrapezoidSlew(dStartDCM, dHalfTurn, 0, 1, 1);
            self.verifyEqual(strHalf.dDurationSec, pi+1, 'AbsTol', 2e-15);
            [dMid, dRate, dAccel] = EvalTrapezoidSlew(strHalf, (pi+1)/2);
            self.verifyEqual(dMid, dStartDCM*YawDCM_(pi/2), 'AbsTol', 2e-15);
            self.verifyEqual(dRate, [0; 0; 1], 'AbsTol', 2e-15);
            self.verifyEqual(dAccel, zeros(3, 1));
            self.verifyEqual(EvalTrapezoidSlew(strHalf, pi+2), dHalfTurn);

            % A 1 rad command with rate and acceleration limits of 1 is at the coast boundary.
            strBoundary = BuildTrapezoidSlew(eye(3), YawDCM_(1), 0, 1, 1);
            self.verifyEqual(strBoundary.dCoastSec, 0, 'AbsTol', 2e-15);
            self.verifyEqual(strBoundary.dDurationSec, 2, 'AbsTol', 2e-15);
            [dMid, dRate] = EvalTrapezoidSlew(strBoundary, 1);
            self.verifyEqual(dMid, YawDCM_(0.5), 'AbsTol', 2e-15);
            self.verifyEqual(dRate, [0; 0; 1], 'AbsTol', 2e-15);
        end

        function priorCubicRecord(self)
            % A cubic clamped record with evenly spaced controls describes a linear MRP.
            strCubic = struct( ...
                'dStartSec', 0, ...
                'dEndSec', 1, ...
                'dDurationSec', 1, ...
                'dRefDCM', eye(3), ...
                'dKnots', [0, 0, 0, 0, 1, 1, 1, 1], ...
                'dControl', [zeros(2, 4); 0, 0.025, 0.05, 0.075], ...
                'dControlD1', [zeros(2, 3); 0.075, 0.075, 0.075], ...
                'dControlD2', zeros(3, 2));
            [dDCM, dRate, dAccel] = EvalMrpAttitudeSpline(strCubic, 0.5);
            dMrp = 0.0375;
            self.verifyEqual(dDCM, YawDCM_(4*atan(dMrp)), 'AbsTol', 2e-15);
            self.verifyEqual(dRate, [0; 0; 0.3/(1+dMrp^2)], 'AbsTol', 2e-15);
            self.verifyEqual(dAccel, [0; 0; -8*0.075^2*dMrp/(1+dMrp^2)^2], 'AbsTol', 2e-15);
        end

        function integratedRates(self)
            % Integrate dR/dt = R*skew(omega_B) independently of both fitted time laws.
            dTimes = -1:0.1:1;
            dSamples = zeros(3, 3, numel(dTimes));
            for dIdx = 1:numel(dTimes)
                dSamples(:, :, dIdx) = SmoothTruth_(dTimes(dIdx));
            end
            strSpline = FitMrpAttitudeSpline(dTimes, dSamples);
            VerifyIntegration_(self, @(dQuery) EvalMrpAttitudeSpline(strSpline, dQuery), ...
                [-1, -0.7, -0.2, 0.4, 1], dSamples(:, :, 1));

            dStartDCM = [1, 0, 0; 0, 0, -1; 0, 1, 0];
            dEndDCM = dStartDCM*YawDCM_(-2);
            strSlew = BuildTrapezoidSlew(dStartDCM, dEndDCM, 0, 0.5, 0.5);
            VerifyIntegration_(self, @(dQuery) EvalTrapezoidSlew(strSlew, dQuery), ...
                [-1, 0, 0.5, 1, 2.4, 4, 4.7, 5, 6], dStartDCM);

            strSlerp = FitSlerpTruth([0, 2], cat(3, dStartDCM, dEndDCM));
            VerifyIntegration_(self, @(dQuery) EvalSlerpTruth(strSlerp, dQuery), ...
                [0, 0.3, 1.7, 2], dStartDCM);
        end

        function slerpKnotAndSupport(self)
            % The fallback rate at an interior sample is the outgoing geodesic rate.
            strSlerp = FitSlerpTruth([0, 1, 2], cat(3, eye(3), YawDCM_(0.2), YawDCM_(-0.1)));
            [~, dBefore] = EvalSlerpTruth(strSlerp, 1-1e-8);
            [dAtKnot, dAtRate] = EvalSlerpTruth(strSlerp, 1);
            self.verifyEqual(dBefore, [0; 0; 0.2], 'AbsTol', 1e-15);
            self.verifyEqual(dAtKnot, YawDCM_(0.2), 'AbsTol', 1e-15);
            self.verifyEqual(dAtRate, [0; 0; -0.3], 'AbsTol', 1e-15);
            self.verifyError(@() EvalSlerpTruth(strSlerp, -0.001), 'EvalSlerpTruth:TimeSupport');

            % A two-pose half turn has two equally short arcs. The endpoint remains exact.
            strHalf = FitSlerpTruth([0, 1], cat(3, eye(3), diag([-1, -1, 1])));
            [dMid, dRate] = EvalSlerpTruth(strHalf, 0.5);
            self.verifyEqual(norm(dRate), pi, 'AbsTol', 1e-15);
            self.verifyEqual(dMid(1, 1), 0, 'AbsTol', 2e-15);
            self.verifyEqual(EvalSlerpTruth(strHalf, 1), diag([-1, -1, 1]));
        end

        function inputRejection(self)
            % A constant attitude gives zero rate and acceleration. Queries outside the fit,
            % repeated epochs, adjacent half turns and improper rotations raise their errors.
            dSamples = repmat(eye(3), 1, 1, 4);
            strSpline = FitMrpAttitudeSpline([0, 1, 2, 3], dSamples);
            [dHold, dRate, dAccel] = EvalMrpAttitudeSpline(strSpline, 2.25);
            self.verifyEqual(dHold, eye(3));
            self.verifyEqual(dRate, zeros(3, 1));
            self.verifyEqual(dAccel, zeros(3, 1));
            self.verifyError(@() EvalMrpAttitudeSpline(strSpline, 4), ...
                'EvalMrpAttitudeSpline:TimeSupport');
            self.verifyError(@() FitMrpAttitudeSpline([0, 1, 1, 3], dSamples), ...
                'FitMrpAttitudeSpline:TimeGrid');
            self.verifyError(@() FitMrpAttitudeSpline([0, eps, 2*eps, 1], dSamples), ...
                'FitMrpAttitudeSpline:Chart');
            dSamples(:, :, 2) = diag([-1, -1, 1]);
            self.verifyError(@() FitMrpAttitudeSpline([0, 1, 2, 3], dSamples), ...
                'FitMrpAttitudeSpline:HalfTurn');
            dSamples(:, :, 2) = diag([1, 1, -1]);
            self.verifyError(@() FitMrpAttitudeSpline([0, 1, 2, 3], dSamples), ...
                'FitMrpAttitudeSpline:DCM');
            self.verifyError(@() BuildTrapezoidSlew(eye(3), dSamples(:, :, 2), 0, 1, 1), ...
                'BuildTrapezoidSlew:DCM');
            self.verifyError(@() FitSlerpTruth([0, 1, 2, 3], dSamples), 'FitSlerpTruth:DCM');
        end
    end
end

function [dTimeSec, dDCM_INfromB] = SlewChainTruth_(dAxes, dStepsPerLeg)
%% SIGNATURE
% [dTimeSec, dDCM_INfromB] = SlewChainTruth_(dAxes, dStepsPerLeg)
% -------------------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Tabulate independent truth at each sample and midpoint for 50 s, 1.5*pi rad slews.
%% INPUT
% dAxes          Unit body eigenaxis for each leg.
% dStepsPerLeg   Number of sample intervals per leg.
% -------------------------------------------------------------------------------------------------------------
%% OUTPUT
% dTimeSec      Alternating fit and midpoint epochs [s].
% dDCM_INfromB  Active attitude at each epoch.
% -------------------------------------------------------------------------------------------------------------
%% CHANGELOG
% 13-12-2026  Codex, GPT-6  Construct a repeatable noncommuting slew chain.
% -------------------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% RotationVectorToDCM.
% -------------------------------------------------------------------------------------------------------------

arguments (Input)
    dAxes        (3,:) double
    dStepsPerLeg (1,1) double
end

arguments (Output)
    dTimeSec     (1,:) double
    dDCM_INfromB (3,3,:) double
end

%% Function code

% Septic time scaling has zero first three derivatives at the joins.
dHalfSteps = 2*dStepsPerLeg;
dPhase = (0:dHalfSteps)/dHalfSteps;
dAngle = (1.5*pi)*dPhase.^4.*(35 + dPhase.*(-84 + dPhase.*(70 - 20*dPhase)));
dNumLegs = size(dAxes, 2);
dTimeSec = (0:dHalfSteps*dNumLegs)*(50/dHalfSteps);
dDCM_INfromB = zeros(3, 3, numel(dTimeSec));
dLegStart = eye(3);
for dLeg = 1:dNumLegs
    dFirst = (dLeg-1)*dHalfSteps + 1;
    for dPhaseIdx = 1:dHalfSteps+1
        dDCM_INfromB(:, :, dFirst+dPhaseIdx-1) = dLegStart * ...
            RotationVectorToDCM(dAngle(dPhaseIdx)*dAxes(:, dLeg));
    end
    dLegStart = dDCM_INfromB(:, :, dFirst+dHalfSteps);
end
end

function dMaxAngleRad = MaxAttitudeError_(strSpline, dTimeSec, dDCM_INfromB)
%% SIGNATURE
% dMaxAngleRad = MaxAttitudeError_(strSpline, dTimeSec, dDCM_INfromB)
% -------------------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Compute the maximum geodesic attitude error through the Frobenius chord distance.
% This form retains precision for small errors.
% -------------------------------------------------------------------------------------------------------------
%% INPUT
% strSpline     Fitted MRP record.
% dTimeSec      Query epochs [s].
% dDCM_INfromB  Independent reference rotations at the query epochs.
% -------------------------------------------------------------------------------------------------------------
%% OUTPUT
% dMaxAngleRad  Maximum relative rotation angle [rad].
% -------------------------------------------------------------------------------------------------------------
%% CHANGELOG
% 13-12-2026  Codex, GPT-6  Measure long-trajectory interpolation error.
% -------------------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% EvalMrpAttitudeSpline.
% -------------------------------------------------------------------------------------------------------------

arguments (Input)
    strSpline    (1,1) struct
    dTimeSec     (1,:) double
    dDCM_INfromB (3,3,:) double
end

arguments (Output)
    dMaxAngleRad (1,1) double
end

%% Function code
dMaxChord = 0;
for dIdx = 1:numel(dTimeSec)
    dFit = EvalMrpAttitudeSpline(strSpline, dTimeSec(dIdx));
    dMaxChord = max(dMaxChord, norm(dFit-dDCM_INfromB(:, :, dIdx), 'fro'));
end
dMaxAngleRad = 2*asin(min(1, dMaxChord/(2*sqrt(2))));
end

function dRhs = TorqueFreeRhs_(dState, dInertia)
%% SIGNATURE
% dRhs = TorqueFreeRhs_(dState, dInertia)
% -------------------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Integrate the active quaternion and Euler's torque-free equations for independent truth.
% -------------------------------------------------------------------------------------------------------------
%% INPUT
% dState     Scalar-first active quaternion followed by body angular velocity.
% dInertia   Principal moments of inertia.
% -------------------------------------------------------------------------------------------------------------
%% OUTPUT
% dRhs       Time derivatives of the seven state coordinates.
% -------------------------------------------------------------------------------------------------------------
%% CHANGELOG
% 13-12-2026  Codex, GPT-6  Produce independent torque-free test truth.
% -------------------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% [-]
% -------------------------------------------------------------------------------------------------------------

arguments (Input)
    dState   (7,1) double
    dInertia (3,1) double
end

arguments (Output)
    dRhs (7,1) double
end

%% Function code
dQuatVec = dState(2:4);
dOmegaB = dState(5:7);
dQuatDot = 0.5*[-dot(dQuatVec, dOmegaB); dState(1)*dOmegaB + cross(dQuatVec, dOmegaB)];
dOmegaDot = -cross(dOmegaB, dInertia.*dOmegaB)./dInertia;
dRhs = [dQuatDot; dOmegaDot];
end

function dDCM = YawDCM_(dAngle)
%% SIGNATURE
% dDCM = YawDCM_(dAngle)
% -------------------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Build the active rotation about +Z in closed form, as test truth independent of MathCore.
% -------------------------------------------------------------------------------------------------------------
%% INPUT
% dAngle   Rotation angle about +Z [rad].
% -------------------------------------------------------------------------------------------------------------
%% OUTPUT
% dDCM     [3, 3] active rotation about +Z.
% -------------------------------------------------------------------------------------------------------------
%% CHANGELOG
% 13-12-2026  Pietro Califano, Codex GPT-6  Add analytic yaw test truth.
% 13-12-2026  Pietro Califano, Claude Opus 5.5  Readability pass.
% -------------------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% [-]
% -------------------------------------------------------------------------------------------------------------

arguments (Input)
    dAngle (1,1) double
end

arguments (Output)
    dDCM (3,3) double
end

%% Function code
dCos = cos(dAngle);
dSin = sin(dAngle);
dDCM = [dCos, -dSin, 0; dSin, dCos, 0; 0, 0, 1];
end

function [dDCM, dRate, dAccel] = SmoothTruth_(dTimeSec)
%% SIGNATURE
% [dDCM, dRate, dAccel] = SmoothTruth_(dTimeSec)
% -------------------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Build the test motion R(t) = R_Y(pitch(t)) * R_Z(yaw(t)) with closed-form body rate and
% acceleration. Pitch and yaw rotations do not commute, so all three rate components vary.
% -------------------------------------------------------------------------------------------------------------
%% INPUT
% dTimeSec   Query time [s].
% -------------------------------------------------------------------------------------------------------------
%% OUTPUT
% dDCM       [3, 3] active rotation from body to inertial axes.
% dRate      [3, 1] body angular velocity in body axes [rad/s].
% dAccel     [3, 1] body angular acceleration in body axes [rad/s^2].
% -------------------------------------------------------------------------------------------------------------
%% CHANGELOG
% 13-12-2026  Pietro Califano, Codex GPT-6  Add analytic three-axis test truth.
% 13-12-2026  Pietro Califano, Claude Opus 5.5  Readability pass.
% -------------------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% YawDCM_.
% -------------------------------------------------------------------------------------------------------------

arguments (Input)
    dTimeSec (1,1) double
end

arguments (Output)
    dDCM   (3,3) double
    dRate  (3,1) double
    dAccel (3,1) double
end

%% Function code

% Evaluate the pitch and yaw angles with their first and second derivatives.
dPitch = 0.23*sin(1.3*dTimeSec);
dPitchDot = (0.23*1.3)*cos(1.3*dTimeSec);
dPitchDDot = -(0.23*1.3^2)*sin(1.3*dTimeSec);
dYaw = 0.35*dTimeSec + 0.12*sin(2*dTimeSec);
dYawDot = 0.35 + 0.24*cos(2*dTimeSec);
dYawDDot = -0.48*sin(2*dTimeSec);
dCos = cos(dPitch);
dSin = sin(dPitch);
dDCM = [dCos, 0, dSin; 0, 1, 0; -dSin, 0, dCos]*YawDCM_(dYaw);

% omega_B = R_Z(yaw)' * e_Y * pitchdot + e_Z * yawdot: the pitch axis seen in body axes
% turns with the yaw angle in the XY plane.
dRate = [sin(dYaw)*dPitchDot; cos(dYaw)*dPitchDot; dYawDot];
dAccel = [cos(dYaw)*dYawDot*dPitchDot + sin(dYaw)*dPitchDDot; ...
         -sin(dYaw)*dYawDot*dPitchDot + cos(dYaw)*dPitchDDot; dYawDDot];
end

function VerifyIntegration_(objTest, fnEvaluate, dTimeSec, dInitialDCM)
%% SIGNATURE
% VerifyIntegration_(objTest, fnEvaluate, dTimeSec, dInitialDCM)
% -------------------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Integrate dR/dt = R*skew(omega_B) from the evaluator's body rate with ode45 and compare the
% result with the evaluator's attitude at each query epoch.
% -------------------------------------------------------------------------------------------------------------
%% INPUT
% objTest       Test case that records the verifications.
% fnEvaluate    Evaluator returning [R_INfromB, omega_B] at one epoch.
% dTimeSec      [1, M] query epochs, the first one being the initial epoch [s].
% dInitialDCM   [3, 3] attitude at the first epoch.
% -------------------------------------------------------------------------------------------------------------
%% OUTPUT
% None.
% -------------------------------------------------------------------------------------------------------------
%% CHANGELOG
% 13-12-2026  Pietro Califano, Codex GPT-6  Integrate the output rates in an independent solver.
% 13-12-2026  Pietro Califano, Claude Opus 5.5  Readability pass.
% -------------------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% ode45, RateIntegrationRhs_.
% -------------------------------------------------------------------------------------------------------------

arguments (Input)
    objTest     (1,1) matlab.unittest.TestCase
    fnEvaluate  (1,1) function_handle
    dTimeSec    (1,:) double
    dInitialDCM (3,3) double
end

%% Function code
strOptions = odeset('RelTol', 1e-10, 'AbsTol', 1e-12);
[~, dIntegrated] = ode45(@(dTime, dFlat) RateIntegrationRhs_(dTime, dFlat, fnEvaluate), ...
    dTimeSec, dInitialDCM(:), strOptions);
for dIdx = 1:numel(dTimeSec)
    dExpected = fnEvaluate(dTimeSec(dIdx));
    objTest.verifyEqual(reshape(dIntegrated(dIdx, :), 3, 3), dExpected, 'AbsTol', 2e-8);
end
end

function dRhs = RateIntegrationRhs_(dTimeSec, dFlat, fnEvaluate)
%% SIGNATURE
% dRhs = RateIntegrationRhs_(dTimeSec, dFlat, fnEvaluate)
% -------------------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Return dR/dt = R*skew(omega_B) in vectorized form. Column i of skew(omega_B) is
% cross(omega_B, e_i).
% -------------------------------------------------------------------------------------------------------------
%% INPUT
% dTimeSec     Query time [s].
% dFlat        [9, 1] column-major R_INfromB.
% fnEvaluate   Evaluator returning the body rate as second output.
% -------------------------------------------------------------------------------------------------------------
%% OUTPUT
% dRhs         [9, 1] column-major dR/dt.
% -------------------------------------------------------------------------------------------------------------
%% CHANGELOG
% 13-12-2026  Pietro Califano, Codex GPT-6  Add DCM kinematic integration for the tests.
% 13-12-2026  Pietro Califano, Claude Opus 5.5  Readability pass.
% -------------------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% [-]
% -------------------------------------------------------------------------------------------------------------

arguments (Input)
    dTimeSec   (1,1) double
    dFlat      (9,1) double
    fnEvaluate (1,1) function_handle
end

arguments (Output)
    dRhs (9,1) double
end

%% Function code
[~, dRate] = fnEvaluate(dTimeSec);
dRightAction = cross(repmat(dRate, 1, 3), eye(3), 1);
dDerivative = reshape(dFlat, 3, 3)*dRightAction;
dRhs = dDerivative(:);
end
