classdef testSimulateStarTrackerAttitude < matlab.unittest.TestCase
    %% DESCRIPTION
    % Check the simulator entry point of the star tracker model: the run initialization, the
    % covariance, the rate and field travel from the camera truth, the time-law decorrelation and the
    % epoch handling. Expected values are derived by hand from the profile and the geometry.
    % -----------------------------------------------------------------------------------------
    %% CHANGELOG
    % 15-12-2026  Pietro Califano, Claude (Opus 5.5)  Add the entry point tests.
    % 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Merge the trapezoid and the motion source cases.
    % 23-12-2026  Pietro Califano, Claude (Opus 5.6)  Check the profile enumeration and its names.
    % -----------------------------------------------------------------------------------------

    methods (Test)
        function testAaStrHasRollOnlyError(testCase)
            % AA-STR has no X and Y error: the measured error is a roll, and the roll
            % variance is (7.43^2 + 5.06^2) arcsec^2, the white and HFSE roots of regime 1.
            strTracker = SimulateStarTrackerAttitude(struct(), charProfile='AA_STR_PSP_ST1_ROLL', ...
                                                     ui32Seed=uint32(7));
            [strTracker, dMeasDCM] = SimulateStarTrackerAttitude(strTracker, eye(3), 100);

            dRadPerArcsec = pi / 648000;
            dExpectedCov = diag([0, 0, (7.43^2 + 5.06^2) * dRadPerArcsec^2]);
            testCase.verifyEqual(strTracker.strLastPacket.dCovST_Rad2, dExpectedCov, 'AbsTol', 1e-24);
            dErrorRad = strTracker.strLastTruth.dTotalRad;
            testCase.verifyEqual(dErrorRad(1:2), [0; 0], 'AbsTol', 1e-15);
            testCase.verifyGreaterThan(abs(dErrorRad(3)), 0);
            testCase.verifyEqual(dMeasDCM(3, 3), 1, 'AbsTol', 1e-15);
        end

        function testRateAndTravelFollowCameraTruth(testCase)
            % Slerp: a 0.02 rad turn about X in 2 s is a 0.01 rad/s rate and 0.02 rad of travel. A
            % 0.03 rad roll in 2 s moves the field by 0.03*k, with k^2 = (1 - cos a)(2 + cos a)/3 the
            % mean squared sine of the off-axis angle inside the 10 deg AA-STR cone.
            strTracker = SimulateStarTrackerAttitude(struct(), charProfile='AA_STR_PSP_ST1_ROLL', ...
                                                     ui32Seed=uint32(1), charMotionSource='SLERP');
            dTurnX = RotationVectorToDCM([0.02; 0; 0]);
            dTurnXZ = dTurnX * RotationVectorToDCM([0; 0; 0.03]);
            strTracker = SimulateStarTrackerAttitude(strTracker, eye(3), 10);
            testCase.verifyEqual(strTracker.dLastFieldTravelRad, 0);

            strTracker = SimulateStarTrackerAttitude(strTracker, dTurnX, 12);
            testCase.verifyEqual(strTracker.dLastOmegaST_RadPerSec, [0.01; 0; 0], 'AbsTol', 1e-12);
            testCase.verifyEqual(strTracker.dLastFieldTravelRad, 0.02, 'AbsTol', 1e-12);

            strTracker = SimulateStarTrackerAttitude(strTracker, dTurnXZ, 14);
            dCosHalfAngle = cosd(10);
            dRollWeight = sqrt((1 - dCosHalfAngle) * (2 + dCosHalfAngle) / 3);
            testCase.verifyEqual(strTracker.dLastOmegaST_RadPerSec, [0; 0; 0.015], 'AbsTol', 1e-12);
            testCase.verifyEqual(strTracker.dLastFieldTravelRad, 0.03 * dRollWeight, 'AbsTol', 1e-12);
        end

        function testTrapezoidStopsAtEachEpoch(testCase)
            % With a = 0.01 rad/s^2, 0.0075 rad about X in 2 s is below a*T^2/4 = 0.01 rad: the slew
            % ends at rest at the epoch after 0.0075 rad of travel.
            strTracker = SimulateStarTrackerAttitude(struct(), charProfile='AA_STR_PSP_ST1_ROLL', ...
                                                     ui32Seed=uint32(1), dMaxSlewRateRadPerSec=1, ...
                                                     dMaxSlewAccelRadPerSec2=0.01, bAddPointingJitter=false);
            strTracker = SimulateStarTrackerAttitude(strTracker, eye(3), 0);
            strTracker = SimulateStarTrackerAttitude(strTracker, RotationVectorToDCM([0.0075; 0; 0]), 2);
            testCase.verifyEqual(strTracker.charLastMotionSource, 'TRAPEZOID');
            testCase.verifyFalse(strTracker.bLastSlewSaturated);
            testCase.verifyEqual(strTracker.dLastOmegaST_RadPerSec, zeros(3, 1));
            testCase.verifyEqual(strTracker.dLastFieldTravelRad, 0.0075, 'AbsTol', 1e-12);

            % 0.05 rad more in 2 s exceeds that limit. The minimum-time slew ramps for sqrt(5) s, so at the
            % epoch it still accelerates at 2 s * 0.01 rad/s^2 = 0.02 rad/s after 0.02 rad of travel.
            strTracker = SimulateStarTrackerAttitude(strTracker, RotationVectorToDCM([0.0575; 0; 0]), 4);
            testCase.verifyTrue(strTracker.bLastSlewSaturated);
            testCase.verifyEqual(strTracker.ui32SaturatedEpochCount, uint32(1));
            testCase.verifyEqual(strTracker.dLastOmegaST_RadPerSec, [0.02; 0; 0], 'AbsTol', 1e-12);
            testCase.verifyEqual(strTracker.dLastFieldTravelRad, 0.02, 'AbsTol', 1e-12);
        end

        function testJitterRateMatchesMilaniSigma(testCase)
            % With Te = 2 ln 2 s and tau = 2 s, 1 - exp(-Te/tau) = 1/2, so the Gauss-Markov increment
            % over Te has the 46 arcsec sigma and the rate sigma is 46 arcsec / Te on each axis. The
            % sample std of 3 x 2000 draws has a relative 1-sigma bound of about 1/sqrt(2*6000).
            dExposureSec = 2 * log(2);
            strTracker = SimulateStarTrackerAttitude(struct(), charProfile='AA_STR_PSP_ST1_ROLL', ...
                                                     ui32Seed=uint32(8), dExposureSec=dExposureSec);
            dRates = zeros(3, 2000);
            strTracker = SimulateStarTrackerAttitude(strTracker, eye(3), 0);
            for idEpoch = 1:2000
                strTracker = SimulateStarTrackerAttitude(strTracker, eye(3), 100 * idEpoch);
                dRates(:, idEpoch) = strTracker.dLastOmegaST_RadPerSec;
            end
            dExpectedRadPerSec = 46 * pi / 648000 / dExposureSec;
            testCase.verifyEqual(std(dRates(:), 1), dExpectedRadPerSec, 'RelTol', 5 / sqrt(2 * 6000));
            testCase.verifyEqual(mean(dRates, 2), zeros(3, 1), 'AbsTol', 5 * dExpectedRadPerSec / sqrt(2000));
            testCase.verifyEqual(strTracker.dLastJitterRateRadPerSec, strTracker.dLastOmegaST_RadPerSec);
        end

        function testSplineFollowsConstantAcceleration(testCase)
            % theta = 0.5*1e-3*t^2 about X, sampled every 1 s to 6 s: the true rate at 6 s is
            % 6e-3 rad/s. The slerp returns the mean rate over the last second, 5.5e-3 rad/s, which
            % lags by a*dt/2 = 5e-4 rad/s.
            dOmegaBySource = zeros(3, 2);
            cellSources = {'MRP_BSPLINE', 'SLERP'};
            for idSource = 1:2
                strTracker = SimulateStarTrackerAttitude(struct(), charProfile='AA_STR_PSP_ST1_ROLL', ...
                                                         ui32Seed=uint32(1), charMotionSource=cellSources{idSource});
                for dEpochSec = 0:6
                    strTracker = SimulateStarTrackerAttitude(strTracker, ...
                        RotationVectorToDCM([0.5e-3*dEpochSec^2; 0; 0]), dEpochSec);
                end
                testCase.verifyEqual(strTracker.charLastMotionSource, cellSources{idSource});
                dOmegaBySource(:, idSource) = strTracker.dLastOmegaST_RadPerSec;
            end
            testCase.verifyEqual(dOmegaBySource(:, 1), [6e-3; 0; 0], 'AbsTol', 1e-7);
            testCase.verifyEqual(dOmegaBySource(:, 2), [5.5e-3; 0; 0], 'AbsTol', 1e-12);
        end

        function testTimeLawForgetsAfterLongDwell(testCase)
            % At the first epoch the HFSE roll is the initial latent draw times 5.06 arcsec. After
            % 1e5 s, about 620 time constants of 161 s, it is the new step draw times 5.06 arcsec.
            ui32Seed = uint32(3);
            [strInitial, strDraws] = MakeStarTrackerDrivers(ui32Seed, uint32(1), uint64([1; 2]));
            dSigmaHRad = 5.06 * pi / 648000;
            dSigmaTRad = 7.43 * pi / 648000;
            strTracker = SimulateStarTrackerAttitude(struct(), charProfile='AA_STR_PSP_ST1_ROLL', ...
                                                     ui32Seed=ui32Seed);

            strTracker = SimulateStarTrackerAttitude(strTracker, eye(3), 0);
            testCase.verifyEqual(strTracker.strLastTruth.dHighRad(3), dSigmaHRad * strInitial.dHUnit(3), ...
                'RelTol', 1e-14);
            testCase.verifyEqual(strTracker.strLastTruth.dWhiteRad(3), dSigmaTRad * strDraws(1).dWhiteUnit(3), ...
                'RelTol', 1e-14);

            strTracker = SimulateStarTrackerAttitude(strTracker, eye(3), 1e5);
            testCase.verifyEqual(strTracker.strLastTruth.dHighRad(3), dSigmaHRad * strDraws(2).dHUnit(3), ...
                'RelTol', 1e-14);
        end

        function testWhiteProfileAppliesIsotropicSigma(testCase)
            % WHITE perturbs the truth by sigma times the white draw, with a sigma^2 identity covariance.
            ui32Seed = uint32(11);
            [~, strDraws] = MakeStarTrackerDrivers(ui32Seed, uint32(1), uint64(1));
            strTracker = SimulateStarTrackerAttitude(struct(), charProfile='WHITE', ui32Seed=ui32Seed, ...
                                                     dWhiteSigmaRad=1e-4);
            strTracker = SimulateStarTrackerAttitude(strTracker, eye(3), 5);
            testCase.verifyEqual(strTracker.strLastTruth.dTotalRad, 1e-4 * strDraws(1).dWhiteUnit, ...
                'AbsTol', 1e-15);
            testCase.verifyEqual(strTracker.strLastPacket.dCovST_Rad2, 1e-8 * eye(3), 'AbsTol', 1e-22);
        end

        function testRepeatedEpochReturnsPreviousMeasurement(testCase)
            % A repeated epoch takes no exposure; an earlier epoch is an error.
            strTracker = SimulateStarTrackerAttitude(struct(), charProfile='AA_STR_PSP_ST1_ROLL', ...
                                                     ui32Seed=uint32(2));
            [strTracker, dFirstMeas] = SimulateStarTrackerAttitude(strTracker, eye(3), 20);
            [strRepeat, dRepeatMeas] = SimulateStarTrackerAttitude(strTracker, eye(3), 20);
            testCase.verifyEqual(dRepeatMeas, dFirstMeas);
            testCase.verifyEqual(strRepeat.strState.ui64AttemptId, uint64(1));
            testCase.verifyError(@() SimulateStarTrackerAttitude(strTracker, eye(3), 19), ...
                'SimulateStarTrackerAttitude:EpochOrder');
        end

        function testNameAndMemberSelectTheSameProfile(testCase)
            % The error about X is zero in the roll profile and 6 arcsec (3-sigma) in the full one.
            dSigmaX_arcsec = struct('AA_STR_PSP_ST1_ROLL', 0, 'AA_STR_PSP_FULL', 2);
            for charName = ["AA_STR_PSP_ST1_ROLL", "AA_STR_PSP_FULL"]
                strFromName = SimulateStarTrackerAttitude(struct(), charProfile=charName, ui32Seed=uint32(3));
                strFromMember = SimulateStarTrackerAttitude(struct(), ...
                    charProfile=EnumStarTrackerProfile.(charName), ui32Seed=uint32(3));
                testCase.verifyEqual(strFromName, strFromMember);
                testCase.verifyEqual(strFromMember.strModel.dSigmaT_Rad(1, 1) * 648000 / pi, ...
                    dSigmaX_arcsec.(charName), 'AbsTol', 1e-12);
            end
        end

        function testRejectsOtherProfiles(testCase)
            % These profiles need angles or a calibration that the function does not take.
            for charName = ["HYDRA_SPOT6_SPECTRAL", "HYDRA_SPOT6_FUSED", "HYDRA_BASELINE_EOL", "CUSTOM"]
                testCase.verifyError(@() SimulateStarTrackerAttitude(struct(), charProfile=charName, ...
                    ui32Seed=uint32(1)), 'SimulateStarTrackerAttitude:Profile');
            end
            testCase.verifyError(@() SimulateStarTrackerAttitude(struct(), charProfile='AA_STR', ...
                ui32Seed=uint32(1)), 'MATLAB:validation:UnableToConvert');
        end

        function testRejectsIncompleteSettings(testCase)
            % The seed is required, WHITE needs its sigma and epoch calls take no settings.
            testCase.verifyError(@() SimulateStarTrackerAttitude(struct(), charProfile='WHITE'), ...
                'SimulateStarTrackerAttitude:MissingSettings');
            testCase.verifyError(@() SimulateStarTrackerAttitude(struct(), charProfile='WHITE', ...
                ui32Seed=uint32(1)), 'SimulateStarTrackerAttitude:WhiteSigma');
            strTracker = SimulateStarTrackerAttitude(struct(), charProfile='AA_STR_PSP_ST1_ROLL', ...
                                                     ui32Seed=uint32(1));
            testCase.verifyError(@() SimulateStarTrackerAttitude(strTracker, eye(3), 1, ui32Seed=uint32(2)), ...
                'SimulateStarTrackerAttitude:EpochInputs');
        end
    end
end
