classdef testCTrajectoryArcAnalyzer < matlab.unittest.TestCase
    %% DESCRIPTION
    % Check the arcs, burns and phase angles that CTrajectoryArcAnalyzer finds in a state history and in an
    % SPK, and the burn times that PlotTrajectoryArcAnalysis marks.
    % The history has a sample every 10 s. The spacecraft goes round the target in steps of 20 deg from the
    % Sun direction. Its velocity steps by [0.3; 0; 0] between 30 and 40 s and by [0; -0.2; 0] between 60
    % and 70 s.
    % -------------------------------------------------------------------------------------------------------------
    %% CHANGELOG
    % 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Check values instead of sizes; cover grouped burns, the
    %                                                 automatic threshold and kernels.
    % -------------------------------------------------------------------------------------------------------------
    %% DEPENDENCIES
    % CTrajectoryArcAnalyzer, PlotTrajectoryArcAnalysis, MICE for the kernel case.
    % -------------------------------------------------------------------------------------------------------------

    properties (Constant)
        dTimestamps = 0:10:90
        dPos_W = 5 * [cosd(0:20:180); sind(0:20:180); zeros(1, 10)]
        dSunPosition_W = repmat([1e8; 0; 0], 1, 10)
    end

    methods (Test)
        function velocityJumpsSplitTheHistory(self)
            objAnalyzer = CTrajectoryArcAnalyzer('dGroupingGap_s', 15);
            strAnalysis = objAnalyzer.analyzeStateHistory(self.dTimestamps, self.dPos_W, Velocity_(), ...
                'dSunPosition_W', self.dSunPosition_W, 'dVelocityJumpThreshold', 0.05);

            % A burn is dated at the middle of its sample interval
            self.verifyEqual(strAnalysis.dManeuverTimes, [35; 65]);
            self.verifyEqual(strAnalysis.dManeuverDeltaV_W, [0.3, 0; 0, -0.2; 0, 0], 'AbsTol', 1e-15);
            self.verifyEqual(strAnalysis.dPhaseIntervals, [0, 35; 35, 65; 65, 90]);
            self.verifyEqual(strAnalysis.dPhaseAngleDeg, 0:20:180, 'AbsTol', 1e-6);
            self.verifyEqual(strAnalysis.dRange, repmat(5, 1, 10), 'AbsTol', 1e-14);
        end

        function closeJumpsAreOneBurn(self)
            % With a grouping gap of 40 s, both jumps are one burn. The larger one gives its time and size.
            objAnalyzer = CTrajectoryArcAnalyzer('dGroupingGap_s', 40);
            strAnalysis = objAnalyzer.analyzeStateHistory(self.dTimestamps, self.dPos_W, Velocity_(), ...
                'dVelocityJumpThreshold', 0.05);
            self.verifyEqual(strAnalysis.dManeuverTimes, 35);
            self.verifyEqual(strAnalysis.dManeuverDeltaV_W, [0.3; 0; 0], 'AbsTol', 1e-15);
        end

        function automaticThresholdSeparatesBurnFromDrift(self)
            % In 5000 samples with 1e-6 steps, only the step of 0.01 is a burn. A step of 5e-5 is below 100 times
            % the median step.
            objAnalyzer = CTrajectoryArcAnalyzer('dGroupingGap_s', 15, 'dMinVelocityJumpThreshold', 1e-6, ...
                'dMedianThresholdScale', 100, 'dQuantileThresholdScale', 10, 'dQuantilePercentile', 99.9);
            dTimes = 0:4999;
            dDrift = [1e-6 * dTimes + 5e-5 * (dTimes >= 3000); zeros(2, 5000)];
            dBurn = [zeros(1, 5000); 0.01 * (dTimes >= 1000); zeros(1, 5000)];

            strAnalysis = objAnalyzer.analyzeStateHistory(dTimes, ones(3, 5000), dDrift + dBurn);
            self.verifyEqual(strAnalysis.dManeuverTimes, 999.5);
            strAnalysis = objAnalyzer.analyzeStateHistory(dTimes, ones(3, 5000), dDrift);
            self.verifyEmpty(strAnalysis.dManeuverTimes);
            self.verifyEqual(strAnalysis.dPhaseIntervals, [0, 4999]);
        end

        function manualPhasesReplaceDetection(self)
            % The delta-v at a phase start is the step from the sample before it. An empty name gets a number.
            objAnalyzer = CTrajectoryArcAnalyzer('dGroupingGap_s', 15);
            strPhaseTable = struct('charName', {'Warmup', '', 'Departure'}, ...
                'dStartTime', {0, 40, 70}, 'dEndTime', {40, 70, 90});
            strAnalysis = objAnalyzer.analyzeStateHistory(self.dTimestamps, self.dPos_W, Velocity_(), ...
                'bUseManualPhases', true, 'strPhaseTable', strPhaseTable);
            self.verifyEqual(string({strAnalysis.strPhases.charName}), ["Warmup", "Phase 1", "Departure"]);
            self.verifyEqual(strAnalysis.dManeuverTimes, [40; 70]);
            self.verifyEqual(strAnalysis.dManeuverDeltaV_W, [0.3, 0; 0, -0.2; 0, 0], 'AbsTol', 1e-15);

            % Overlapping, reversed and too long phases fail
            cellCases = {{0, 40}, {50, 90}, "must not overlap"; ...
                         {0, 50}, {50, 40}, "dEndTime > dStartTime"; ...
                         {0, 50}, {50, 95}, "inside the analyzed time span"};
            for dIndex = 1:height(cellCases)
                strPhaseTable = struct('dStartTime', cellCases{dIndex, 1}, 'dEndTime', cellCases{dIndex, 2});
                try
                    objAnalyzer.analyzeStateHistory(self.dTimestamps, self.dPos_W, Velocity_(), ...
                        'bUseManualPhases', true, 'strPhaseTable', strPhaseTable);
                    self.verifyFail("No error: " + cellCases{dIndex, 3});
                catch objError
                    self.verifySubstring(objError.message, cellCases{dIndex, 3});
                end
            end
        end

        function kernelTrajectory(self)
            % Two arcs of constant velocity about the Earth meet at 1000 s with a step of 2 m/s along +Y.
            self.assumeNotEmpty(which('cspice_spkw09'), 'Needs the MICE toolbox on the path.');
            objFixture = self.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
            charKernel = fullfile(objFixture.Folder, 'two_arcs.bsp');
            i32Handle = cspice_spkopn(charKernel, 'test', int32(0));
            cspice_spkw09(i32Handle, int32(-100001), int32(399), 'J2000', 0, 1000, 'arc 1', int32(1), ...
                [7000, 7001; 0, 0; 0, 0; 1e-3, 1e-3; 0, 0; 0, 0], [0; 1000]);
            cspice_spkw09(i32Handle, int32(-100001), int32(399), 'J2000', 1000, 2000, 'arc 2', int32(1), ...
                [7001, 7002; 0, 2; 0, 0; 1e-3, 1e-3; 2e-3, 2e-3; 0, 0], [1000; 2000]);
            cspice_spkw09(i32Handle, int32(399), int32(10), 'J2000', 0, 2000, 'earth', int32(1), ...
                [0, 0; -1.5e8, -1.5e8; zeros(4, 2)], [0; 2000]);
            cspice_spkcls(i32Handle);
            self.addTeardown(@cspice_kclear);
            cspice_kclear();
            cspice_furnsh(charKernel);

            objAnalyzer = CTrajectoryArcAnalyzer('dGroupingGap_s', 100);
            strAnalysis = objAnalyzer.analyzeKernelTrajectory(int32(-100001), 'charFrame', "J2000", ...
                'varObserver', "EARTH", 'charCorrection', "NONE", 'charCoverageKernelPath', charKernel, ...
                'dSamplingStep_s', 600, 'dDetectionStep_s', 60, 'dVelocityJumpThreshold', 1e-3);

            % The detection samples at 960 and 1020 s enclose the step. The Sun is along +Y.
            self.verifyEqual(strAnalysis.dTimestamps, [0, 600, 1200, 1800, 2000]);
            self.verifyEqual(strAnalysis.dManeuverTimes, 990, 'AbsTol', 1e-9);
            self.verifyEqual(strAnalysis.dManeuverDeltaV_W, [0; 2e-3; 0], 'AbsTol', 1e-15);
            self.verifyEqual(strAnalysis.dPos_W(:, 5), [7002; 2; 0], 'AbsTol', 1e-9);
            self.verifyEqual(strAnalysis.dPhaseAngleDeg(1), 90, 'AbsTol', 1e-6);

            % The common end of two given coverage intervals is sampled once
            strAnalysis = objAnalyzer.analyzeKernelTrajectory(int32(-100001), 'charFrame', "J2000", ...
                'varObserver', "EARTH", 'charCorrection', "NONE", 'dSamplingStep_s', 600, 'dDetectionStep_s', 60, ...
                'dCoverageIntervals', [0, 1000; 1000, 2000], 'dVelocityJumpThreshold', 1e-3);
            self.verifyEqual(strAnalysis.dTimestamps, [0, 600, 1000, 1600, 2000]);
        end

        function plotMarksBurnTimes(self)
            % The timeline has a line at each burn, in days. Without the Sun there is no phase angle figure.
            objAnalyzer = CTrajectoryArcAnalyzer('dGroupingGap_s', 15);
            strAnalysis = objAnalyzer.analyzeStateHistory(self.dTimestamps, self.dPos_W, Velocity_(), ...
                'dSunPosition_W', self.dSunPosition_W, 'dVelocityJumpThreshold', 0.05);
            strPlots = PlotTrajectoryArcAnalysis(strAnalysis, 'bShowFigures', false);
            self.addTeardown(@close, [strPlots.objSegmentFig, strPlots.objTimelineFig, strPlots.objPhaseTrajectoryFig]);
            objLines = findall(strPlots.objTimelineFig, 'Type', 'constantline');
            self.verifyEqual(unique([objLines.Value]), [35, 65] / 86400, 'RelTol', 1e-12);

            strAnalysis.dPhaseAngleDeg = zeros(0, 10);
            strPlots = PlotTrajectoryArcAnalysis(strAnalysis, 'bShowFigures', false);
            self.addTeardown(@close, [strPlots.objSegmentFig, strPlots.objTimelineFig]);
            self.verifyEmpty(strPlots.objPhaseTrajectoryFig);
        end
    end
end

function dVel_W = Velocity_()
% Velocity steps of [0.3; 0; 0] and [0; -0.2; 0] on a constant velocity.
dVel_W = [0.1 + 0.3 * [0, 0, 0, 0, 1, 1, 1, 1, 1, 1]; ...
          0.2 - 0.2 * [0, 0, 0, 0, 0, 0, 0, 1, 1, 1]; ...
          zeros(1, 10)];
end
