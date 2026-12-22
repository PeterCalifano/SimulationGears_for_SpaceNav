classdef testBuildTimegridFromWindows < matlab.unittest.TestCase
    %% DESCRIPTION
    % Check BuildTimegridFromWindows on a small window file written by the test. The file has three
    % windows: 100 to 130 s (label 1), 200 to 210 s (label 2) and 300 to 360 s (label 1).
    % -------------------------------------------------------------------------------------------------------------
    %% CHANGELOG
    % 22-12-2026  Pietro Califano, Claude (Opus 5.6)  First implementation.
    % -------------------------------------------------------------------------------------------------------------
    %% DEPENDENCIES
    % BuildTimegridFromWindows.
    % -------------------------------------------------------------------------------------------------------------

    properties
        charFile (1,:) char
    end

    methods (TestClassSetup)
        function writeWindows(self)
            objFixture = self.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
            self.charFile = fullfile(objFixture.Folder, 'windows.json');
            strWindows = struct('t_start', {100, 200, 300}, 't_end', {130, 210, 360}, 'lbl', {1, 2, 1});
            writelines(jsonencode(strWindows), self.charFile);
        end
    end

    methods (Test)
        function gridCoversWindowsAndMarksLongOnes(self)
            % One step before the first window and two after the last. The 10 s window is too short.
            [dGrid, bInside] = BuildTimegridFromWindows(self.charFile, 10, ...
                ui32NumStepsBefore=1, ui32NumStepsAfter=2, dMinWindowDuration=20);
            self.verifyEqual(dGrid, 90:10:380);
            self.verifyEqual(dGrid(bInside), [100:10:130, 300:10:360]);
        end

        function labelSelectsWindows(self)
            [dGrid, bInside] = BuildTimegridFromWindows(self.charFile, 5, ...
                dMinWindowDuration=5, i32TargetLabelID=int32(2));
            self.verifyEqual(dGrid(bInside), [200, 205, 210]);
        end

        function windowCountAndDurationLimitTheGrid(self)
            dGrid = BuildTimegridFromWindows(self.charFile, 10, ui32NumStepsBefore=0, ...
                ui32NumStepsAfter=0, ui32MaxNumWindows=1);
            self.verifyEqual(dGrid, 100:10:130);
            dGrid = BuildTimegridFromWindows(self.charFile, 10, ui32NumStepsBefore=0, dMaxDuration=50);
            self.verifyEqual(dGrid, 100:10:150);
        end

        function inputGridIsKept(self)
            [dGrid, bInside] = BuildTimegridFromWindows(self.charFile, 10, dInputTimeGrid=[95, 115, 305, 400]);
            self.verifyEqual(dGrid, [95, 115, 305, 400]);
            self.verifyEqual(bInside, [false, true, true, false]);
        end
    end
end
