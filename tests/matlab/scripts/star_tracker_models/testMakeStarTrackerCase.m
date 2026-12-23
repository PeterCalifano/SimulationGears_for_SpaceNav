classdef testMakeStarTrackerCase < matlab.unittest.TestCase
    %% DESCRIPTION
    % Check the values that MakeStarTrackerCase adds to each star tracker profile.
    %% CHANGELOG
    % 23-12-2026  Pietro Califano, Claude (Opus 5.6)  Check every profile.

    methods (Test)
        function everyProfileGetsItsMissingValues(self)
            % HYDRA gets the angular law (1) and its two angles, AA-STR keeps its time constants (law 2)
            % and WHITE gets one sigma. All but WHITE get the alignment residual. CUSTOM stays unresolved.
            cellCases = { ...
                'HYDRA_SPOT6_SPECTRAL', 1, [2; 30], [1; 2; 3], 'Boresight roll'; ...
                'HYDRA_SPOT6_FUSED',    1, [2; 30], [1; 2; 3], 'Satellite Z'; ...
                'HYDRA_BASELINE_EOL',   1, [2; 30], [1; 2; 3], 'Boresight roll'; ...
                'AA_STR_PSP_ST1_ROLL',  2, [0; 0],  [1; 2; 3], 'Boresight roll'; ...
                'AA_STR_PSP_FULL',      2, [0; 0],  [1; 2; 3], 'Boresight roll'; ...
                'WHITE',                0, [0; 0],  [0; 0; 0], 'Boresight roll'; ...
                'CUSTOM',             255, [0; 0],  [1; 2; 3], 'Boresight roll'};
            self.assertEqual(sort(string(cellCases(:, 1))), sort(string(enumeration('EnumStarTrackerProfile'))));

            cellLabels = cell(height(cellCases), 1);
            for dCase = 1:height(cellCases)
                [objTracker, cellLabels{dCase}, cellAxisNames] = MakeStarTrackerCase(cellCases{dCase, 1}, ...
                    dDecorrAngleHL_mrad=[2; 30], dAlignBound_arcsec=[1; 2; 3], dWhiteSigma_arcsec=4);
                self.verifyEqual(string(objTracker.enumProfile), string(cellCases{dCase, 1}));
                self.verifyEqual(double(objTracker.ui8CorrLaw), cellCases{dCase, 2}, cellCases{dCase, 1});
                self.verifyEqual(objTracker.dDecorrAngleHL_Rad * 1e3, cellCases{dCase, 3}, 'AbsTol', 1e-12);
                self.verifyEqual(objTracker.dAlignBoundRad * 648000 / pi, cellCases{dCase, 4}, 'AbsTol', 1e-12);
                self.verifyEqual(cellAxisNames{3}, cellCases{dCase, 5});
                if strcmp(cellCases{dCase, 1}, 'CUSTOM')
                    self.verifyError(@() objTracker.resolve(), 'SStarTrackerModel:CorrelationLaw');
                else
                    strModel = objTracker.resolve();
                    self.verifyEqual(strModel.bWhiteControl, strcmp(cellCases{dCase, 1}, 'WHITE'));
                end
            end
            self.verifyNumElements(unique(cellLabels), height(cellCases));

            % WHITE has the given sigma on every axis.
            strWhite = MakeStarTrackerCase(EnumStarTrackerProfile.WHITE, dWhiteSigma_arcsec=4).resolve();
            self.verifyEqual(strWhite.dSigmaT_Rad * 648000 / pi, [4; 4; 4], 'AbsTol', 1e-12);
        end
    end
end
