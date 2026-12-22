classdef testComputeStarTrackerMeanSigma < matlab.unittest.TestCase
    %% DESCRIPTION
    % Check the averaging law of the star tracker errors against sums done by hand and against limits.
    %% CHANGELOG
    % 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Add the averaging law checks.

    methods (Test)
        function fewSamples(self)
            % 1 s steps at ln(2) mrad/s halve the correlation of a 1 mrad field error per step, and reduce
            % that of a 2 mrad error by sqrt(1/2). The mean of two samples has the variance (1 + rho)/2;
            % that of three has (3 + 2*(2*rho + rho^2))/9, which is 5.5/9 for rho = 1/2.
            dSigma_arcsec = ComputeStarTrackerMeanSigma(AngleLawModel_(), [1, 2, 3], 1, 1e-3 * log(2));
            self.verifyEqual(dSigma_arcsec(1, :, 1).^2, 4 ./ [1, 2, 3], 'RelTol', 1e-12);
            self.verifyEqual(dSigma_arcsec(2, :, 1).^2, 9 * [1, 0.75, 5.5 / 9], 'RelTol', 1e-12);
            self.verifyEqual(dSigma_arcsec(3, 2, 1)^2, 36 * 0.853553390593274, 'RelTol', 1e-12);
            % One sample on X has 2, 3 and 6 arcsec, together 7 arcsec. Roll has twice that.
            self.verifyEqual(squeeze(dSigma_arcsec(4, 1, :)), [7; 7; 14], 'RelTol', 1e-12);
        end

        function frozenField(self)
            % In a hold only the white noise averages: 2 arcsec over 100 samples leave 0.2 arcsec.
            [dSigma_arcsec, dCorrTime_s] = ComputeStarTrackerMeanSigma(AngleLawModel_(), 100, 0.1, 0);
            self.verifyEqual(dSigma_arcsec(1:3, 1, 1), [0.2; 3; 6], 'RelTol', 1e-12);
            self.verifyEqual(dCorrTime_s, [Inf; Inf]);
        end

        function longAverage(self)
            % At 1 mrad/s the correlation times are 1 s and 2 s. An average over 10000 s then holds
            % 5000 and 2500 independent samples (T/(2*tau)).
            [dSigma_arcsec, dCorrTime_s] = ComputeStarTrackerMeanSigma(AngleLawModel_(), 1e6, 0.01, 1e-3);
            self.verifyEqual(dCorrTime_s, [1; 2], 'RelTol', 1e-12);
            self.verifyEqual(dSigma_arcsec(2:3, 1, 1).^2, [9 / 5000; 36 / 2500], 'RelTol', 1e-3);
        end

        function errorFallsWithTheRate(self)
            % The switch to the expansion for a nearly frozen field must not show as a step.
            dSigma_arcsec = ComputeStarTrackerMeanSigma(AngleLawModel_(), 1000, 0.1, logspace(-11, -5, 500));
            self.verifyLessThan(diff(dSigma_arcsec(2:3, :, 1), 1, 2), 0);
        end

        function timeLawIgnoresTheRate(self)
            % The published roll fits have 161 s in a slow drift and 27.5 s in calibration slews.
            strModel = SStarTrackerModel('AA_STR_PSP_FULL', 1, 1, zeros(3, 1)).resolve();
            [~, dCorrTime_s] = ComputeStarTrackerMeanSigma(strModel, 10, 0.1, [0, 1e-2], uint32([1, 2]));
            self.verifyEqual(dCorrTime_s(1, :), [161, 27.5], 'RelTol', 1e-12);
        end
    end
end

function strModel = AngleLawModel_()
% Build a tracker with 2, 3 and 6 arcsec on X and Y, twice that on roll, and 1 and 2 mrad angles.
objTracker = SStarTrackerModel('CUSTOM', 1, 1, zeros(3, 1));
dAxisScale_rad = [1; 1; 2] * pi / 648000;
objTracker.dSigmaT_Rad = 2 * dAxisScale_rad;
objTracker.dSigmaH_Rad = 3 * dAxisScale_rad;
objTracker.dSigmaL_Rad = 6 * dAxisScale_rad;
objTracker.ui8CorrLaw = uint8(1);
objTracker.dDecorrAngleHL_Rad = [1; 2] * 1e-3;
strModel = objTracker.resolve();
end
