function tablePhases = RunStarTrackerModelDiagnostics(objTracker, kwargs)
%% SIGNATURE
% tablePhases = RunStarTrackerModelDiagnostics()
% tablePhases = RunStarTrackerModelDiagnostics(objTracker, charOutputFolder='figures', bVisible=false)
% -------------------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Manual analysis of a star tracker error model along a representative motion. Four figures:
% 1. error_and_declared_sigma: error of each measurement and its declared 3-sigma in one run. The shaded
%    intervals are the slews of the motion plan. The first panel has the rate at which the stars cross the
%    field of view.
% 2. averaging_by_error_part: 1-sigma of the mean of consecutive measurements against the averaging time, in a
%    hold and at the scan rate, or in the first and last regime of the time law. 1/sqrt(N) is the total error
%    if it were white. "Fixed" is the alignment residual, which no average reduces.
% 3. filter_with_white_noise_model: error of an attitude filter that takes the declared covariance as white
%    measurement noise. The estimated 3-sigma is its own covariance, the true 3-sigma includes the correlation
%    of the field errors.
% 4. tracker_comparison: total of figure 2 for the published trackers at the scan rate. AA-STR uses the time
%    constant of its slews and has no published field error on X, so its X line is a lower bound. The fused
%    HYDRA refers to the satellite X and Z axes. Fixed errors are left out.
% The random error is white noise plus two field errors, HFSE and LFSE (high and low spatial frequency), which
% depend on where the stars fall in the field of view. With the angle law they change only while the stars
% move, so they stay constant in a hold. Lines are analytic laws; circles are simulations with StarTrackerStep.
% No profile has a published decorrelation angle, alignment residual or gyro noise: these values are assumed.
% The console print lists them. Host only.
% -------------------------------------------------------------------------------------------------------------
%% INPUT
% objTracker                       SStarTrackerModel settings (default: HYDRA, one head). Complete a published
%                                  profile with MakeStarTrackerCase, or pass a CUSTOM model.
% kwargs.dRate_Hz                  Measurement rate (default 10) [Hz].
% kwargs.dMotionPlan               [Px5] rows of the motion: rotation axis XYZ in tracker axes, angle [deg],
%                                  duration [s]. Angle zero is a hold. Default: 40 minutes with a 30 deg
%                                  slew, a slow scan and a 60 deg roll, separated by holds.
% kwargs.dSlewAccel_degPerSec2     Acceleration of the slew ramps (default 0.02) [deg/s^2].
% kwargs.dManoeuvreRate_degPerSec  Peak rate from which a slew uses the last regime of the time law
%                                  (default 0.1) [deg/s].
% kwargs.dScanRate_degPerSec       Field rate of figures 2 and 4 (default 0.06, low Earth orbit) [deg/s].
% kwargs.dGyroArw_degPerSqrtHour   Assumed gyro angular random walk (default 0.001) [deg/sqrt(h)].
% kwargs.dNumRuns                  Independent runs for the points of figure 2 (default 300).
% kwargs.dAxis                     Axis of figures 2 and 3, 1 to 3. Zero (default) takes the first axis with a
%                                  field error.
% kwargs.ui32Seed                  Seed of the random streams (default 1).
% kwargs.charOutputFolder          Folder of the PNG files. Empty (default) saves nothing.
% kwargs.bVisible                  Show the figures (default true).
% -------------------------------------------------------------------------------------------------------------
%% OUTPUT
% tablePhases   One row per motion phase, for the axis of figure 3: declared 1-sigma and RMS of the
%               measurement error, then reported and real 1-sigma of the filter at mid-phase [arcsec].
% -------------------------------------------------------------------------------------------------------------
%% REFERENCES
% Gelb A. (ed.), Applied Optimal Estimation, MIT Press, 1974, Ch. 7. SStarTrackerModel cites the tracker data.
% -------------------------------------------------------------------------------------------------------------
%% CHANGELOG
% 13-12-2026  Pietro Califano, Claude Opus 5.5  Add the star tracker model diagnostics.
% 13-12-2026  Pietro Califano, Claude Opus 5.5  Use the roll field travel of each model and move the
%                                               figure notes to the console.
% 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Reduce to four figures, take any tracker, add the
%                                               filter analysis.
% -------------------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% MakeStarTrackerCase, RunStarTrackerStepLoop, ComputeStarTrackerMeanSigma, EvalSimulatedAttitudeMotion,
% RotationVectorToDCM.
% -------------------------------------------------------------------------------------------------------------
arguments (Input)
    objTracker (1,1) SStarTrackerModel = MakeStarTrackerCase('HYDRA_SPOT6_SPECTRAL')
    kwargs.dRate_Hz (1,1) double {mustBePositive} = 10
    kwargs.dMotionPlan (:,5) double = [0, 0, 0,  0, 300; ...
                                       1, 0, 0, 30, 120; ...
                                       0, 0, 0,  0, 300; ...
                                       1, 0, 0, 54, 900; ...
                                       0, 0, 0,  0, 300; ...
                                       0, 0, 1, 60, 120; ...
                                       0, 0, 0,  0, 360]
    kwargs.dSlewAccel_degPerSec2 (1,1) double {mustBePositive} = 0.02
    kwargs.dManoeuvreRate_degPerSec (1,1) double {mustBePositive} = 0.1
    kwargs.dScanRate_degPerSec (1,1) double {mustBePositive} = 0.06
    kwargs.dGyroArw_degPerSqrtHour (1,1) double {mustBePositive} = 0.001
    kwargs.dNumRuns (1,1) double {mustBeInteger, mustBePositive} = 300
    kwargs.dAxis (1,1) double {mustBeMember(kwargs.dAxis, 0:3)} = 0
    kwargs.ui32Seed (1,1) uint32 = uint32(1)
    kwargs.charOutputFolder (1,:) char = ''
    kwargs.bVisible (1,1) logical = true
end

arguments (Output)
    tablePhases table
end

%% Function code
strModel = objTracker.resolve();
dAxis = kwargs.dAxis;
if dAxis == 0
    [~, dAxis] = max(any([strModel.dSigmaH_Rad, strModel.dSigmaL_Rad] > 0, 2));
end
[~, charTracker, cellAxisNames] = MakeStarTrackerCase(objTracker.enumProfile);
charAxis = cellAxisNames{dAxis};

% Simulate one run of the motion and the filter that uses its measurements.
dStep_s = 1 / kwargs.dRate_Hz;
strMotion = BuildMotion_(strModel, kwargs);
strErrors = RunStarTrackerStepLoop(strModel, dStep_s, strMotion.dOmegaST_radPerSec, ...
    dFieldTravel_rad=strMotion.dFieldTravel_rad, ui32Regime=strMotion.ui32Regime, ui32Seed=kwargs.ui32Seed);
strFilter = AnalyzeWhiteNoiseFilter_(strModel, dStep_s, strMotion, strErrors, kwargs);

% Summarize the axis per phase, with the filter at the middle of the phase.
dMidEpoch = round(accumarray(strMotion.dPhase.', 1:numel(strMotion.dPhase), [], @mean));
charPhase = strMotion.cellPhase.';
dDeclared_arcsec = strErrors.dSigma_arcsec(dAxis, dMidEpoch).';
dRms_arcsec = accumarray(strMotion.dPhase.', strErrors.dParts_arcsec(4, :, dAxis), [], @rms);
dFilterReported_arcsec = strFilter.dReported_arcsec(dAxis, dMidEpoch).';
dFilterReal_arcsec = strFilter.dReal_arcsec(dAxis, dMidEpoch).';
dRealToReported = dFilterReal_arcsec ./ dFilterReported_arcsec;
tablePhases = table(charPhase, dDeclared_arcsec, dRms_arcsec, dFilterReported_arcsec, dFilterReal_arcsec, ...
    dRealToReported);
fprintf('%s, %s\n', charTracker, charAxis);
disp(tablePhases);

%% Figure 1: measurement error and declared 3-sigma
dTime_min = (0:numel(strMotion.dPhase) - 1) * dStep_s / 60;
dSlews = find(~strcmp(strMotion.cellPhase, 'Hold'));
dSlewEdges_min = [strMotion.dPhaseEdge_s(dSlews); strMotion.dPhaseEdge_s(dSlews + 1)] / 60;
dRandom_arcsec = permute(strErrors.dParts_arcsec(4, :, :), [3, 2, 1]);
dField_arcsec = permute(sum(strErrors.dParts_arcsec(2:3, :, :), 1), [3, 2, 1]);
dBound_arcsec = 3 * strErrors.dSigma_arcsec;
dInside = 100 * mean(abs(dRandom_arcsec) <= dBound_arcsec, 2);
dPlotAxes = intersect([1, 3], find(dBound_arcsec(:, 1).' > 0));

cellFigure = {'Visible', kwargs.bVisible, 'Units', 'centimeters', 'Position', [2, 2, 24, 14], ...
    'DefaultLineLineWidth', 1};
objFigures = figure(cellFigure{:}, 'Name', 'error_and_declared_sigma', 'Position', [2, 2, 24, 20]);
objLayout = tiledlayout(objFigures, 1 + numel(dPlotAxes), 1);
title(objLayout, [charTracker, ': measurement error']);
objAxes = nexttile(objLayout);
plot(objAxes, dTime_min, rad2deg(strMotion.dFieldTravel_rad) / dStep_s);
ylabel(objAxes, 'Field rate [deg/s]');
for dPlotAxis = dPlotAxes
    objAxes(end + 1) = nexttile(objLayout); %#ok<AGROW>
    objLines = plot(objAxes(end), dTime_min, dRandom_arcsec(dPlotAxis, :), '.', ...
        dTime_min, dField_arcsec(dPlotAxis, :), '-', ...
        dTime_min, [1; -1] * dBound_arcsec(dPlotAxis, :), 'k--');
    set(objLines(1), 'MarkerSize', 4);
    title(objAxes(end), cellAxisNames{dPlotAxis});
    ylabel(objAxes(end), 'Error [arcsec]');
end
xlabel(objAxes(end), 'Time [min]');
for objPlot = objAxes
    objSlews = xregion(objPlot, dSlewEdges_min(1, :), dSlewEdges_min(2, :));
    grid(objPlot, 'on');
    ylim(objPlot, 'padded');
end
objLegend = legend([objLines(1:3); objSlews(1)], {'Measurement', 'HFSE + LFSE', 'Declared 3-sigma', 'Slew'}, ...
    'Orientation', 'horizontal');
objLegend.Layout.Tile = 'south';

%% Figure 2: error of the average per part
% The angle law compares a hold with the slow scan. The time law compares its regimes.
dCaseRate_radPerSec = [0, deg2rad(kwargs.dScanRate_degPerSec)];
ui32CaseRegime = uint32([1, 1]);
cellCases = {'Hold', sprintf('Scan, %g deg/s', kwargs.dScanRate_degPerSec)};
if strModel.ui8CorrLaw == 2
    ui32CaseRegime = uint32([1, size(strModel.dTauHL_Sec, 2)]);
    cellCases = {'First regime', 'Last regime'};
end

% Evaluate the law over 3000 s, and the means of simulated runs over up to 100 s.
dNumSamples = unique(round([10, logspace(log10(dStep_s), log10(3000), 300)] * kwargs.dRate_Hz));
dSimSamples = unique(round(logspace(log10(dStep_s), 2, 7) * kwargs.dRate_Hz));
dTenSec = find(dNumSamples == round(10 * kwargs.dRate_Hz), 1);
dFixed_arcsec = strModel.dAlignBoundRad(dAxis) / sqrt(3) * 648000 / pi;
dExcess = zeros(1, 2);
objFigures(2) = figure(cellFigure{:}, 'Name', 'averaging_by_error_part');
objLayout = tiledlayout(objFigures(2), 1, 2);
title(objLayout, [charTracker, ': error of the average']);
objAxes = gobjects(1, 2);
for dCase = 1:2
    dSigma = ComputeStarTrackerMeanSigma(strModel, dNumSamples, dStep_s, dCaseRate_radPerSec(dCase), ...
        ui32CaseRegime(dCase));
    dSigma = dSigma(:, :, dAxis);
    dWhite_arcsec = dSigma(4, 1) ./ sqrt(dNumSamples);
    dExcess(dCase) = dSigma(4, dTenSec) / dWhite_arcsec(dTenSec);
    dOmegaST_radPerSec = repmat([dCaseRate_radPerSec(dCase); 0; 0], 1, dSimSamples(end));
    strRuns = RunStarTrackerStepLoop(strModel, dStep_s, dOmegaST_radPerSec, ...
        ui32Regime=ui32CaseRegime(dCase), dNumRuns=kwargs.dNumRuns, ui32Seed=kwargs.ui32Seed);
    dMeans_arcsec = cumsum(strRuns.dParts_arcsec(:, :, dAxis, :), 2) ./ (1:dSimSamples(end));

    objAxes(dCase) = nexttile(objLayout);
    objLines = loglog(objAxes(dCase), dNumSamples * dStep_s, ...
        [dSigma; repmat(dFixed_arcsec, size(dNumSamples))], '-', ...
        dNumSamples * dStep_s, dWhite_arcsec, 'k--', ...
        dSimSamples * dStep_s, rms(dMeans_arcsec(:, dSimSamples, :, :), 4), 'ko');
    set(objLines, 'MarkerSize', 4);
    grid(objAxes(dCase), 'on');
    title(objAxes(dCase), cellCases{dCase});
    xlabel(objAxes(dCase), 'Averaging time [s]');
    ylabel(objAxes(dCase), [charAxis, ', 1-sigma [arcsec]']);
end
linkaxes(objAxes);
xlim(objAxes, 'tight');
ylim(objAxes, 'padded');
bPresent = [any(dSigma > 0, 2).', dFixed_arcsec > 0, true, true];
cellNames = {'White noise', 'HFSE', 'LFSE', 'Total', 'Fixed (assumed)', '1/sqrt(N)', 'Simulation'};
objLegend = legend(objLines(bPresent), cellNames(bPresent), 'Orientation', 'horizontal', 'NumColumns', 4);
objLegend.Layout.Tile = 'south';

%% Figure 3: attitude filter that takes the error as white
objFigures(3) = figure(cellFigure{:}, 'Name', 'filter_with_white_noise_model');
objAxes = axes(objFigures(3));
objLines = plot(objAxes, dTime_min, strFilter.dError_arcsec(dAxis, :), '-', ...
    dTime_min, [3; -3] * strFilter.dReported_arcsec(dAxis, :), 'r-', ...
    dTime_min, [3; -3] * strFilter.dReal_arcsec(dAxis, :), 'k--');
objSlews = xregion(objAxes, dSlewEdges_min(1, :), dSlewEdges_min(2, :));
grid(objAxes, 'on');
ylim(objAxes, [-4, 4] * max(dFilterReal_arcsec));
title(objAxes, [charTracker, ': filter attitude error']);
xlabel(objAxes, 'Time [min]');
ylabel(objAxes, [charAxis, ' error [arcsec]']);
legend([objLines([1, 2, 4]); objSlews(1)], {'Error', 'Estimated 3-sigma', 'True 3-sigma', 'Slew'}, ...
    'Location', 'southoutside', 'Orientation', 'horizontal');

%% Figure 4: published trackers against the averaging time
cellProfiles = {'HYDRA_BASELINE_EOL', 'HYDRA_SPOT6_SPECTRAL', 'HYDRA_SPOT6_FUSED', 'AA_STR_PSP_FULL'};
dNumSamples = unique(round(logspace(log10(dStep_s), 3, 200) * kwargs.dRate_Hz));
dTotal_arcsec = zeros(4, numel(dNumSamples), 3);
cellLabels = cell(1, 4);
for dTracker = 1:4
    [objCase, cellLabels{dTracker}, cellAxisNames] = MakeStarTrackerCase(cellProfiles{dTracker});
    strTracker = objCase.resolve();
    dSigma = ComputeStarTrackerMeanSigma(strTracker, dNumSamples, dStep_s, ...
        deg2rad(kwargs.dScanRate_degPerSec), uint32(size(strTracker.dSigmaT_Rad, 2)));
    dTotal_arcsec(dTracker, :, :) = dSigma(4, :, :);
end
objFigures(4) = figure(cellFigure{:}, 'Name', 'tracker_comparison');
objLayout = tiledlayout(objFigures(4), 1, 2);
title(objLayout, 'Published star trackers: error of the average');
for dPlotAxis = [1, 3]
    objAxes = nexttile(objLayout);
    loglog(objAxes, dNumSamples * dStep_s, dTotal_arcsec(:, :, dPlotAxis));
    grid(objAxes, 'on');
    xlim(objAxes, 'tight');
    ylim(objAxes, 'padded');
    title(objAxes, cellAxisNames{dPlotAxis});
    xlabel(objAxes, 'Averaging time [s]');
    ylabel(objAxes, 'Total, 1-sigma [arcsec]');
end
objLegend = legend(objAxes, cellLabels, 'Orientation', 'horizontal');
objLegend.Layout.Tile = 'south';

%% Console print of the conditions, then export
if strModel.ui8CorrLaw == 1
    fprintf('Assumed decorrelation angles: %g mrad (HFSE), %g mrad (LFSE)\n', ...
        1e3 * strModel.dDecorrAngleHL_Rad);
elseif strModel.ui8CorrLaw == 2
    fprintf('HFSE time constants per regime:%s\n', sprintf(' %g s', strModel.dTauHL_Sec(1, :)));
end
fprintf('Assumed fixed error: %.2f arcsec (1-sigma), gyro angular random walk: %g deg/sqrt(h)\n', ...
    dFixed_arcsec, kwargs.dGyroArw_degPerSqrtHour);
fprintf('Inside the declared 3-sigma: %.1f %% (X), %.1f %% (Y), %.1f %% (Z)\n', dInside);
fprintf('Error of a 10 s average over 1/sqrt(N): %.1f (%s), %.1f (%s), %d runs per point\n', ...
    dExcess(1), cellCases{1}, dExcess(2), cellCases{2}, kwargs.dNumRuns);

if ~isempty(kwargs.charOutputFolder)
    [~, ~] = mkdir(kwargs.charOutputFolder);
    for objFigure = objFigures
        print(objFigure, fullfile(kwargs.charOutputFolder, objFigure.Name), '-dpng', '-r200');
    end
end
if ~kwargs.bVisible
    close(objFigures);
end
end

%% LOCAL FUNCTIONS

function strMotion = BuildMotion_(strModel, kwargs)
%% SIGNATURE
% strMotion = BuildMotion_(strModel, kwargs)
% -------------------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Sample the motion plan at the measurement epochs with EvalSimulatedAttitudeMotion, and name its phases.
% Each row is a rest-to-rest slew that takes the whole duration of the row, or a hold.
% -------------------------------------------------------------------------------------------------------------
%% INPUT
% strModel    Resolved SStarTrackerModel settings.
% kwargs      Options of RunStarTrackerModelDiagnostics.
% -------------------------------------------------------------------------------------------------------------
%% OUTPUT
% strMotion   Per epoch: dFieldTravel_rad, ui32Regime and dPhase (row of the plan) [1xN], dOmegaST_radPerSec
%             and dStepRotVec_rad (rotation since the previous epoch) [3xN]. Per phase: cellPhase {1xP} names
%             and dPhaseEdge_s [1x(P+1)].
% -------------------------------------------------------------------------------------------------------------
arguments (Input)
    strModel (1,1) struct
    kwargs   (1,1) struct
end

arguments (Output)
    strMotion (1,1) struct
end

% Chain the rotations of the plan into the attitudes at the phase edges.
dPlan = kwargs.dMotionPlan;
dNumPhases = size(dPlan, 1);
dPhaseEdge_s = [0, cumsum(dPlan(:, 5)).'];
dEdgeDCM_INfromST = repmat(eye(3), 1, 1, dNumPhases + 1);
for dRow = 1:dNumPhases
    dRotVec_rad = deg2rad(dPlan(dRow, 4)) * dPlan(dRow, 1:3).' / max(norm(dPlan(dRow, 1:3)), eps);
    dEdgeDCM_INfromST(:, :, dRow + 1) = dEdgeDCM_INfromST(:, :, dRow) * RotationVectorToDCM(dRotVec_rad);
end

% Take the rate and the field travel of the slews between them. The slew rate has no practical limit.
dEpoch_s = (0:round(dPhaseEdge_s(end) * kwargs.dRate_Hz) - 1) / kwargs.dRate_Hz;
strSlews = EvalSimulatedAttitudeMotion('TRAPEZOID', dPhaseEdge_s, dEdgeDCM_INfromST, dEpoch_s, ...
    dFovHalfAngleRad=strModel.dFovHalfAngleRad, ...
    dMaxSlewRateRadPerSec=pi, ...
    dMaxSlewAccelRadPerSec2=deg2rad(kwargs.dSlewAccel_degPerSec2));
assert(~any(strSlews.bSaturated), 'RunStarTrackerModelDiagnostics:SlewTooShort', ...
    'Rows %s of the motion plan need a longer duration or a higher acceleration.', ...
    mat2str(find(strSlews.bSaturated)));

% Name the phases, and use the last regime of the time law for the fast ones.
dPeakRate_degPerSec = rad2deg(strSlews.dPeakRateRadPerSec);
cellPhase = repmat({'Hold'}, 1, dNumPhases);
cellKinds = {'turn', 'roll'};
for dRow = find(dPlan(:, 4).' ~= 0)
    cellPhase{dRow} = sprintf('%g deg %s at %.2f deg/s', dPlan(dRow, 4), ...
        cellKinds{1 + ~any(dPlan(dRow, 1:2))}, dPeakRate_degPerSec(dRow));
end
dPhase = discretize(dEpoch_s, dPhaseEdge_s);
ui32Regime = ones(size(dEpoch_s), 'uint32');
ui32Regime(dPeakRate_degPerSec(dPhase) >= kwargs.dManoeuvreRate_degPerSec) = size(strModel.dSigmaT_Rad, 2);

% The axis is fixed and the rate changes linearly, so the mean of two rates gives the rotation between epochs.
dOmegaST_radPerSec = strSlews.dOmegaS_RadPerSec;
dStepRotVec_rad = [zeros(3, 1), dOmegaST_radPerSec(:, 1:end-1) + dOmegaST_radPerSec(:, 2:end)] / ...
    (2 * kwargs.dRate_Hz);
strMotion = struct( ...
    'dFieldTravel_rad', strSlews.dFieldTravelRad, ...
    'ui32Regime', ui32Regime, ...
    'dPhase', dPhase, ...
    'dOmegaST_radPerSec', dOmegaST_radPerSec, ...
    'dStepRotVec_rad', dStepRotVec_rad, ...
    'cellPhase', {cellPhase}, ...
    'dPhaseEdge_s', dPhaseEdge_s);
end

function strFilter = AnalyzeWhiteNoiseFilter_(strModel, dStep_s, strMotion, strErrors, kwargs)
%% SIGNATURE
% strFilter = AnalyzeWhiteNoiseFilter_(strModel, dStep_s, strMotion, strErrors, kwargs)
% -------------------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Run a three-state Kalman filter that uses the declared covariance as white measurement noise and a gyro
% without bias. Its real error covariance follows from its gains and the true error model, in the joint state
% [attitude error; HFSE; LFSE] with unit-variance field states (sensitivity analysis of a suboptimal filter,
% Gelb 1974, Ch. 7).
% -------------------------------------------------------------------------------------------------------------
%% INPUT
% strModel, dStep_s       Resolved SStarTrackerModel settings and measurement interval [s].
% strMotion, strErrors    Motion of BuildMotion_ and one simulated run of measurement errors.
% kwargs                  Options of RunStarTrackerModelDiagnostics.
% -------------------------------------------------------------------------------------------------------------
%% OUTPUT
% strFilter               [3xN] in tracker axes [arcsec]: dError_arcsec in the simulated run, and the 1-sigma
%                         dReported_arcsec and dReal_arcsec.
% -------------------------------------------------------------------------------------------------------------
arguments (Input)
    strModel  (1,1) struct
    dStep_s   (1,1) double
    strMotion (1,1) struct
    strErrors (1,1) struct
    kwargs    (1,1) struct
end

arguments (Output)
    strFilter (1,1) struct
end

dNumEpochs = numel(strMotion.dPhase);
dGyroSigma_arcsec = kwargs.dGyroArw_degPerSqrtHour * 60 * sqrt(dStep_s);
dGyroNoise_arcsec = dGyroSigma_arcsec * randn(RandStream('mt19937ar', 'Seed', kwargs.ui32Seed), 3, dNumEpochs);
[~, dCorrTime_s] = ComputeStarTrackerMeanSigma(strModel, 1, dStep_s, strMotion.dFieldTravel_rad / dStep_s, ...
    strMotion.ui32Regime);
[dError, dReported, dReal] = deal(zeros(3, dNumEpochs));

for dEpoch = 1:dNumEpochs
    % Split the measurement error of this epoch into field states and white noise.
    ui32Regime = strMotion.ui32Regime(dEpoch);
    dFieldMap = 648000 / pi * ...
        [diag(strModel.dSigmaH_Rad(:, ui32Regime)), diag(strModel.dSigmaL_Rad(:, ui32Regime))];
    dDeclaredCov = diag(strErrors.dSigma_arcsec(:, dEpoch).^2);
    dWhiteCov = dDeclaredCov - dFieldMap * dFieldMap.';
    dMeasError = reshape(strErrors.dParts_arcsec(4, dEpoch, :), 3, 1);

    if dEpoch == 1
        % Start from the first measurement.
        dAttitudeError = dMeasError;
        dFilterCov = dDeclaredCov;
        dRealCov = [dDeclaredCov, dFieldMap; dFieldMap.', eye(6)];
    else
        % Propagate with the gyro noise and the decay of the field errors.
        dStepDCM = RotationVectorToDCM(-strMotion.dStepRotVec_rad(:, dEpoch));
        dFieldDecay = repelem(exp(-dStep_s ./ dCorrTime_s(:, dEpoch)), 3);
        dTransition = blkdiag(dStepDCM, diag(dFieldDecay));
        dNoiseCov = diag([dGyroSigma_arcsec^2 * ones(3, 1); 1 - dFieldDecay.^2]);
        dFilterCov = dStepDCM * dFilterCov * dStepDCM.' + dNoiseCov(1:3, 1:3);
        dRealCov = dTransition * dRealCov * dTransition.' + dNoiseCov;

        % Update the filter, then its real error (I - K)*(prior error) + K*(measurement error).
        dGain = dFilterCov / (dFilterCov + dDeclaredCov);
        dFilterCov = (eye(3) - dGain) * dFilterCov;
        dUpdate = [eye(3) - dGain, dGain * dFieldMap; zeros(6, 3), eye(6)];
        dRealCov = dUpdate * dRealCov * dUpdate.' + blkdiag(dGain * dWhiteCov * dGain.', zeros(6));
        dAttitudeError = (eye(3) - dGain) * (dStepDCM * dAttitudeError + dGyroNoise_arcsec(:, dEpoch)) + ...
            dGain * dMeasError;
    end
    dError(:, dEpoch) = dAttitudeError;
    dReported(:, dEpoch) = sqrt(diag(dFilterCov));
    dReal(:, dEpoch) = sqrt(diag(dRealCov(1:3, 1:3)));
end
strFilter = struct( ...
    'dError_arcsec', dError, ...
    'dReported_arcsec', dReported, ...
    'dReal_arcsec', dReal);
end
