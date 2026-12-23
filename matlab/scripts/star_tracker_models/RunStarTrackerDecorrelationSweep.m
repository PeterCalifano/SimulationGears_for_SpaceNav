function RunStarTrackerDecorrelationSweep(objTracker, kwargs)
%% SIGNATURE
% RunStarTrackerDecorrelationSweep()
% RunStarTrackerDecorrelationSweep(objTracker, charOutputFolder='figures', bVisible=false)
% -------------------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Manual sweep of the decorrelation angles of the field errors (HFSE and LFSE) of any star tracker. No profile
% of SStarTrackerModel has a published angle, so all angles are assumed. Two figures:
% 1. sweep_correlation_time: correlation time of the field errors against the field rate, the rate at which the
%    stars cross the field of view. A field error that lasts longer than the averaging time acts as a bias; one
%    that is shorter than the measurement interval averages like white noise. Published time constants of the
%    HFSE appear as horizontal lines.
% 2. sweep_error_after_averaging: total 1-sigma of an average, one panel per swept angle. "Hold" is the limit of
%    a field that does not move, "White" the limit without correlation.
% The sweep keeps the error amplitudes of the tracker and sets the angle law of StarTrackerStep: correlation
% time = decorrelation angle / field rate. While one angle is swept, the other keeps the middle value of its
% list. A tracker without field errors, such as WHITE, has nothing to sweep and raises an error. Lines are
% analytic laws; circles are simulations with StarTrackerStep at the middle angles.
% The console print gives the largest effect of each angle and the field travel that a simulated run needs to
% confirm the declared sigma. The mean square of a Gauss-Markov error over a time T has the relative variance
% 2*tau/T when T is much longer than the correlation time tau. T = 50*tau gives 20 % on the variance, which is
% 10 % on sigma.
% Host only.
% -------------------------------------------------------------------------------------------------------------
%% INPUT
% objTracker                   SStarTrackerModel settings (default: HYDRA, one head).
% kwargs.dHighAngle_mrad       HFSE decorrelation angles, increasing (default 0.5, 1, 2) [mrad].
% kwargs.dLowAngle_mrad        LFSE decorrelation angles, increasing (default 10, 20, 40) [mrad].
% kwargs.dRateRange_degPerSec  [1x2] range of the field rate (default 0.001 to 3) [deg/s].
% kwargs.dSimRate_degPerSec    Field rates of the simulated points (default 0.01 to 1) [deg/s].
% kwargs.dAveragingTime_s      Averaging time of figure 2 (default 10) [s].
% kwargs.dRate_Hz              Measurement rate (default 10) [Hz].
% kwargs.dNumRuns              Independent runs per simulated point (default 300).
% kwargs.dAxis                 Axis, 1 to 3. Zero (default) takes the first axis with a field error.
% kwargs.ui32Regime            Amplitude column of a tracker with regimes (default 1).
% kwargs.ui32Seed              Seed of the random streams (default 1).
% kwargs.charOutputFolder      Folder of the PNG files. Empty (default) saves nothing.
% kwargs.bVisible              Show the figures (default true).
% -------------------------------------------------------------------------------------------------------------
%% OUTPUT
% None.
% -------------------------------------------------------------------------------------------------------------
%% CHANGELOG
% 13-12-2026  Pietro Califano, Codex GPT-6  Add a labelled HYDRA angular sensitivity grid.
% 13-12-2026  Pietro Califano, Claude Opus 5.5  Readability pass.
% 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Take any tracker and plot the effect of the angles.
% -------------------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% MakeStarTrackerCase, RunStarTrackerStepLoop, ComputeStarTrackerMeanSigma.
% -------------------------------------------------------------------------------------------------------------
arguments (Input)
    objTracker (1,1) SStarTrackerModel = MakeStarTrackerCase('HYDRA_SPOT6_SPECTRAL')
    kwargs.dHighAngle_mrad (1,:) double {mustBePositive} = [0.5, 1, 2]
    kwargs.dLowAngle_mrad (1,:) double {mustBePositive} = [10, 20, 40]
    kwargs.dRateRange_degPerSec (1,2) double {mustBePositive} = [0.001, 3]
    kwargs.dSimRate_degPerSec (1,:) double {mustBePositive} = [0.01, 0.03, 0.1, 0.3, 1]
    kwargs.dAveragingTime_s (1,1) double {mustBePositive} = 10
    kwargs.dRate_Hz (1,1) double {mustBePositive} = 10
    kwargs.dNumRuns (1,1) double {mustBeInteger, mustBePositive} = 300
    kwargs.dAxis (1,1) double {mustBeMember(kwargs.dAxis, 0:3)} = 0
    kwargs.ui32Regime (1,1) uint32 {mustBePositive} = uint32(1)
    kwargs.ui32Seed (1,1) uint32 = uint32(1)
    kwargs.charOutputFolder (1,:) char = ''
    kwargs.bVisible (1,1) logical = true
end

%% Function code

% Select the axis and the field errors that it has.
strPublished = objTracker.resolve();
bFieldError = [strPublished.dSigmaH_Rad(:, kwargs.ui32Regime), ...
               strPublished.dSigmaL_Rad(:, kwargs.ui32Regime)] > 0;
dAxis = kwargs.dAxis;
if dAxis == 0
    [~, dAxis] = max(any(bFieldError, 2));
end
dParts = find(bFieldError(dAxis, :));
assert(~isempty(dParts), 'RunStarTrackerDecorrelationSweep:NoFieldError', ...
    'The selected axis of this tracker has no field error, so there is no correlation to sweep.');

% Set the angle law with the middle angles.
cellAngles_mrad = {kwargs.dHighAngle_mrad, kwargs.dLowAngle_mrad};
dMiddle = ceil(cellfun(@numel, cellAngles_mrad) / 2);
objTracker.ui8CorrLaw = uint8(1);
objTracker.dDecorrAngleHL_Rad = 1e-3 * [cellAngles_mrad{1}(dMiddle(1)); cellAngles_mrad{2}(dMiddle(2))];
objTracker.charDecorrSensitivity = 'Synthetic angle sweep';
strModel = objTracker.resolve();

% Evaluate the correlation time and the averaged error over the field rate for each swept angle.
dStep_s = 1 / kwargs.dRate_Hz;
dNumSamples = round(kwargs.dAveragingTime_s * kwargs.dRate_Hz);
dRate_degPerSec = logspace(log10(kwargs.dRateRange_degPerSec(1)), log10(kwargs.dRateRange_degPerSec(2)), 200);
[cellCorrTime_s, cellError_arcsec] = deal(cell(1, 2));
for dPart = dParts
    for dAngle = 1:numel(cellAngles_mrad{dPart})
        strCase = strModel;
        strCase.dDecorrAngleHL_Rad(dPart) = 1e-3 * cellAngles_mrad{dPart}(dAngle);
        [dSigma_arcsec, dCorrTime_s] = ComputeStarTrackerMeanSigma(strCase, dNumSamples, dStep_s, ...
            deg2rad(dRate_degPerSec), kwargs.ui32Regime);
        cellCorrTime_s{dPart}(dAngle, :) = dCorrTime_s(dPart, :);
        cellError_arcsec{dPart}(dAngle, :) = dSigma_arcsec(4, :, dAxis);
    end
end

% Simulate runs of one averaging time at the middle angles.
dSimCorrTime_s = zeros(2, numel(kwargs.dSimRate_degPerSec));
dSimError_arcsec = zeros(1, numel(kwargs.dSimRate_degPerSec));
for dPoint = 1:numel(kwargs.dSimRate_degPerSec)
    dOmegaST_radPerSec = repmat([deg2rad(kwargs.dSimRate_degPerSec(dPoint)); 0; 0], 1, dNumSamples);
    strRuns = RunStarTrackerStepLoop(strModel, dStep_s, dOmegaST_radPerSec, ...
        ui32Regime=kwargs.ui32Regime, dNumRuns=kwargs.dNumRuns, ui32Seed=kwargs.ui32Seed);
    dSimError_arcsec(dPoint) = rms(mean(strRuns.dParts_arcsec(4, :, dAxis, :), 2));
    for dPart = dParts
        dNow = strRuns.dParts_arcsec(1 + dPart, 1:end-1, dAxis, :);
        dNext = strRuns.dParts_arcsec(1 + dPart, 2:end, dAxis, :);
        dCorrelation = max(sum(dNow .* dNext, 'all') / sum(dNow.^2, 'all'), 0);
        dSimCorrTime_s(dPart, dPoint) = -dStep_s / log(dCorrelation);
    end
end
[~, charTracker, cellAxisNames] = MakeStarTrackerCase(objTracker.enumProfile);
cellNames = {'HFSE', 'LFSE'};
fprintf('%s, %s, %d runs per point\n', charTracker, cellAxisNames{dAxis}, kwargs.dNumRuns);

%% Figure 1: correlation time against the field rate
cellFigure = {'Visible', kwargs.bVisible, 'Units', 'centimeters', 'Position', [2, 2, 24, 14], ...
    'DefaultLineLineWidth', 1};
objFigures = figure(cellFigure{:}, 'Name', 'sweep_correlation_time');
objAxes = axes(objFigures, 'NextPlot', 'add', 'XScale', 'log', 'YScale', 'log', 'Box', 'on');
cellStyles = {'-', '--'};
for dPart = dParts
    objLines = plot(objAxes, dRate_degPerSec, cellCorrTime_s{dPart}, cellStyles{dPart});
    set(objLines, {'DisplayName'}, compose([cellNames{dPart}, ', %g mrad'], cellAngles_mrad{dPart}.'));
end
objPoints = plot(objAxes, kwargs.dSimRate_degPerSec, dSimCorrTime_s(dParts, :), 'ko', ...
    'DisplayName', 'Simulation');
set(objPoints(2:end), 'HandleVisibility', 'off');
if strPublished.ui8CorrLaw == 2
    objPublished = yline(objAxes, strPublished.dTauHL_Sec(1, :), 'k:', 'DisplayName', 'Published HFSE');
    set(objPublished(2:end), 'HandleVisibility', 'off');
end
grid(objAxes, 'on');
xlim(objAxes, kwargs.dRateRange_degPerSec);
title(objAxes, [charTracker, ': correlation time']);
xlabel(objAxes, 'Field rate [deg/s]');
ylabel(objAxes, 'Correlation time [s]');
legend(objAxes, 'Location', 'northeast');

%% Figure 2: averaged error against the field rate, one panel per swept angle
dHold_arcsec = ComputeStarTrackerMeanSigma(strModel, [1, dNumSamples], dStep_s, 0, kwargs.ui32Regime);
objFigures(2) = figure(cellFigure{:}, 'Name', 'sweep_error_after_averaging');
objLayout = tiledlayout(objFigures(2), 1, numel(dParts));
title(objLayout, sprintf('%s: error of a %g s average', charTracker, kwargs.dAveragingTime_s));
for dPart = dParts
    objAxes = nexttile(objLayout);
    semilogx(objAxes, dRate_degPerSec, cellError_arcsec{dPart}, '-', ...
        kwargs.dSimRate_degPerSec, dSimError_arcsec, 'ko');
    yline(objAxes, dHold_arcsec(4, 2, dAxis), 'k--');
    yline(objAxes, dHold_arcsec(4, 1, dAxis) / sqrt(dNumSamples), 'k:');
    grid(objAxes, 'on');
    xlim(objAxes, kwargs.dRateRange_degPerSec);
    ylim(objAxes, 'padded');
    title(objAxes, ['Assumed ', cellNames{dPart}, ' angle']);
    xlabel(objAxes, 'Field rate [deg/s]');
    ylabel(objAxes, [cellAxisNames{dAxis}, ', 1-sigma [arcsec]']);
    legend(objAxes, [compose('%g mrad', cellAngles_mrad{dPart}), {'Simulation', 'Hold', 'White'}], ...
        'Location', 'southoutside', 'NumColumns', 3);
    [dEffect, dWorst] = max(cellError_arcsec{dPart}(end, :) ./ cellError_arcsec{dPart}(1, :) - 1);
    fprintf(['%s: the angle changes the %g s average by up to %.0f %% (at %.2g deg/s), ', ...
        '%.2g deg of travel confirm sigma within 10 %%\n'], cellNames{dPart}, kwargs.dAveragingTime_s, ...
        100 * dEffect, dRate_degPerSec(dWorst), rad2deg(50 * strModel.dDecorrAngleHL_Rad(dPart)));
end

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
