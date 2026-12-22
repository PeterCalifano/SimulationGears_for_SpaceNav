function [dSigma_arcsec, dCorrTime_s] = ComputeStarTrackerMeanSigma(strModel, dNumSamples, dStep_s, ...
                                                                   dFieldRate_radPerSec, ui32Regime)
%% SIGNATURE
% [dSigma_arcsec, dCorrTime_s] = ComputeStarTrackerMeanSigma(strModel, dNumSamples, dStep_s, ...
%                                                            dFieldRate_radPerSec, ui32Regime)
% -------------------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Analytic 1-sigma of the mean of N consecutive attitude errors of StarTrackerStep at a constant field rate,
% per error part. White noise averages as 1/sqrt(N). The field errors HFSE and LFSE are Gauss-Markov with
% the correlation time decorrelation angle / field rate (angle law) or the time constant of the regime
% (time law). In a frozen field the correlation time is Inf. With rho the correlation of successive samples,
% the double sum of rho^|i-j| gives the variance of the mean relative to one sample:
%   (1 + rho)/(N*(1 - rho)) - 2*rho*(1 - rho^N)/(N*(1 - rho))^2.
% Gain tables are read for a transverse motion, an exposure of 0.1 s and 10 stars.
% -------------------------------------------------------------------------------------------------------------
%% INPUT
% strModel               Resolved SStarTrackerModel settings.
% dNumSamples            [1xK] or scalar number of averaged measurements N.
% dStep_s                Measurement interval [s].
% dFieldRate_radPerSec   [1xK] or scalar rate at which the stars cross the field of view [rad/s].
% ui32Regime             [1xK] or scalar regime column (default 1).
% -------------------------------------------------------------------------------------------------------------
%% OUTPUT
% dSigma_arcsec          [4xKx3] white noise, HFSE, LFSE and their total, per case and per axis XYZ [arcsec].
% dCorrTime_s            [2xK] correlation times of HFSE and LFSE [s].
% -------------------------------------------------------------------------------------------------------------
%% CHANGELOG
% 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Add the analytic averaging law of the star tracker errors.
% -------------------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% ComputeStarTrackerCovariance.
% -------------------------------------------------------------------------------------------------------------
arguments (Input)
    strModel             (1,1) struct
    dNumSamples          (1,:) double {mustBeGreaterThanOrEqual(dNumSamples, 1)}
    dStep_s              (1,1) double {mustBePositive}
    dFieldRate_radPerSec (1,:) double {mustBeNonnegative}
    ui32Regime           (1,:) uint32 {mustBePositive} = uint32(1)
end

arguments (Output)
    dSigma_arcsec (4,:,3) double
    dCorrTime_s   (2,:) double
end

%% Function code

% Expand the scalar inputs to the number of cases.
dNumCases = max([numel(dNumSamples), numel(dFieldRate_radPerSec), numel(ui32Regime)]);
dNumSamples = dNumSamples .* ones(1, dNumCases);
dFieldRate_radPerSec = dFieldRate_radPerSec .* ones(1, dNumCases);
ui32Regime = repmat(ui32Regime, 1, dNumCases / numel(ui32Regime));

% Select the correlation time of each part.
dCorrTime_s = Inf(2, dNumCases);
if strModel.ui8CorrLaw == 1
    dCorrTime_s = strModel.dDecorrAngleHL_Rad ./ dFieldRate_radPerSec;
elseif strModel.ui8CorrLaw == 2
    dCorrTime_s = strModel.dTauHL_Sec(:, ui32Regime);
end
dCorrTime_s(~strModel.bBandEnabled, :) = Inf;

% Average each part. The two terms of the sum cancel in a nearly frozen field: use its expansion there.
dDecay = dStep_s ./ dCorrTime_s;
dScaledGap = -dNumSamples .* expm1(-dDecay);
dMeanVariance = (1 + exp(-dDecay)) ./ dScaledGap + ...
    2 * exp(-dDecay) .* expm1(-dNumSamples .* dDecay) ./ dScaledGap.^2;
dExpansion = 1 - dDecay .* (dNumSamples.^2 - 1) ./ (3 * dNumSamples);
bNearlyFrozen = dNumSamples .* dDecay < 1e-4;
dMeanVariance(bNearlyFrozen) = dExpansion(bNearlyFrozen);

dVariance_rad2 = zeros(3, dNumCases, 3);
strInput = struct('dExposureSec', 0.1, 'ui32StarCount', uint32(10));
for dCase = 1:dNumCases
    strInput.dOmegaST_RadPerSec = [dFieldRate_radPerSec(dCase); 0; 0];
    strInput.ui32Regime = ui32Regime(dCase);
    [~, dWhiteSigma_rad] = ComputeStarTrackerCovariance(strModel, strInput);
    dRoots_rad = [dWhiteSigma_rad, strModel.dSigmaH_Rad(:, ui32Regime(dCase)), ...
                  strModel.dSigmaL_Rad(:, ui32Regime(dCase))];
    dVariance_rad2(:, dCase, :) = (dRoots_rad.').^2 .* [1 / dNumSamples(dCase); dMeanVariance(:, dCase)];
end
dSigma_arcsec = sqrt([dVariance_rad2; sum(dVariance_rad2, 1)]) * 648000 / pi;
end
