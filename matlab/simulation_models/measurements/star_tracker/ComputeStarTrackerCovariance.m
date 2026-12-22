function [dCovST_Rad2, dWhiteSigmaRad] = ComputeStarTrackerCovariance(strModel, strInput) %#codegen
%% SIGNATURE
% [dCovST_Rad2, dWhiteSigmaRad] = ComputeStarTrackerCovariance(strModel, strInput)
% -------------------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Compute the per-epoch covariance of the simulated random attitude error, in ST axes. It is the
% white variance plus the stationary HFSE and LFSE variances of the current regime:
%   dCovST_Rad2 = diag(sigma_T.^2 + sigma_H.^2 + sigma_L.^2).
% The stationary variances do not depend on the realized latent states or on the time since the
% previous epoch. Fixed alignment, bias and thermal offsets stay out of this covariance.
% In behavioural mode the white roots sigma_T are scaled by the optional rate and exposure gain
% table and by the optional star-count gain curve. A query outside the knots of an axis with two
% or more knots raises an error; a singleton axis is constant.
% References: ECSS-E-ST-60-20C Rev. 2 (2019), pp. 20-23, for the error classes. Wei et al.,
% Sensors 14(3), 2014, pp. 4927-4929, doi:10.3390/s140304914, for the effect of rate and exposure.
% NASA/TM-2013-208641 Vol. 10, Eq. (3.13), for the effect of the star count.
% -------------------------------------------------------------------------------------------------------------
%% INPUT
% strModel        Resolved SStarTrackerModel settings.
% strInput        Epoch record with ui32Regime. In behavioural mode also ui32StarCount (positive),
%                 dOmegaST_RadPerSec [3x1] true rate in ST axes [rad/s] and dExposureSec [s].
% -------------------------------------------------------------------------------------------------------------
%% OUTPUT
% dCovST_Rad2     [3x3] diagonal covariance of the simulated random error in ST axes [rad^2].
% dWhiteSigmaRad  [3x1] XYZ white-noise standard deviations after the gains [rad].
% -------------------------------------------------------------------------------------------------------------
%% CHANGELOG
% 13-12-2026  Pietro Califano, Codex GPT-6  Add conditional white and declared marginal covariance.
% 13-12-2026  Pietro Califano, Claude Opus 5.5  Readability pass.
% 15-12-2026  Pietro Califano, Claude (Opus 5.5)  Rename to ComputeStarTrackerCovariance.
% -------------------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% SStarTrackerModel (resolved settings).
% -------------------------------------------------------------------------------------------------------------
arguments (Input)
    strModel (1,1) struct
    strInput (1,1) struct
end

arguments (Output)
    dCovST_Rad2    (3,3) double
    dWhiteSigmaRad (3,1) double
end

%% Function code

% Resolve the output regime and apply gains only to the independent white term.
validateattributes(strInput.ui32Regime, {'uint32'}, ...
    {'scalar', '>=', 1, '<=', size(strModel.dSigmaT_Rad, 2)});
ui32Regime = strInput.ui32Regime;
dWhiteSigmaRad = strModel.dSigmaT_Rad(:, ui32Regime);
if ~strModel.bWhiteControl
    validateattributes(strInput.dOmegaST_RadPerSec, {'double'}, ...
        {'size', [3, 1], 'real', 'finite'});
    validateattributes(strInput.dExposureSec, {'double'}, ...
        {'scalar', 'real', 'finite', 'positive'});
    validateattributes(strInput.ui32StarCount, {'uint32'}, {'scalar', 'positive'});

    % Scale by the rate and exposure gain, then by the star-count gain, when configured.
    if ~isempty(strModel.dRateGainXYZ)
        dWhiteSigmaRad = dWhiteSigmaRad .* InterpolateRateGain_(strModel, strInput);
    end
    if ~isempty(strModel.dCountGainXYZ)
        [dCountIndex, dCountWeight] = FindCurveBracket_(strModel.dCountKnots, ...
            double(strInput.ui32StarCount));
        dWhiteSigmaRad = dWhiteSigmaRad .* ...
            (strModel.dCountGainXYZ(:, dCountIndex) * dCountWeight);
    end
end

% Use stationary band variances, independent of the realized latent state or prior gap.
dCovST_Rad2 = diag(dWhiteSigmaRad.^2 + strModel.dSigmaH_Rad(:, ui32Regime).^2 + ...
    strModel.dSigmaL_Rad(:, ui32Regime).^2);
assert(all(isfinite(dCovST_Rad2(:))), 'ComputeStarTrackerCovariance:Overflow', ...
    'The marginal covariance must be finite.');
end

function dGain = InterpolateRateGain_(strModel, strInput)
%% SIGNATURE
% dGain = InterpolateRateGain_(strModel, strInput)
% -------------------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Interpolate the XYZ white-noise gains of dRateGainXYZ [3 x nTrans x nRoll x nExposure]
% trilinearly at the true transverse rate hypot(wx, wy), the absolute roll rate abs(wz) and the
% exposure duration.
% -------------------------------------------------------------------------------------------------------------
%% INPUT
% strModel   Resolved SStarTrackerModel settings with a nonempty rate gain table.
% strInput   Epoch record with dOmegaST_RadPerSec [3x1] [rad/s] and dExposureSec [s].
% -------------------------------------------------------------------------------------------------------------
%% OUTPUT
% dGain      [3x1] dimensionless XYZ gains.
% -------------------------------------------------------------------------------------------------------------
%% CHANGELOG
% 13-12-2026  Pietro Califano, Codex GPT-6  Interpolate the configured rate and exposure table.
% 13-12-2026  Pietro Califano, Claude Opus 5.5  Readability pass.
% -------------------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% FindCurveBracket_.
% -------------------------------------------------------------------------------------------------------------
arguments (Input)
    strModel (1,1) struct
    strInput (1,1) struct
end

arguments (Output)
    dGain (3,1) double
end

%% Function code

% Bracket each lookup coordinate between two knots.
dOmegaST = strInput.dOmegaST_RadPerSec;
[dTransIndex, dTransWeight] = FindCurveBracket_(strModel.dTransRateKnots, ...
    hypot(dOmegaST(1), dOmegaST(2)));
[dRollIndex, dRollWeight] = FindCurveBracket_(strModel.dRollRateKnots, abs(dOmegaST(3)));
[dExposureIndex, dExposureWeight] = FindCurveBracket_(strModel.dExposureKnotsSec, ...
    strInput.dExposureSec);

% Combine the eight corner gains with separable linear weights. Each pass takes the two
% transverse corners of one roll and exposure corner.
dGain = zeros(3, 1);
for dExposureCorner = 1:2
    for dRollCorner = 1:2
        dTransCornerGains = strModel.dRateGainXYZ(:, dTransIndex, dRollIndex(dRollCorner), ...
            dExposureIndex(dExposureCorner));
        dGain = dGain + (dTransCornerGains * dTransWeight) * dRollWeight(dRollCorner) * ...
            dExposureWeight(dExposureCorner);
    end
end
end

function [dIndex, dWeight] = FindCurveBracket_(dKnots, dValue)
%% SIGNATURE
% [dIndex, dWeight] = FindCurveBracket_(dKnots, dValue)
% -------------------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Return the two knots that bracket dValue and their linear interpolation weights. A singleton
% knot declares a constant gain over the whole axis. Otherwise a query outside
% [dKnots(1), dKnots(end)] raises an error; there is no extrapolation.
% -------------------------------------------------------------------------------------------------------------
%% INPUT
% dKnots    Strictly increasing, nonempty lookup axis.
% dValue    Query coordinate in the units of dKnots.
% -------------------------------------------------------------------------------------------------------------
%% OUTPUT
% dIndex    [1x2] indices of the bracketing knots.
% dWeight   [2x1] weights of the two indices; they sum to one.
% -------------------------------------------------------------------------------------------------------------
%% CHANGELOG
% 13-12-2026  Pietro Califano, Codex GPT-6  Implement interpolation without extrapolation.
% 13-12-2026  Pietro Califano, Claude Opus 5.5  Readability pass.
% -------------------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% [-]
% -------------------------------------------------------------------------------------------------------------
arguments (Input)
    dKnots (1,:) double
    dValue (1,1) double {mustBeFinite}
end

arguments (Output)
    dIndex  (1,2) double
    dWeight (2,1) double
end

%% Function code

% A singleton axis returns its only knot with full weight.
if isscalar(dKnots)
    dIndex = [1, 1];
    dWeight = [1; 0];
    return
end

assert(dValue >= dKnots(1) && dValue <= dKnots(end), ...
    'ComputeStarTrackerCovariance:CurveDomain', 'The query is outside its calibrated lookup interval.');

% Find the lower bracket, retaining the final knot at the upper boundary.
dLowerIndex = 1;
while dLowerIndex < numel(dKnots) - 1 && dValue > dKnots(dLowerIndex + 1)
    dLowerIndex = dLowerIndex + 1;
end
dIndex = [dLowerIndex, dLowerIndex+1];
dFraction = (dValue - dKnots(dLowerIndex)) / (dKnots(dLowerIndex+1) - dKnots(dLowerIndex));
dWeight = [1-dFraction; dFraction];
end
