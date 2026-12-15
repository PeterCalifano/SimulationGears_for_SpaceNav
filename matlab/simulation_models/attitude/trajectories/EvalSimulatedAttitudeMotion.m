function strMotion = EvalSimulatedAttitudeMotion(charSource, dSampleTimeSec, dSampleDCM_INfromB, dEpochSec, options)
%% SIGNATURE
% strMotion = EvalSimulatedAttitudeMotion(charSource, dSampleTimeSec, dSampleDCM_INfromB, dEpochSec, options)
% -------------------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Fit an attitude trajectory through the samples and return the sensor rate and the field travel at
% the epochs. charSource selects the trajectory:
% - 'TRAPEZOID': one rest-to-rest eigenaxis slew per sample interval that takes exactly the interval
%   (BuildTrapezoidSlew, duration-constrained mode, time scaling of Lynch and Park, Modern Robotics
%   (2017), Sec. 9.2). A slew that does not fit in its interval runs at the limits and is flagged.
% - 'MRP_BSPLINE': a C2 quintic MRP B-spline (FitMrpAttitudeSpline; Tanygin 2003, Calaon and Schaub
%   2022). With fewer than four samples, or when the fit rejects the samples, the slerp serves.
% - 'SLERP': a constant-rate slerp per sample interval (FitSlerpTruth).
% The sensor rate is omega_S = R_SfromB * omega_B at each epoch. The field travel integrates
% hypot(hypot(wx, wy), k*wz) in sensor axes between epochs, where k is the RMS sine of the off-axis
% angle for uniform solid angle inside the cone. With k = 0 the travel is the boresight arc length.
% The integrand is a speed, so the motion through a reversal counts even when the end attitudes
% coincide. The quadrature splits at the trajectory breaks (sample epochs and slew phase changes).
% Host only: the function uses integral and function handles.
% -------------------------------------------------------------------------------------------------------------
%% INPUT
% charSource          'TRAPEZOID', 'MRP_BSPLINE' or 'SLERP'.
% dSampleTimeSec      [1xM] strictly increasing sample epochs [s], M >= 2.
% dSampleDCM_INfromB  [3x3xM] active IN-from-body rotations at the samples.
% dEpochSec           [1xN] nonempty, strictly increasing epochs inside the sample span [s].
% options.dDCM_SfromB              [3x3] fixed active sensor-from-body mount rotation (default eye(3)).
% options.dFovHalfAngleRad         Circular cone half-angle of the roll weight [rad], in [0, pi]
%                                  (default 0, boresight-only travel).
% options.dMaxSlewRateRadPerSec    Slew rate limit [rad/s]. Required for TRAPEZOID.
% options.dMaxSlewAccelRadPerSec2  Slew acceleration limit [rad/s^2]. Required for TRAPEZOID.
% -------------------------------------------------------------------------------------------------------------
%% OUTPUT
% strMotion           Struct with fields:
%                     dOmegaS_RadPerSec   [3xN] rate in sensor axes at each epoch [rad/s].
%                     dFieldTravelRad     [1xN] field travel since the previous epoch [rad]; starts at 0.
%                     charSource          Trajectory used: 'TRAPEZOID', 'MRP_BSPLINE' or 'SLERP'.
%                     bSaturated          [1x(M-1)] TRAPEZOID slews that run at the limits; false otherwise.
%                     dPeakRateRadPerSec  [1x(M-1)] TRAPEZOID peak rate per interval [rad/s]; zero otherwise.
% -------------------------------------------------------------------------------------------------------------
%% CHANGELOG
% 13-12-2026  Pietro Califano, Codex GPT-6  Prepare tracker inputs from analytic attitude
%                                            trajectories.
% 13-12-2026  Pietro Califano, Claude Opus 5.5  Readability pass.
% 13-12-2026  Codex, GPT-6  Include optical roll travel and use physical spline breaks.
% 15-12-2026  Pietro Califano, Claude (Opus 5.5)  Fit the trajectory from attitude samples; rename from
%                                                 EvalStarTrackerMotion.
% 15-12-2026  Pietro Califano, Claude (Opus 5.5)  Keep the interval slews in a struct array.
% -------------------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% BuildTrapezoidSlew, EvalTrapezoidSlew, FitMrpAttitudeSpline, EvalMrpAttitudeSpline, FitSlerpTruth,
% EvalSlerpTruth, ValidateDCM, integral.
% -------------------------------------------------------------------------------------------------------------
%% REFERENCES
% Lynch K. M., Park F. C., Modern Robotics: Mechanics, Planning, and Control, Cambridge University
%     Press, 2017, Sec. 9.2.
% Tanygin (2003), Attitude Interpolation, AAS 03-197.
% Calaon and Schaub (2022), Sec. II.A and III.B, doi:10.2514/1.A35294.
% -------------------------------------------------------------------------------------------------------------
arguments (Input)
    charSource         (1,:) char {mustBeMember(charSource, {'TRAPEZOID', 'MRP_BSPLINE', 'SLERP'})}
    dSampleTimeSec     (1,:) double {mustBeReal, mustBeFinite}
    dSampleDCM_INfromB (3,3,:) double {mustBeReal, mustBeFinite}
    dEpochSec          (1,:) double {mustBeReal, mustBeFinite}
    options.dDCM_SfromB (3,3) double {mustBeReal, mustBeFinite} = eye(3)
    options.dFovHalfAngleRad (1,1) double {mustBeReal, mustBeNonnegative} = 0
    options.dMaxSlewRateRadPerSec (1,1) double {mustBeReal, mustBeFinite, mustBePositive}
    options.dMaxSlewAccelRadPerSec2 (1,1) double {mustBeReal, mustBeFinite, mustBePositive}
end

arguments (Output)
    strMotion (1,1) struct
end

%% Function code

% Check the cone, the samples, the epoch grid and the mount rotation.
mustBeLessThanOrEqual(options.dFovHalfAngleRad, pi);
dNumSamples = numel(dSampleTimeSec);
assert(dNumSamples >= 2 && size(dSampleDCM_INfromB, 3) == dNumSamples && all(diff(dSampleTimeSec) > 0), ...
    'EvalSimulatedAttitudeMotion:Samples', 'Supply at least two strictly increasing samples, one DCM each.');
dEpochIntervals = diff(dEpochSec);
assert(~isempty(dEpochSec) && all(isfinite(dEpochIntervals) & dEpochIntervals > 0), ...
    'EvalSimulatedAttitudeMotion:Epochs', 'Supply nonempty, strictly increasing epochs.');
assert(dEpochSec(1) >= dSampleTimeSec(1) && dEpochSec(end) <= dSampleTimeSec(end), ...
    'EvalSimulatedAttitudeMotion:EpochSpan', 'The epochs must lie inside the sample span.');
dDCM_SfromB = options.dDCM_SfromB;
assert(ValidateDCM(dDCM_SfromB, 1e-10, false), ...
    'EvalSimulatedAttitudeMotion:Mount', 'Supply a proper sensor-from-body rotation.');

% Fit the trajectory and select its evaluator and the epochs where its rate may not be smooth.
bSaturated = false(1, dNumSamples - 1);
dPeakRateRadPerSec = zeros(1, dNumSamples - 1);
charUsed = charSource;
if strcmp(charSource, 'MRP_BSPLINE')
    charUsed = 'SLERP';
    if dNumSamples >= 4
        try
            strSpline = FitMrpAttitudeSpline(dSampleTimeSec, dSampleDCM_INfromB);
            charUsed = 'MRP_BSPLINE';
        catch objError
            if ~startsWith(objError.identifier, 'FitMrpAttitudeSpline:')
                rethrow(objError);
            end
        end
    end
end

switch charUsed
    case 'TRAPEZOID'
        assert(isfield(options, 'dMaxSlewRateRadPerSec') && isfield(options, 'dMaxSlewAccelRadPerSec2'), ...
            'EvalSimulatedAttitudeMotion:SlewLimits', 'TRAPEZOID needs the slew rate and acceleration limits.');
        % Build one slew per interval that takes the whole interval; keep its breaks inside it.
        dBreaks = dSampleTimeSec(2:end-1);
        for dInterval = 1:dNumSamples - 1
            dStartSec = dSampleTimeSec(dInterval);
            dEndSec = dSampleTimeSec(dInterval + 1);
            strSlew = BuildTrapezoidSlew(dSampleDCM_INfromB(:, :, dInterval), ...
                dSampleDCM_INfromB(:, :, dInterval + 1), dStartSec, options.dMaxSlewRateRadPerSec, ...
                options.dMaxSlewAccelRadPerSec2, dEndSec - dStartSec);
            if dInterval == 1
                strSlews = repmat(strSlew, 1, dNumSamples - 1);
            end
            strSlews(dInterval) = strSlew;
            bSaturated(dInterval) = strSlew.bSaturated;
            dPeakRateRadPerSec(dInterval) = strSlew.dPeakRate;
            dRampEndSec = dStartSec + strSlew.dRampSec;
            dSlewBreaks = [dRampEndSec, dRampEndSec + strSlew.dCoastSec, strSlew.dEndSec];
            dBreaks = [dBreaks, dSlewBreaks(dSlewBreaks > dStartSec & dSlewBreaks < dEndSec)]; %#ok<AGROW>
        end
        dBreaks = unique(dBreaks);
        fnEval = @(dTimeSec) EvalSlewChain_(strSlews, dSampleTimeSec, dTimeSec);
    case 'MRP_BSPLINE'
        fnEval = @(dTimeSec) EvalMrpAttitudeSpline(strSpline, dTimeSec);
        dBreaks = strSpline.dTimeSec(2:end-1);
    case 'SLERP'
        strSlerp = FitSlerpTruth(dSampleTimeSec, dSampleDCM_INfromB);
        fnEval = @(dTimeSec) EvalSlerpTruth(strSlerp, dTimeSec);
        dBreaks = strSlerp.dTimeSec(2:end-1);
end

% Sample body rates in sensor axes before integrating between valid queries.
dNumEpochs = numel(dEpochSec);
dOmegaS_RadPerSec = zeros(3, dNumEpochs);
for dEpoch = 1:dNumEpochs
    [~, dOmegaB] = fnEval(dEpochSec(dEpoch));
    dOmegaS_RadPerSec(:, dEpoch) = dDCM_SfromB*dOmegaB;
end

% For uniform solid angle in a cone, U = cos(theta) is uniform on [cos(theta_m), 1].
% Thus E[1-U^2] = (2-cos(theta_m)-cos(theta_m)^2)/3. Factoring it with
% 1-cos(theta_m) = 2*sin(theta_m/2)^2 avoids cancellation for narrow fields.
dSinHalf = sin(options.dFovHalfAngleRad/2);
dRollWeight = dSinHalf*sqrt(2*(1 - 2*dSinHalf^2/3));

% Traverse breaks once across the schedule. The quadrature integrates positive
% speed, so a reversal can contribute travel even when endpoints coincide.
dBreaks = dBreaks(dBreaks > dEpochSec(1) & dBreaks < dEpochSec(end));
dNextBreak = 1;
dFieldTravelRad = zeros(1, dNumEpochs);
fnFieldSpeed = @(dTimes) arrayfun(@(dTime) ...
    ComputeFieldSpeed_(fnEval, dDCM_SfromB, dTime, dRollWeight), dTimes);
for dEpoch = 2:dNumEpochs
    % Pass the breaks strictly inside this interval as quadrature waypoints.
    dFirstBreak = dNextBreak;
    while dNextBreak <= numel(dBreaks) && dBreaks(dNextBreak) < dEpochSec(dEpoch)
        dNextBreak = dNextBreak + 1;
    end
    dFieldTravelRad(dEpoch) = integral(fnFieldSpeed, ...
        dEpochSec(dEpoch-1), dEpochSec(dEpoch), ...
        'Waypoints', dBreaks(dFirstBreak:dNextBreak-1), ...
        'AbsTol', 1e-12, ...
        'RelTol', 1e-9);

    % Skip a break that falls on this epoch. It bounds the interval and is no waypoint.
    if dNextBreak <= numel(dBreaks) && dBreaks(dNextBreak) == dEpochSec(dEpoch)
        dNextBreak = dNextBreak + 1;
    end
end

strMotion = struct( ...
    'dOmegaS_RadPerSec', dOmegaS_RadPerSec, ...
    'dFieldTravelRad', dFieldTravelRad, ...
    'charSource', charUsed, ...
    'bSaturated', bSaturated, ...
    'dPeakRateRadPerSec', dPeakRateRadPerSec);
end

function [dDCM_INfromB, dOmegaB] = EvalSlewChain_(strSlews, dSampleTimeSec, dTimeSec)
%% SIGNATURE
% [dDCM_INfromB, dOmegaB] = EvalSlewChain_(strSlews, dSampleTimeSec, dTimeSec)
% -------------------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Evaluate the slew of the sample interval that holds the query. A query on a sample epoch takes the
% slew that starts there; the last sample takes the last slew.
% -------------------------------------------------------------------------------------------------------------
%% INPUT
% strSlews        [1x(M-1)] slew records from BuildTrapezoidSlew, one per sample interval.
% dSampleTimeSec  [1xM] sample epochs [s].
% dTimeSec        Query epoch inside the sample span [s].
% -------------------------------------------------------------------------------------------------------------
%% OUTPUT
% dDCM_INfromB    [3x3] active IN-from-body rotation.
% dOmegaB         [3x1] body rate [rad/s].
% -------------------------------------------------------------------------------------------------------------
%% CHANGELOG
% 15-12-2026  Pietro Califano, Claude (Opus 5.5)  Evaluate a chain of interval slews.
% 15-12-2026  Pietro Califano, Claude (Opus 5.5)  Take the slews as a struct array.
% -------------------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% EvalTrapezoidSlew.
% -------------------------------------------------------------------------------------------------------------
arguments (Input)
    strSlews       (1,:) struct
    dSampleTimeSec (1,:) double
    dTimeSec       (1,1) double
end

arguments (Output)
    dDCM_INfromB (3,3) double
    dOmegaB      (3,1) double
end

%% Function code
dInterval = find(dSampleTimeSec(1:end-1) <= dTimeSec, 1, 'last');
[dDCM_INfromB, dOmegaB] = EvalTrapezoidSlew(strSlews(dInterval), dTimeSec);
end

function dSpeed = ComputeFieldSpeed_(fnEval, dDCM_SfromB, dTimeSec, dRollWeight)
%% SIGNATURE
% dSpeed = ComputeFieldSpeed_(fnEval, dDCM_SfromB, dTimeSec, dRollWeight)
% -------------------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Evaluate the transverse rate and include the weighted roll rate for a finite cone.
% -------------------------------------------------------------------------------------------------------------
%% INPUT
% fnEval         Analytic evaluator returning the body attitude and the body rate [rad/s].
% dDCM_SfromB    [3x3] fixed active sensor-from-body mount rotation.
% dTimeSec       Query epoch [s].
% dRollWeight    RMS sine of the off-axis angle, zero for boresight-only travel.
% -------------------------------------------------------------------------------------------------------------
%% OUTPUT
% dSpeed         Effective field speed [rad/s].
% -------------------------------------------------------------------------------------------------------------
%% CHANGELOG
% 13-12-2026  Pietro Califano, Codex GPT-6  Project analytic rates for field-travel integration.
% 13-12-2026  Pietro Califano, Claude Opus 5.5  Readability pass.
% 13-12-2026  Codex, GPT-6  Integrate a weighted roll contribution.
% -------------------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% [-]
% -------------------------------------------------------------------------------------------------------------
arguments (Input)
    fnEval       (1,1) function_handle
    dDCM_SfromB  (3,3) double
    dTimeSec     (1,1) double
    dRollWeight  (1,1) double
end

arguments (Output)
    dSpeed (1,1) double
end

%% Function code
[~, dOmegaB] = fnEval(dTimeSec);
dOmegaS = dDCM_SfromB*dOmegaB;
dSpeed = hypot(dOmegaS(1), dOmegaS(2));
dRollSpeed = dRollWeight*dOmegaS(3);
if dRollSpeed ~= 0
    dSpeed = hypot(dSpeed, dRollSpeed);
end
end
