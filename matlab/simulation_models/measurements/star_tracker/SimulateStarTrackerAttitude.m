function [strTracker, dMeasDCM_INfromST] = SimulateStarTrackerAttitude(strTracker, dTrueDCM_INfromST, ...
                                                                       dEpochSec, options)
%% SIGNATURE
% strTracker = SimulateStarTrackerAttitude(struct(), charProfile=..., ui32Seed=...)
% [strTracker, dMeasDCM_INfromST] = SimulateStarTrackerAttitude(strTracker, dTrueDCM_INfromST, dEpochSec)
% -------------------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Simulate one star tracker head inside a simulator loop with the behavioural model of StarTrackerStep.
% Call it once per run with an empty struct and the name-value settings: the call resolves the
% SStarTrackerModel profile, draws the run drivers (MakeStarTrackerDrivers) and initializes the state
% (InitStarTrackerState). Then call it once per epoch with the returned record, the true attitude and
% the epoch: the call returns the measured attitude and the updated record.
% Each epoch call takes the tracker rate and the field travel since the previous epoch from
% EvalSimulatedAttitudeMotion, with the cone half-angle of the profile. charMotionSource selects the motion:
% - 'TRAPEZOID': a rest-to-rest eigenaxis slew from the previous to the current true attitude that
%   takes exactly the interval (BuildTrapezoidSlew, duration-constrained mode), with the reaction
%   wheel rate and acceleration limits. The rate at the epoch is then zero. When the interval is
%   shorter than the minimum-time slew at the limits, the slew runs at the limits, the epoch takes
%   its rate and travel at the epoch, and the record flags and counts the epoch.
% - 'MRP_BSPLINE': a causal FitMrpAttitudeSpline over the last six true attitudes, ending at the
%   current epoch. A two-sample slerp serves until four samples exist and when the fit is rejected.
% - 'SLERP': a two-sample slerp (FitSlerpTruth) between the previous and current truth.
% The default limits are those of a 6U CubeSat with Milani-class wheels about its largest inertia
% axis: 25 mNms (Ferrari et al. 2021, Sec. 3, p. 16) and 2 mNm (Rocket Lab RW-0.03 datasheet, v2,
% 2022) over 0.13 kg m^2 (12 kg 6U, Cobar and Montalvo 2023, Table 2). Three orthogonal wheels give
% at least these limits about any axis.
% With TRAPEZOID and bAddPointingJitter, each exposure adds a zero-mean residual body rate: the mean
% rate over the exposure Te of the Milani pointing-stability model, a Gauss-Markov attitude error of
% sigma 46 arcsec and time constant 2 s (Pugliatti et al. 2023, p. 22, Sec. 5). Its increment over
% Te has the per-axis sigma sigma*sqrt(2*(1 - exp(-Te/tau))), so the rate sigma is that over Te. The
% paper gives one sigma; the model applies it on each ST axis. Draws are independent per exposure,
% because the epoch spacing is long against tau. MakeStarTrackerDrivers draws them on substream
% tag 7 of the attempt stream, next to the step drivers on tags 4 to 6. The
% field travel of the jitter rotation over Te adds to the slew travel. No settling time after a slew
% is published for Milani, so the model has none. The time law of the AA-STR profiles does not read the travel,
% and no profile here has rate gains, so for them the motion source changes only the recorded motion.
% The step drivers are keyed by the seed, the head ID and the attempt ID, which counts the
% epochs from 1, so the measurements of a seed do not depend on the global random stream.
% The whole interval since the previous epoch is dwell in the selected regime (time law of AA-STR).
% An epoch equal to the previous one returns the previous measurement without a new exposure.
% Profiles: AA_STR_PSP_FULL (three axes), AA_STR_PSP_ST1_ROLL (roll only, X and Y without error) and
% WHITE (isotropic white noise of sigma dWhiteSigmaRad). SStarTrackerModel documents their sources.
% The thermal rotation is zero. Host only: MakeStarTrackerDrivers and EvalSimulatedAttitudeMotion are host
% functions.
% -------------------------------------------------------------------------------------------------------------
%% INPUT
% strTracker          Record from the previous call, or struct() for the run initialization.
% dTrueDCM_INfromST   [3x3] true active IN-from-ST rotation of this epoch. Ignored by the initialization.
% dEpochSec           Epoch [s], non-decreasing over the run. Ignored by the initialization.
% Name-value settings, run initialization only:
% options.charProfile              EnumStarTrackerProfile member or its name: AA_STR_PSP_FULL,
%                                  AA_STR_PSP_ST1_ROLL or WHITE. Required.
% options.ui32Seed                 Trial seed of the drivers. Required.
% options.ui32HeadId               Head identity (default 1).
% options.ui32CalibrationId        Calibration identity (default 1).
% options.dAlignBoundRad           [3x1] XYZ alignment residual half-widths [rad] (default zero).
% options.dWhiteSigmaRad           Isotropic white sigma [rad]. Required for WHITE only.
% options.ui32Regime               AA-STR regime column: 1 slow drift, 2 calibration maneuver (default 1).
% options.dExposureSec             Exposure [s] (default 0.1, the AA-STR 10 Hz update period of Miller
%                                  et al. 2023, Table 1, as an upper bound of the integration time).
%                                  Read by rate-gain tables and by the pointing jitter.
% options.ui32StarCount            Stars in the solution (default 10). Read only by count-gain tables.
% options.charMotionSource         'TRAPEZOID' (default), 'MRP_BSPLINE' or 'SLERP'.
% options.dMaxSlewRateRadPerSec    TRAPEZOID rate limit [rad/s] (default 25e-3/0.13).
% options.dMaxSlewAccelRadPerSec2  TRAPEZOID acceleration limit [rad/s^2] (default 2e-3/0.13).
% options.bAddPointingJitter       Add the exposure jitter rate to TRAPEZOID (default true).
% options.dJitterSigmaRad          Gauss-Markov pointing sigma [rad] (default 46 arcsec).
% options.dJitterTimeConstSec      Gauss-Markov time constant [s] (default 2).
% -------------------------------------------------------------------------------------------------------------
%% OUTPUT
% strTracker          Record for the next call: strModel, strState, the settings, the last epoch,
%                     true and measured attitudes, rate dLastOmegaST_RadPerSec [rad/s], field travel
%                     dLastFieldTravelRad [rad], charLastMotionSource (source used), the TRAPEZOID
%                     flag bLastSlewSaturated and peak rate dLastSlewPeakRateRadPerSec [rad/s], the
%                     jitter rate dLastJitterRateRadPerSec [3x1] [rad/s], the
%                     counts ui32SlerpEpochCount and ui32SaturatedEpochCount, strLastPacket (with the covariance
%                     dCovST_Rad2) and strLastTruth (realized error terms, diagnostics only).
% dMeasDCM_INfromST   [3x3] measured active IN-from-ST rotation (epoch calls only).
% -------------------------------------------------------------------------------------------------------------
%% CHANGELOG
% 15-12-2026  Pietro Califano, Claude (Opus 5.5)  Add the simulator entry point of the star tracker model.
% 15-12-2026  Pietro Califano, Claude (Opus 5.5)  Add the trapezoid and causal MRP spline motion sources.
% 23-12-2026  Pietro Califano, Claude (Opus 5.6)  Select the profile with EnumStarTrackerProfile.
% -------------------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% SStarTrackerModel, EnumStarTrackerProfile, MakeStarTrackerDrivers, InitStarTrackerState,
% StarTrackerStep, EvalSimulatedAttitudeMotion, RotationVectorToDCM.
%% REFERENCES
% Ferrari F. et al., Preliminary mission profile of Hera's Milani CubeSat, Adv. Space Res. 67(6),
%     2021 (arXiv:2102.01559).
% Rocket Lab, 30 mNms RW-0.03 Data Sheet, version 2, 7 April 2022.
% Cobar M., Montalvo C., Underactuated Two Stage CubeSat Control Law, arXiv:2306.11010, 2023.
% Pugliatti M. et al., The vision-based guidance, navigation, and control system of Hera's Milani
%     CubeSat, Acta Astronautica 210, 14-28, 2023.
% Miller et al., In-Orbit Assessment of a Physics-based Star Tracker Model Using DART and PSP Flight
%     Data, ESA GNC 2023, Table 1 p. 9.
% -------------------------------------------------------------------------------------------------------------
arguments (Input)
    strTracker        (1,1) struct
    dTrueDCM_INfromST (3,3) double {mustBeReal, mustBeFinite} = eye(3)
    dEpochSec         (1,1) double {mustBeReal, mustBeFinite} = 0
    options.charProfile (1,1) EnumStarTrackerProfile
    options.ui32Seed (1,1) uint32
    options.ui32HeadId (1,1) uint32
    options.ui32CalibrationId (1,1) uint32
    options.dAlignBoundRad (3,1) double {mustBeReal, mustBeFinite, mustBeNonnegative}
    options.dWhiteSigmaRad (1,1) double {mustBeReal, mustBeFinite, mustBeNonnegative}
    options.ui32Regime (1,1) uint32 {mustBePositive}
    options.dExposureSec (1,1) double {mustBeReal, mustBeFinite, mustBePositive}
    options.ui32StarCount (1,1) uint32 {mustBePositive}
    options.charMotionSource (1,:) char {mustBeMember(options.charMotionSource, ...
                                         {'TRAPEZOID', 'MRP_BSPLINE', 'SLERP'})}
    options.dMaxSlewRateRadPerSec (1,1) double {mustBeReal, mustBeFinite, mustBePositive}
    options.dMaxSlewAccelRadPerSec2 (1,1) double {mustBeReal, mustBeFinite, mustBePositive}
    options.bAddPointingJitter (1,1) logical
    options.dJitterSigmaRad (1,1) double {mustBeReal, mustBeFinite, mustBeNonnegative}
    options.dJitterTimeConstSec (1,1) double {mustBeReal, mustBeFinite, mustBePositive}
end

arguments (Output)
    strTracker        (1,1) struct
    dMeasDCM_INfromST (3,3) double
end

%% Function code

% A record without a resolved model asks for the run initialization.
if ~isfield(strTracker, 'strModel')
    strTracker = InitTracker_(options);
    dMeasDCM_INfromST = eye(3);
    return
end

% Epoch calls take the record, the attitude and the epoch, and no settings.
assert(isequal(options, struct()), 'SimulateStarTrackerAttitude:EpochInputs', ...
    'Epoch calls take the record, the true attitude and the epoch only.');

% A repeated epoch returns the previous measurement; an earlier epoch is an error.
if strTracker.bHasEpoch
    assert(dEpochSec >= strTracker.dLastEpochSec, 'SimulateStarTrackerAttitude:EpochOrder', ...
        'Epochs must not decrease.');
    if dEpochSec == strTracker.dLastEpochSec
        dMeasDCM_INfromST = strTracker.dLastMeasDCM_INfromST;
        return
    end
end

% Keep the last six true attitudes, ending at this epoch, for the causal motion fit.
dNumKept = min(numel(strTracker.dPastEpochSec), 5);
dPastEpochSec = [strTracker.dPastEpochSec(end - dNumKept + 1:end), dEpochSec];
dPastTrueDCM = cat(3, strTracker.dPastTrueDCM_INfromST(:, :, end - dNumKept + 1:end), dTrueDCM_INfromST);

% Take the rate and the field travel since the previous epoch from the selected motion source.
strMotion = struct('dOmegaST_RadPerSec', zeros(3, 1), 'dFieldTravelRad', 0, 'charSource', 'NONE', ...
                   'bSaturated', false, 'dPeakRateRadPerSec', 0);
dElapsedSec = 0;
if strTracker.bHasEpoch
    dElapsedSec = dEpochSec - strTracker.dLastEpochSec;
    dSampleSec = dPastEpochSec - dEpochSec;
    strFit = EvalSimulatedAttitudeMotion(strTracker.charMotionSource, dSampleSec, dPastTrueDCM, ...
        dSampleSec(end - 1:end), dFovHalfAngleRad=strTracker.strModel.dFovHalfAngleRad, ...
        dMaxSlewRateRadPerSec=strTracker.dMaxSlewRateRadPerSec, ...
        dMaxSlewAccelRadPerSec2=strTracker.dMaxSlewAccelRadPerSec2);
    strMotion.dOmegaST_RadPerSec = strFit.dOmegaS_RadPerSec(:, 2);
    strMotion.dFieldTravelRad = strFit.dFieldTravelRad(2);
    strMotion.charSource = strFit.charSource;
    strMotion.bSaturated = strFit.bSaturated(end);
    strMotion.dPeakRateRadPerSec = strFit.dPeakRateRadPerSec(end);
end
% Draw the step and jitter drivers of this attempt from the seed, the head and the attempt ID.
ui64AttemptId = strTracker.strState.ui64AttemptId + uint64(1);
[~, strDraw, dJitterUnit] = MakeStarTrackerDrivers(strTracker.ui32Seed, strTracker.strModel.ui32HeadId, ...
                                                   ui64AttemptId);

% Add the exposure jitter rate and its travel to the slew motion.
dJitterRateRadPerSec = zeros(3, 1);
if strTracker.bHasEpoch && strcmp(strTracker.charMotionSource, 'TRAPEZOID') && strTracker.bAddPointingJitter
    [dJitterRateRadPerSec, dJitterTravelRad] = EvalExposureJitter_(strTracker, dJitterUnit);
    strMotion.dOmegaST_RadPerSec = strMotion.dOmegaST_RadPerSec + dJitterRateRadPerSec;
    strMotion.dFieldTravelRad = strMotion.dFieldTravelRad + dJitterTravelRad;
end
dOmegaST_RadPerSec = strMotion.dOmegaST_RadPerSec;
dFieldTravelRad = strMotion.dFieldTravelRad;

% Count the whole interval as dwell in the selected regime.
dRegimeDwellSec = zeros(1, size(strTracker.strModel.dTauHL_Sec, 2));
dRegimeDwellSec(strTracker.ui32Regime) = dElapsedSec;

% Assemble the epoch record of StarTrackerStep and take one exposure.
strInput = struct( ...
    'dDCM_INfromST', dTrueDCM_INfromST, ...
    'dOmegaST_RadPerSec', dOmegaST_RadPerSec, ...
    'dExposureSec', strTracker.dExposureSec, ...
    'ui32StarCount', strTracker.ui32StarCount, ...
    'i64TagNs', int64(round(dEpochSec * 1e9)), ...
    'ui64AttemptId', ui64AttemptId, ...
    'ui32Regime', strTracker.ui32Regime, ...
    'dThermalRad', zeros(3, 1), ...
    'dFieldTravelRad', dFieldTravelRad, ...
    'dRegimeDwellSec', dRegimeDwellSec);
[strPacket, strNext, strTruth] = StarTrackerStep(strTracker.strModel, strTracker.strState, strInput, strDraw);

% Keep the state, the epoch and the diagnostics for the next call.
strTracker.strState = strNext;
strTracker.bHasEpoch = true;
strTracker.dLastEpochSec = dEpochSec;
strTracker.dLastTrueDCM_INfromST = dTrueDCM_INfromST;
strTracker.dLastMeasDCM_INfromST = strPacket.dDCM_INfromST;
strTracker.dLastOmegaST_RadPerSec = dOmegaST_RadPerSec;
strTracker.dLastFieldTravelRad = dFieldTravelRad;
strTracker.dPastEpochSec = dPastEpochSec;
strTracker.dPastTrueDCM_INfromST = dPastTrueDCM;
strTracker.charLastMotionSource = strMotion.charSource;
strTracker.bLastSlewSaturated = strMotion.bSaturated;
strTracker.dLastSlewPeakRateRadPerSec = strMotion.dPeakRateRadPerSec;
strTracker.dLastJitterRateRadPerSec = dJitterRateRadPerSec;
strTracker.ui32SlerpEpochCount = strTracker.ui32SlerpEpochCount + uint32(strcmp(strMotion.charSource, 'SLERP'));
strTracker.ui32SaturatedEpochCount = strTracker.ui32SaturatedEpochCount + uint32(strMotion.bSaturated);
strTracker.strLastPacket = strPacket;
strTracker.strLastTruth = strTruth;
dMeasDCM_INfromST = strPacket.dDCM_INfromST;
end

function strTracker = InitTracker_(options)
%% SIGNATURE
% strTracker = InitTracker_(options)
% -------------------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Resolve the profile, draw the run drivers and build the record of the first epoch call.
% -------------------------------------------------------------------------------------------------------------
%% INPUT
% options     Name-value settings of SimulateStarTrackerAttitude.
% -------------------------------------------------------------------------------------------------------------
%% OUTPUT
% strTracker  Record before the first exposure.
% -------------------------------------------------------------------------------------------------------------
%% CHANGELOG
% 15-12-2026  Pietro Califano, Claude (Opus 5.5)  Add the run initialization.
% -------------------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% SStarTrackerModel, MakeStarTrackerDrivers, InitStarTrackerState.
% -------------------------------------------------------------------------------------------------------------
arguments (Input)
    options (1,1) struct
end

arguments (Output)
    strTracker (1,1) struct
end

%% Function code

% The profile and the seed have no default.
assert(isfield(options, 'charProfile') && isfield(options, 'ui32Seed'), ...
    'SimulateStarTrackerAttitude:MissingSettings', 'Supply charProfile and ui32Seed.');

% The other profiles need calibration settings that this function does not take.
assert(ismember(options.charProfile, [EnumStarTrackerProfile.AA_STR_PSP_FULL, ...
                                      EnumStarTrackerProfile.AA_STR_PSP_ST1_ROLL, ...
                                      EnumStarTrackerProfile.WHITE]), ...
    'SimulateStarTrackerAttitude:Profile', ['The profile %s is not supported. Use AA_STR_PSP_FULL, ' ...
    'AA_STR_PSP_ST1_ROLL or WHITE, or set up SStarTrackerModel and call StarTrackerStep.'], ...
    options.charProfile);
bWhite = options.charProfile == EnumStarTrackerProfile.WHITE;
assert(bWhite == isfield(options, 'dWhiteSigmaRad'), 'SimulateStarTrackerAttitude:WhiteSigma', ...
    'Supply dWhiteSigmaRad for WHITE and only for WHITE.');

% Fill the optional settings.
strDefaults = struct('ui32HeadId', uint32(1), ...
                     'ui32CalibrationId', uint32(1), ...
                     'dAlignBoundRad', zeros(3, 1), ...
                     'ui32Regime', uint32(1), ...
                     'dExposureSec', 0.1, ...
                     'ui32StarCount', uint32(10), ...
                     'charMotionSource', 'TRAPEZOID', ...
                     'dMaxSlewRateRadPerSec', 25e-3 / 0.13, ...
                     'dMaxSlewAccelRadPerSec2', 2e-3 / 0.13, ...
                     'bAddPointingJitter', true, ...
                     'dJitterSigmaRad', 46 * pi / 648000, ...
                     'dJitterTimeConstSec', 2);
cellNames = fieldnames(strDefaults);
for idName = 1:numel(cellNames)
    if ~isfield(options, cellNames{idName})
        options.(cellNames{idName}) = strDefaults.(cellNames{idName});
    end
end

% Build the profile settings. WHITE takes the isotropic sigma.
objSettings = SStarTrackerModel(options.charProfile, options.ui32HeadId, options.ui32CalibrationId, ...
                                options.dAlignBoundRad);
if bWhite
    objSettings.dSigmaT_Rad = options.dWhiteSigmaRad * ones(3, 1);
end
strModel = objSettings.resolve();
assert(options.ui32Regime <= size(strModel.dSigmaT_Rad, 2), 'SimulateStarTrackerAttitude:Regime', ...
    'The regime exceeds the regime columns of the profile.');

% Draw the run drivers and start the state before the first exposure.
strInitial = MakeStarTrackerDrivers(options.ui32Seed, options.ui32HeadId, zeros(0, 1, 'uint64'));
strState = InitStarTrackerState(strModel, strInitial);

strTracker = struct( ...
    'strModel', strModel, ...
    'strState', strState, ...
    'ui32Seed', options.ui32Seed, ...
    'ui32Regime', options.ui32Regime, ...
    'dExposureSec', options.dExposureSec, ...
    'ui32StarCount', options.ui32StarCount, ...
    'charMotionSource', options.charMotionSource, ...
    'dMaxSlewRateRadPerSec', options.dMaxSlewRateRadPerSec, ...
    'dMaxSlewAccelRadPerSec2', options.dMaxSlewAccelRadPerSec2, ...
    'bAddPointingJitter', options.bAddPointingJitter, ...
    'dJitterSigmaRad', options.dJitterSigmaRad, ...
    'dJitterTimeConstSec', options.dJitterTimeConstSec, ...
    'bHasEpoch', false, ...
    'dLastEpochSec', 0, ...
    'dLastTrueDCM_INfromST', eye(3), ...
    'dLastMeasDCM_INfromST', eye(3), ...
    'dLastOmegaST_RadPerSec', zeros(3, 1), ...
    'dLastFieldTravelRad', 0, ...
    'dPastEpochSec', zeros(1, 0), ...
    'dPastTrueDCM_INfromST', zeros(3, 3, 0), ...
    'charLastMotionSource', 'NONE', ...
    'bLastSlewSaturated', false, ...
    'dLastSlewPeakRateRadPerSec', 0, ...
    'dLastJitterRateRadPerSec', zeros(3, 1), ...
    'ui32SlerpEpochCount', uint32(0), ...
    'ui32SaturatedEpochCount', uint32(0), ...
    'strLastPacket', struct(), ...
    'strLastTruth', struct());
end

function [dJitterRateRadPerSec, dJitterTravelRad] = EvalExposureJitter_(strTracker, dJitterUnit)
%% SIGNATURE
% [dJitterRateRadPerSec, dJitterTravelRad] = EvalExposureJitter_(strTracker, dJitterUnit)
% -------------------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Scale the standard normal jitter driver of one attempt to the mean rate over the exposure of a
% Gauss-Markov attitude error (Pugliatti et al. 2023, p. 22), per ST axis. Return also the field
% travel of the jitter rotation over the exposure.
% -------------------------------------------------------------------------------------------------------------
%% INPUT
% strTracker      Tracker record: strModel.dFovHalfAngleRad, dExposureSec, dJitterSigmaRad and
%                 dJitterTimeConstSec.
% dJitterUnit     [3x1] standard normal jitter driver of this attempt, from MakeStarTrackerDrivers.
% -------------------------------------------------------------------------------------------------------------
%% OUTPUT
% dJitterRateRadPerSec  [3x1] jitter rate in ST axes [rad/s].
% dJitterTravelRad      Field travel of the jitter rotation over the exposure [rad].
% -------------------------------------------------------------------------------------------------------------
%% CHANGELOG
% 15-12-2026  Pietro Califano, Claude (Opus 5.5)  Draw the Milani exposure jitter rate.
% -------------------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% EvalSimulatedAttitudeMotion, RotationVectorToDCM.
% -------------------------------------------------------------------------------------------------------------
arguments (Input)
    strTracker  (1,1) struct
    dJitterUnit (3,1) double
end

arguments (Output)
    dJitterRateRadPerSec (3,1) double
    dJitterTravelRad     (1,1) double
end

%% Function code

% Scale by the sigma of the Gauss-Markov increment over the exposure, divided by the exposure.
dExposureSec = strTracker.dExposureSec;
dIncrementSigmaRad = strTracker.dJitterSigmaRad * ...
    sqrt(2 * (1 - exp(-dExposureSec / strTracker.dJitterTimeConstSec)));
dJitterRateRadPerSec = dIncrementSigmaRad / dExposureSec * dJitterUnit;

% Measure the field travel of the constant jitter rate over the exposure.
dJitterDCM = RotationVectorToDCM(dJitterRateRadPerSec * dExposureSec);
strJitter = EvalSimulatedAttitudeMotion('SLERP', [0, dExposureSec], cat(3, eye(3), dJitterDCM), ...
    [0, dExposureSec], dFovHalfAngleRad=strTracker.strModel.dFovHalfAngleRad);
dJitterTravelRad = strJitter.dFieldTravelRad(2);
end
