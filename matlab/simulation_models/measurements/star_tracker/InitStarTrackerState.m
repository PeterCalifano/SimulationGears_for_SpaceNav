function strState = InitStarTrackerState(strModel, strInitial) %#codegen
%% SIGNATURE
% strState = InitStarTrackerState(strModel, strInitial)
% -------------------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Initialize one star tracker head for one run. Fix the alignment residual from a signed uniform
% draw scaled by dAlignBoundRad per ST axis, so it is uniform on [-dAlignBoundRad, dAlignBoundRad]
% with variance dAlignBoundRad.^2/3. Keep the configured internal bias. Start the H and L latent
% states from standard normal draws, so the first epoch already has the stationary
% spatial-error variance.
% Attempt ID zero marks the state before the first exposure.
% -------------------------------------------------------------------------------------------------------------
%% INPUT
% strModel     Resolved SStarTrackerModel settings.
% strInitial   Recorded drivers, for example from MakeStarTrackerDrivers:
%              dAlignUnit [3x1] signed uniform draws on [-1, 1];
%              dHUnit, dLUnit [3x1] standard normal draws.
% -------------------------------------------------------------------------------------------------------------
%% OUTPUT
% strState     Checkpointable state: ui32HeadId, ui32CalibrationId, ui64AttemptId (0),
%              i64EffectiveNs (0) [ns], dAlignRad and dBiasST_Rad [3x1] fixed rotation vectors
%              in ST axes [rad], dHUnit and dLUnit [3x1] unit-variance latent states.
% -------------------------------------------------------------------------------------------------------------
%% CHANGELOG
% 13-12-2026  Pietro Califano, Codex GPT-6  Add explicit state initialization.
% 13-12-2026  Pietro Califano, Claude Opus 5.5  Readability pass.
% -------------------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% SStarTrackerModel (resolved settings).
% -------------------------------------------------------------------------------------------------------------
arguments (Input)
    strModel   (1,1) struct
    strInitial (1,1) struct
end

arguments (Output)
    strState (1,1) struct
end

%% Function code

% Check the recorded drivers before fixing the alignment for this run.
validateattributes(strInitial.dAlignUnit, {'double'}, ...
    {'size', [3, 1], 'real', 'finite', '>=', -1, '<=', 1});
validateattributes(strInitial.dHUnit, {'double'}, {'size', [3, 1], 'real', 'finite'});
validateattributes(strInitial.dLUnit, {'double'}, {'size', [3, 1], 'real', 'finite'});

% Scale the unit alignment draw by the calibrated bounds and store the fixed terms.
strState = struct( ...
    'ui32HeadId', strModel.ui32HeadId, ...
    'ui32CalibrationId', strModel.ui32CalibrationId, ...
    'ui64AttemptId', uint64(0), ...
    'i64EffectiveNs', int64(0), ...
    'dAlignRad', strModel.dAlignBoundRad .* strInitial.dAlignUnit, ...
    'dBiasST_Rad', strModel.dBiasST_Rad, ...
    'dHUnit', strInitial.dHUnit, ...
    'dLUnit', strInitial.dLUnit);
% Name the generated C struct type.
coder.cstructname(strState, "SSimGearsStarTrackerState");
end
