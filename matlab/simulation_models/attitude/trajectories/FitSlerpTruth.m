function strSlerp = FitSlerpTruth(dTimeSec, dDCM_INfromB) %#codegen
%% SIGNATURE
% strSlerp = FitSlerpTruth(dTimeSec, dDCM_INfromB)
% -------------------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Prepare piecewise slerp between consecutive attitude samples, the simplest fallback truth
% (Shoemake (1985), Animating Rotation with Quaternion Curves, doi:10.1145/325165.325242).
% Each segment rotates along the shorter arc at a constant body rate about a fixed axis.
% Store the rotation vector of each segment so EvalSlerpTruth evaluates the exponential map
% directly. The rate is piecewise constant and jumps at the samples.
% -------------------------------------------------------------------------------------------------------------
%% INPUT
% dTimeSec       [1, N] sample epochs, N >= 2, strictly increasing [s].
% dDCM_INfromB   [3, 3, N] active rotations from body to inertial axes, one per epoch.
%                Each segment follows the shorter arc; at a half turn either sense is possible.
% -------------------------------------------------------------------------------------------------------------
%% OUTPUT
% strSlerp       Slerp record for EvalSlerpTruth, with fields:
%                dTimeSec       [1, N] sample epochs [s].
%                dDCM_INfromB   [3, 3, N] sample rotations, body to inertial.
%                dRotVec        [3, N-1] rotation vector of each segment, in body axes [rad].
% -------------------------------------------------------------------------------------------------------------
%% CHANGELOG
% 13-12-2026  Pietro Califano, Codex GPT-6  Prepare piecewise slerp truth trajectories.
% 13-12-2026  Pietro Califano, Claude Opus 5.5  Readability pass.
% -------------------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% ValidateDCM, AttitudeStepRotVec (private).
% -------------------------------------------------------------------------------------------------------------

arguments (Input)
    dTimeSec     (1,:) double {mustBeReal, mustBeFinite}
    dDCM_INfromB (3,3,:) double {mustBeReal, mustBeFinite}
end

arguments (Output)
    strSlerp (1,1) struct
end

%% Function code

% Check the sample count, the time grid and each rotation.
dNumSamples = numel(dTimeSec);
assert(dNumSamples >= 2 && size(dDCM_INfromB, 3) == dNumSamples, ...
    'FitSlerpTruth:Samples', 'Supply at least two epochs and one DCM per epoch.');

dIntervalSec = diff(dTimeSec);
assert(all(isfinite(dIntervalSec) & dIntervalSec > 0), 'FitSlerpTruth:TimeGrid', ...
    'Epochs must be strictly increasing with finite intervals.');

for dSample = 1:dNumSamples
    assert(ValidateDCM(dDCM_INfromB(:, :, dSample), 1e-10, false), ...
        'FitSlerpTruth:DCM', 'Each sample must be a proper rotation.');
end

% Precompute the rotation vector of each segment, so a query only finds its segment and
% evaluates one exponential. Reject segments whose constant rate overflows.
dRotVec = zeros(3, dNumSamples-1);
for dSegment = 1:dNumSamples-1
    dRotVec(:, dSegment) = AttitudeStepRotVec(dDCM_INfromB(:, :, dSegment), ...
        dDCM_INfromB(:, :, dSegment+1));
end
assert(all(isfinite(dRotVec./dIntervalSec), 'all'), 'FitSlerpTruth:Rate', ...
    'The time grid produced unrepresentable angular rates.');

strSlerp = struct( ...
    'dTimeSec', dTimeSec, ...
    'dDCM_INfromB', dDCM_INfromB, ...
    'dRotVec', dRotVec);
% Name the generated C struct type.
coder.cstructname(strSlerp, "SSimGearsSlerpTruth");
end
