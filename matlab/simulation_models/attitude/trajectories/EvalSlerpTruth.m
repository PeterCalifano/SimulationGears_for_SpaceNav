function [dDCM_INfromB, dOmegaB] = EvalSlerpTruth(strSlerp, dTimeSec) %#codegen
%% SIGNATURE
% [dDCM_INfromB, dOmegaB] = EvalSlerpTruth(strSlerp, dTimeSec)
% -------------------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Evaluate piecewise slerp from FitSlerpTruth at one epoch. On segment k,
% R_INfromB(t) = R_k * Exp(skew(phi_k * (t - t_k)/(t_(k+1) - t_k))), so the body rate is the
% constant phi_k/(t_(k+1) - t_k). At an interior sample the rate is that of the outgoing segment;
% at the last sample it is that of the incoming segment. The rate can jump at the samples.
% -------------------------------------------------------------------------------------------------------------
%% INPUT
% strSlerp       Slerp record from FitSlerpTruth.
% dTimeSec       Query epoch in [first, last] sample epoch [s].
% -------------------------------------------------------------------------------------------------------------
%% OUTPUT
% dDCM_INfromB   [3, 3] active rotation from body to inertial axes.
% dOmegaB        [3, 1] body angular velocity of the selected segment, in body axes [rad/s].
% -------------------------------------------------------------------------------------------------------------
%% CHANGELOG
% 13-12-2026  Pietro Califano, Codex GPT-6  Evaluate slerp with its analytic segment rate.
% 13-12-2026  Pietro Califano, Claude Opus 5.5  Readability pass.
% -------------------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% RotationVectorToDCM, AttitudeTimeSpan (private).
% -------------------------------------------------------------------------------------------------------------

arguments (Input)
    strSlerp (1,1) struct
    dTimeSec (1,1) double {mustBeReal, mustBeFinite}
end

arguments (Output)
    dDCM_INfromB (3,3) double
    dOmegaB      (3,1) double
end

%% Function code

% Find the segment that contains the query and its constant body rate.
dSampleSec = strSlerp.dTimeSec;
assert(dTimeSec >= dSampleSec(1) && dTimeSec <= dSampleSec(end), ...
    'EvalSlerpTruth:TimeSupport', 'The query epoch is outside the sample interval.');
dSegment = AttitudeTimeSpan(dTimeSec, dSampleSec, 1, numel(dSampleSec)-1);
dSegmentSec = dSampleSec(dSegment+1) - dSampleSec(dSegment);
dRotVec = strSlerp.dRotVec(:, dSegment);
dOmegaB = dRotVec/dSegmentSec;

% Return the last sample exactly at the final epoch. Elsewhere use the same exponential path
% that defines the rate.
if dTimeSec == dSampleSec(end)
    dDCM_INfromB = strSlerp.dDCM_INfromB(:, :, end);
else
    dFraction = (dTimeSec - dSampleSec(dSegment))/dSegmentSec;
    dDCM_INfromB = strSlerp.dDCM_INfromB(:, :, dSegment) * ...
        RotationVectorToDCM(dFraction*dRotVec);
end
end
