function [dDCM_INfromB, dOmegaB, dAlphaB] = EvalTrapezoidSlew(strSlew, dTimeSec) %#codegen
%% SIGNATURE
% [dDCM_INfromB, dOmegaB, dAlphaB] = EvalTrapezoidSlew(strSlew, dTimeSec)
% -------------------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Evaluate the slew from BuildTrapezoidSlew at one epoch. Before dStartSec the attitude holds at
% dStartDCM, and from dEndSec on it holds at dEndDCM, with zero rate and acceleration.
% During the slew R_INfromB(t) = dStartDCM * Exp(skew(theta(t) * dAxisB)), so the body rate is
% thetadot * dAxisB and the body acceleration is thetaddot * dAxisB.
% Attitude and rate are continuous. The acceleration jumps at the phase changes; at each change
% it takes the value of the phase that starts there.
% -------------------------------------------------------------------------------------------------------------
%% INPUT
% strSlew        Slew record from BuildTrapezoidSlew.
% dTimeSec       Query epoch [s]. Epochs outside the slew return the holds.
% -------------------------------------------------------------------------------------------------------------
%% OUTPUT
% dDCM_INfromB   [3, 3] active rotation from body to inertial axes.
% dOmegaB        [3, 1] angular velocity of the body relative to inertial, in body axes [rad/s].
% dAlphaB        [3, 1] time derivative of dOmegaB, in body axes [rad/s^2].
% -------------------------------------------------------------------------------------------------------------
%% CHANGELOG
% 13-12-2026  Pietro Califano, Codex GPT-6  Evaluate the slew and its analytic derivatives.
% 13-12-2026  Pietro Califano, Claude Opus 5.5  Readability pass.
% -------------------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% RotationVectorToDCM.
% -------------------------------------------------------------------------------------------------------------

arguments (Input)
    strSlew  (1,1) struct
    dTimeSec (1,1) double {mustBeReal, mustBeFinite}
end

arguments (Output)
    dDCM_INfromB (3,3) double
    dOmegaB      (3,1) double
    dAlphaB      (3,1) double
end

%% Function code

% Return the holds before the start and from the end epoch on. They reproduce the supplied
% endpoint rotations exactly.
dOmegaB = zeros(3, 1);
dAlphaB = zeros(3, 1);
if dTimeSec < strSlew.dStartSec
    dDCM_INfromB = strSlew.dStartDCM;
    return
elseif dTimeSec >= strSlew.dEndSec
    dDCM_INfromB = strSlew.dEndDCM;
    return
end

% Evaluate the angle, rate and acceleration of the current phase: ramp up, coast or ramp down.
% The ramp-down branch measures the time left to the end, so the angle reaches dAngleRad there.
dElapsedSec = dTimeSec - strSlew.dStartSec;
dRampSec = strSlew.dRampSec;
dDecelStartSec = dRampSec + strSlew.dCoastSec;

if dElapsedSec < dRampSec
    dAccel = strSlew.dMaxAccel;
    dRate = dAccel*dElapsedSec;
    dAngle = 0.5*dElapsedSec*dRate;
elseif dElapsedSec < dDecelStartSec
    dAccel = 0;
    dRate = strSlew.dPeakRate;
    dAngle = dRate*(dElapsedSec - 0.5*dRampSec);
else
    dAccel = -strSlew.dMaxAccel;
    dRemainingSec = max(0, strSlew.dDurationSec - dElapsedSec);
    dRate = -dAccel*dRemainingSec;
    dAngle = strSlew.dAngleRad - 0.5*dRemainingSec*dRate;
end

% Apply the rotation on the right, about an axis fixed in body axes. The body rate and
% acceleration are then parallel to that axis.
dAxisB = strSlew.dAxisB;
dDCM_INfromB = strSlew.dStartDCM * RotationVectorToDCM(dAngle*dAxisB);
dOmegaB = dRate*dAxisB;
dAlphaB = dAccel*dAxisB;
end
