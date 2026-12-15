function strSlew = BuildTrapezoidSlew(dStartDCM, dEndDCM, dStartSec, dMaxRate, dMaxAccel, dRequiredDuration) %#codegen
%% SIGNATURE
% strSlew = BuildTrapezoidSlew(dStartDCM, dEndDCM, dStartSec, dMaxRate, dMaxAccel, dRequiredDuration)
% -------------------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Plan a rest-to-rest slew about a fixed eigenaxis from dStartDCM to dEndDCM along the shorter
% arc. The slew angle follows a trapezoidal rate profile: constant acceleration dMaxAccel up to
% the peak rate, a coast at dMaxRate, then constant deceleration to rest. When the angle is at
% most dMaxRate^2/dMaxAccel, the coast is dropped and the peak rate is sqrt(angle*dMaxAccel)
% (triangular profile). The time scaling is that of Lynch and Park, Modern Robotics (2017),
% Sec. 9.2.
% With dRequiredDuration > 0 the slew takes exactly dRequiredDuration (duration-constrained mode). The ramps
% keep the acceleration dMaxAccel and the coast rate w is the lowest that covers the angle in time.
% Ramps of w/a and a coast of T - 2*w/a cover theta = w*(T - w/a), so w^2 - a*T*w + a*theta = 0.
% The smaller root, written without cancellation, is
%   w = (a*T - sqrt(a^2*T^2 - 4*a*theta))/2 = 2*theta/(T + sqrt(T^2 - 4*theta/a)).
% The root is real only for theta <= a*T^2/4 (triangular profile at the bound). Lynch and Park
% (2017), Sec. 9.2.2.2, give this relation for a unit path with given a and T. The slew fits in
% dRequiredDuration exactly when the minimum-time slew is not longer. Otherwise the record keeps the
% minimum-time slew at the limits, which ends after the required epoch, and sets bSaturated.
% If a roundoff-sized angle (up to 8*eps rad) ends at the starting epoch after rounding,
% return a hold at the start attitude.
% -------------------------------------------------------------------------------------------------------------
%% INPUT
% dStartDCM, dEndDCM   [3, 3] active endpoint rotations from body to inertial axes.
% dStartSec            Slew start epoch [s].
% dMaxRate             Positive angular rate limit [rad/s].
% dMaxAccel            Positive angular acceleration limit [rad/s^2].
% dRequiredDuration         Required slew duration [s]; 0 (default) plans the minimum-time slew.
% -------------------------------------------------------------------------------------------------------------
%% OUTPUT
% strSlew              Slew record for EvalTrapezoidSlew, with fields:
%                      dStartDCM, dEndDCM    [3, 3] endpoint rotations, body to inertial.
%                      dStartSec, dEndSec    Slew start and end epochs [s].
%                      dRampSec              Duration of each acceleration ramp [s].
%                      dCoastSec             Duration of the coast, zero if triangular [s].
%                      dDurationSec          2*dRampSec + dCoastSec [s].
%                      dAngleRad             Slew angle in [0, pi] [rad].
%                      dAxisB                [3, 1] unit eigenaxis in start body axes; zero
%                                            for a zero angle.
%                      dPeakRate             Peak angular rate [rad/s].
%                      dMaxAccel             Ramp acceleration magnitude [rad/s^2].
%                      bSaturated            True when dRequiredDuration > 0 is shorter than the
%                                            minimum-time slew at the limits.
% -------------------------------------------------------------------------------------------------------------
%% CHANGELOG
% 13-12-2026  Pietro Califano, Codex GPT-6  Build the bounded eigenaxis slew time law.
% 13-12-2026  Pietro Califano, Claude Opus 5.5  Readability pass.
% 13-12-2026  Codex, GPT-6  Hold roundoff-sized slews below epoch resolution.
% 15-12-2026  Pietro Califano, Claude (Opus 5.5)  Add the duration-constrained mode.
% -------------------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% ValidateDCM, AttitudeStepRotVec (private).
% -------------------------------------------------------------------------------------------------------------

arguments (Input)
    dStartDCM (3,3) double {mustBeReal, mustBeFinite}
    dEndDCM   (3,3) double {mustBeReal, mustBeFinite}
    dStartSec (1,1) double {mustBeReal, mustBeFinite}
    dMaxRate  (1,1) double {mustBeReal, mustBeFinite, mustBePositive}
    dMaxAccel (1,1) double {mustBeReal, mustBeFinite, mustBePositive}
    dRequiredDuration (1,1) double {mustBeReal, mustBeFinite, mustBeNonnegative} = 0
end

arguments (Output)
    strSlew (1,1) struct
end

%% Function code

% Check both endpoints and get the shorter-arc rotation vector in start body axes.
assert(ValidateDCM(dStartDCM, 1e-10, false) && ValidateDCM(dEndDCM, 1e-10, false), ...
    'BuildTrapezoidSlew:DCM', 'Both endpoint attitudes must be proper rotations.');
dRotVec = AttitudeStepRotVec(dStartDCM, dEndDCM);
dAngleRad = norm(dRotVec);

% Size the profile. Ramping up to a peak rate w and back down covers an angle w^2/a. If the
% angle needs a peak above dMaxRate, cap the peak and coast at dMaxRate for the rest.
dAxisB = zeros(3, 1);
dPeakRate = 0;
dRampSec = 0;
dCoastSec = 0;

if dAngleRad > 0
    dAxisB = dRotVec/dAngleRad;
    dTriangleRate = sqrt(dAngleRad)*sqrt(dMaxAccel);
    dPeakRate = min(dTriangleRate, dMaxRate);
    dRampSec = dPeakRate/dMaxAccel;
    if dMaxRate < dTriangleRate
        dCoastSec = max(0, dAngleRad/dPeakRate - dRampSec);
    end
end

% Stretch the slew to the required duration when the minimum-time slew fits in it, up to roundoff
% at the triangular bound. The coast rate is the smaller root above; the coast takes the rest.
bSaturated = false;
if dRequiredDuration > 0
    bSaturated = 2*dRampSec + dCoastSec > dRequiredDuration + 8*eps(dRequiredDuration);
    if ~bSaturated && dAngleRad > 0
        dRootArg = max(0, dRequiredDuration^2 - 4*dAngleRad/dMaxAccel);
        dPeakRate = 2*dAngleRad/(dRequiredDuration + sqrt(dRootArg));
        dRampSec = dPeakRate/dMaxAccel;
        dCoastSec = max(0, dRequiredDuration - 2*dRampSec);
    end
end

% Collapse an unresolvable roundoff-sized turn to one attitude and zero motion. A genuine slew
% still requires a representable end epoch.
dDurationSec = 2*dRampSec + dCoastSec;
if dRequiredDuration > 0 && ~bSaturated
    dDurationSec = dRequiredDuration;
end
dEndSec = dStartSec + dDurationSec;
if dEndSec == dStartSec && dAngleRad <= 8*eps
    dEndDCM = dStartDCM;
    dAngleRad = 0;
    dAxisB(:) = 0;
    dPeakRate = 0;
    dRampSec = 0;
    dCoastSec = 0;
    dDurationSec = 0;
end
assert(isfinite(dEndSec) && (dAngleRad == 0 || (dRampSec > 0 && dEndSec > dStartSec)), ...
    'BuildTrapezoidSlew:Timing', 'The slew timing is outside the representable epoch range.');

strSlew = struct( ...
    'dStartDCM', dStartDCM, ...
    'dEndDCM', dEndDCM, ...
    'dStartSec', dStartSec, ...
    'dEndSec', dEndSec, ...
    'dRampSec', dRampSec, ...
    'dCoastSec', dCoastSec, ...
    'dDurationSec', dDurationSec, ...
    'dAngleRad', dAngleRad, ...
    'dAxisB', dAxisB, ...
    'dPeakRate', dPeakRate, ...
    'dMaxAccel', dMaxAccel, ...
    'bSaturated', bSaturated);
% Name the generated C struct type.
coder.cstructname(strSlew, "SSimGearsTrapezoidSlew");
end
