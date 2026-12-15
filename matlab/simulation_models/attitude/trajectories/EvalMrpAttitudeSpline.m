function [dDCM_INfromB, dOmegaB, dAlphaB] = EvalMrpAttitudeSpline(strSpline, dTimeSec) %#codegen
%% SIGNATURE
% [dDCM_INfromB, dOmegaB, dAlphaB] = EvalMrpAttitudeSpline(strSpline, dTimeSec)
% -------------------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Evaluate the MRP spline from FitMrpAttitudeSpline and its analytic body angular velocity
% and acceleration. The attitude is R_INfromB = R_ref * R(sigma), and the body rate omega_B
% satisfies dR/dt = R * skew(omega_B). The rates come from the MRP kinematics
%   dsigma/dt = B(sigma) * omega_B / 4,   B = (1 - |sigma|^2)*I + 2*skew(sigma) + 2*sigma*sigma',
% inverted with B^-1 = B' / (1 + |sigma|^2)^2 (Schaub and Junkins, Analytical Mechanics of Space
% Systems; Calaon and Schaub (2022), Eqs. (3)-(8), doi:10.2514/1.A35294).
% Differentiating once more gives alpha_B = 4*B^-1 * (d2sigma/dt2 - dB/dt * omega_B / 4).
% The attitude is C2 in time, omega_B is C1 and alpha_B is continuous.
% Local quintic spans use the reference at the left sample. Cubic records with a single
% reference from earlier fits can also be evaluated.
% -------------------------------------------------------------------------------------------------------------
%% INPUT
% strSpline      Spline record from FitMrpAttitudeSpline.
% dTimeSec       Query epoch in [strSpline.dStartSec, strSpline.dEndSec] [s].
% -------------------------------------------------------------------------------------------------------------
%% OUTPUT
% dDCM_INfromB   [3, 3] active rotation from body to inertial axes.
% dOmegaB        [3, 1] angular velocity of the body relative to inertial, in body axes [rad/s].
% dAlphaB        [3, 1] time derivative of dOmegaB, in body axes [rad/s^2].
% -------------------------------------------------------------------------------------------------------------
%% CHANGELOG
% 13-12-2026  Pietro Califano, Codex GPT-6  Evaluate attitude and analytically differentiated rates.
% 13-12-2026  Pietro Califano, Claude Opus 5.5  Readability pass.
% 13-12-2026  Codex, GPT-6  Evaluate local quintic spans and preserve existing cubic records.
% -------------------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% Quat2DCM, AttitudeTimeSpan, AttitudeSplineBasis, AttitudeMrpBodyRates.
% -------------------------------------------------------------------------------------------------------------

arguments (Input)
    strSpline (1,1) struct
    dTimeSec  (1,1) double {mustBeReal, mustBeFinite}
end

arguments (Output)
    dDCM_INfromB (3,3) double
    dOmegaB      (3,1) double
    dAlphaB      (3,1) double
end

%% Function code

assert(dTimeSec >= strSpline.dStartSec && dTimeSec <= strSpline.dEndSec, ...
    'EvalMrpAttitudeSpline:TimeSupport', 'The query epoch is outside the fitted interval.');

if isfield(strSpline, 'dTimeSec')
    % Locate the chart in physical time. Each local span has six knots clamped to each end.
    dTimeGrid = strSpline.dTimeSec;
    dSpan = AttitudeTimeSpan(dTimeSec, dTimeGrid, 1, numel(dTimeGrid)-1);
    dDurationSec = dTimeGrid(dSpan+1) - dTimeGrid(dSpan);
    dParam = (dTimeSec - dTimeGrid(dSpan))/dDurationSec;
    dKnots = [zeros(1, 6), ones(1, 6)];
    dQuinticBasis = AttitudeSplineBasis(dKnots, 6, dParam, 5);
    dQuarticBasis = AttitudeSplineBasis(dKnots, 6, dParam, 4);
    dCubicBasis = AttitudeSplineBasis(dKnots, 6, dParam, 3);

    dRefDCM = strSpline.dRefDCM(:, :, dSpan);
    dMrp = strSpline.dControl(:, :, dSpan)*dQuinticBasis;
    dMrpDot = (strSpline.dControlD1(:, :, dSpan)*dQuarticBasis(1:5))/dDurationSec;
    dMrpDDot = ((strSpline.dControlD2(:, :, dSpan)*dCubicBasis(1:4))/dDurationSec)/dDurationSec;
else
    % Cubic records use the full trajectory duration and one common reference chart.
    % The derivative splines drop one and two knots at each end. The same span index
    % therefore gives their weights, and their control points start at column dSpan-3.
    dDurationSec = strSpline.dDurationSec;
    dParam = (dTimeSec - strSpline.dStartSec)/dDurationSec;
    dKnots = strSpline.dKnots;
    dSpan = AttitudeTimeSpan(dParam, dKnots, 4, size(strSpline.dControl, 2));
    dCubicBasis = AttitudeSplineBasis(dKnots, dSpan, dParam, 3);
    dQuadBasis = AttitudeSplineBasis(dKnots, dSpan, dParam, 2);
    dLinearBasis = AttitudeSplineBasis(dKnots, dSpan, dParam, 1);

    dRefDCM = strSpline.dRefDCM;
    dMrp = strSpline.dControl(:, dSpan-3:dSpan)*dCubicBasis(1:4);
    dMrpDot = (strSpline.dControlD1(:, dSpan-3:dSpan-1)*dQuadBasis(1:3))/dDurationSec;
    dMrpDDot = ((strSpline.dControlD2(:, dSpan-3:dSpan-2)* ...
        dLinearBasis(1:2))/dDurationSec)/dDurationSec;
end

% Invert the stereographic projection, q = [1 - |sigma|^2; 2*sigma]/(1 + |sigma|^2), and apply
% the chart reference on the left. Quat2DCM returns the passive DCM, hence the transpose.
dMrpSq = dot(dMrp, dMrp);
dInvOnePlusMrpSq = 1/(1 + dMrpSq);
dQuat = [2*dInvOnePlusMrpSq - 1; 2*dInvOnePlusMrpSq*dMrp];
dDCM_INfromB = dRefDCM * Quat2DCM(dQuat, false).';

% Invert the differential kinematics in the selected chart.
[dOmegaB, dAlphaB] = AttitudeMrpBodyRates(dMrp, dMrpDot, dMrpDDot);
assert(all(isfinite(dOmegaB)) && all(isfinite(dAlphaB)), ...
    'EvalMrpAttitudeSpline:Derivatives', 'The evaluated rates must be finite.');
end
