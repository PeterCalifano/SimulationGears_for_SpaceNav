function [dOmegaB, dAlphaB] = AttitudeMrpBodyRates(dMrp, dMrpDot, dMrpDDot) %#codegen
%% SIGNATURE
% [dOmegaB, dAlphaB] = AttitudeMrpBodyRates(dMrp, dMrpDot, dMrpDDot)
% -------------------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Invert the MRP differential kinematics in a fixed chart to obtain body-axis rates.
% See Calaon and Schaub (2022), Eqs. (3)-(8), doi:10.2514/1.A35294.
% -------------------------------------------------------------------------------------------------------------
%% INPUT
% dMrp                 MRP of the active attitude relative to a fixed reference.
% dMrpDot, dMrpDDot    First and second time derivatives of dMrp.
% -------------------------------------------------------------------------------------------------------------
%% OUTPUT
% dOmegaB, dAlphaB     Angular velocity and acceleration in body axes.
% -------------------------------------------------------------------------------------------------------------
%% CHANGELOG
% 13-12-2026  Codex, GPT-6  Share analytic body rates between fitting and evaluation.
% -------------------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% AttitudeMrpMatrix.
% -------------------------------------------------------------------------------------------------------------

arguments (Input)
    dMrp     (3,1) double
    dMrpDot  (3,1) double
    dMrpDDot (3,1) double
end

arguments (Output)
    dOmegaB (3,1) double
    dAlphaB (3,1) double
end

%% Function code

% Invert B(sigma)*omega = 4*dsigma/dt and its differentiated form.
[dMatrixB, dMatrixBDot] = AttitudeMrpMatrix(dMrp, dMrpDot);
dInvOnePlusMrpSq = 1/(1 + dot(dMrp, dMrp));
dOmegaFromMrpDot = (4*dInvOnePlusMrpSq^2)*dMatrixB.';
dOmegaB = dOmegaFromMrpDot*dMrpDot;
dAlphaB = dOmegaFromMrpDot*(dMrpDDot - 0.25*dMatrixBDot*dOmegaB);
end
