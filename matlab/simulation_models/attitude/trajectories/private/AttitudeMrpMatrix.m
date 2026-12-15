function [dMatrixB, dMatrixBDot] = AttitudeMrpMatrix(dMrp, dMrpDot) %#codegen
%% SIGNATURE
% [dMatrixB, dMatrixBDot] = AttitudeMrpMatrix(dMrp, dMrpDot)
% -------------------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Form the MRP kinematic matrix and its derivative for the active right-increment convention.
% See Calaon and Schaub (2022), Eqs. (3)-(8), doi:10.2514/1.A35294.
% -------------------------------------------------------------------------------------------------------------
%% INPUT
% dMrp      MRP of the active attitude relative to a fixed reference.
% dMrpDot   Derivative with respect to the chosen parameter. Omit for the matrix alone.
% -------------------------------------------------------------------------------------------------------------
%% OUTPUT
% dMatrixB      Matrix satisfying 4*dMrpDot = dMatrixB*omega for the same parameter.
% dMatrixBDot   Derivative of dMatrixB with respect to that parameter.
% -------------------------------------------------------------------------------------------------------------
%% CHANGELOG
% 13-12-2026  Codex, GPT-6  Share MRP kinematics between local fitting and evaluation.
% -------------------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% skewSymm.
% -------------------------------------------------------------------------------------------------------------

arguments (Input)
    dMrp    (3,1) double
    dMrpDot (3,1) double = zeros(3,1)
end

arguments (Output)
    dMatrixB    (3,3) double
    dMatrixBDot (3,3) double
end

%% Function code
dMatrixB = (1 - dot(dMrp, dMrp))*eye(3) + 2*skewSymm(dMrp) + 2*(dMrp*dMrp.');
dMatrixBDot = -2*dot(dMrp, dMrpDot)*eye(3) + 2*skewSymm(dMrpDot) + ...
    2*(dMrp*dMrpDot.' + dMrpDot*dMrp.');
end
