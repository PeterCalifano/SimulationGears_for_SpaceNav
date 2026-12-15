function MustBeStarFovHalfAngle(dFovHalfAngleRad)
%% SIGNATURE
% MustBeStarFovHalfAngle(dFovHalfAngleRad)
% -------------------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Require a finite cone half-angle from zero to pi radians. Zero also represents an unset field.
% -------------------------------------------------------------------------------------------------------------
%% INPUT
% dFovHalfAngleRad   Circular field-of-view cone half-angle [rad].
% -------------------------------------------------------------------------------------------------------------
%% OUTPUT
% None. Invalid input raises a validation error.
% -------------------------------------------------------------------------------------------------------------
%% CHANGELOG
% 13-12-2026  Codex, GPT-6  Share the half-angle bounds between the model and motion helper.
% -------------------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% [-]
% -------------------------------------------------------------------------------------------------------------
arguments (Input)
    dFovHalfAngleRad (1,1) double {mustBeReal, mustBeFinite, mustBeNonnegative}
end

%% Function code
mustBeLessThanOrEqual(dFovHalfAngleRad, pi);
end
