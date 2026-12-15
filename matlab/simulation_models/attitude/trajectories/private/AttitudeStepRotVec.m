function dRotVec = AttitudeStepRotVec(dStartDCM, dEndDCM) %#codegen
%% SIGNATURE
% dRotVec = AttitudeStepRotVec(dStartDCM, dEndDCM)
% -------------------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Return the rotation vector phi of the shorter rotation from dStartDCM to dEndDCM, applied on
% the right: dEndDCM = dStartDCM * Exp(skew(phi)), with |phi| <= pi. The angle uses
% 2*atan2(|q_v|, q_s), which stays accurate for small angles and near a half turn. At a half
% turn both directions are equally short; DCM2quat then fixes the sign of the axis.
% -------------------------------------------------------------------------------------------------------------
%% INPUT
% dStartDCM, dEndDCM   [3, 3] validated active rotations from body to inertial axes.
% -------------------------------------------------------------------------------------------------------------
%% OUTPUT
% dRotVec              [3, 1] rotation vector phi in start body axes [rad].
% -------------------------------------------------------------------------------------------------------------
%% CHANGELOG
% 13-12-2026  Pietro Califano, Codex GPT-6  Add shared rotation-vector construction.
% 13-12-2026  Pietro Califano, Claude Opus 5.5  Readability pass.
% -------------------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% DCM2quat.
% -------------------------------------------------------------------------------------------------------------

arguments (Input)
    dStartDCM (3,3) double
    dEndDCM   (3,3) double
end

arguments (Output)
    dRotVec (3,1) double
end

%% Function code

% Form the relative rotation in start body axes and its quaternion. DCM2quat expects the
% passive DCM, hence the transpose. A nonnegative scalar part selects the shorter arc.
dRelativeDCM = dStartDCM.' * dEndDCM;
dQuat = DCM2quat(dRelativeDCM.', false);
if dQuat(1) < 0
    dQuat = -dQuat;
end

% Convert the quaternion to a rotation vector. The identity gives the zero vector.
dQuatVec = dQuat(2:4);
dSinHalfAngle = norm(dQuatVec);
dRotVec = zeros(3, 1);
if dSinHalfAngle > 0
    dRotVec = (2*atan2(dSinHalfAngle, dQuat(1))) * (dQuatVec/dSinHalfAngle);
end
end
