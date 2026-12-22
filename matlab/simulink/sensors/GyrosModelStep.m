function [o_dMeasAngRate, dNewBiasValue] = GyrosModelStep(i_dTrueAngRate, i_dScaleFactor, ...
    i_dOrthogErrMatrix, i_dConfigMat_IMUfromSCB, i_dSigmaRRW, i_dSigmaARW, ...
    i_dPrevBiasValue, i_dSamplingTime) %#codegen
%% SIGNATURE
% [o_dMeasAngRate, dNewBiasValue] = GyrosModelStep(i_dTrueAngRate, i_dScaleFactor, i_dOrthogErrMatrix, ...
%     i_dConfigMat_IMUfromSCB, i_dSigmaRRW, i_dSigmaARW, i_dPrevBiasValue, i_dSamplingTime)
% -------------------------------------------------------------------------------------------------------------
%% DESCRIPTION
% One sample of the three-axis gyroscope model: bias random walk (rate random walk, RRW) and white rate noise
% (angle random walk, ARW) on the true angular rate seen through the scale factor, the axis misalignment and the
% mounting of the IMU:
%   b_k     = b_{k-1} + w_RRW,   w_RRW ~ N(0, K^2 Ts I),    K = i_dSigmaRRW
%   omega_m = (I + diag(i_dScaleFactor)) i_dOrthogErrMatrix i_dConfigMat_IMUfromSCB omega + b_k + w_ARW,
%             w_ARW ~ N(0, N^2 / Ts I),   N = i_dSigmaARW
% K and N are the random walk coefficients of an Allan deviation analysis [2]. The bias variance grows by K^2 per
% second, and the variance of the angle from the white rate noise by N^2 per second. The two-sided power spectral
% density of that noise is N^2, so a one-sided noise density has to be divided by sqrt(2).
% The noise follows the discrete-time gyro measurements of [1], with K = sigma_u and N = sigma_v. [1] adds the
% mean of the old and the new bias and a noise variance K^2 Ts / 12. This model adds the new bias: the bias is
% stepped before it is used, so the first sample already carries one RRW increment. Draws: RRW (three values),
% then ARW (three values), from the MATLAB global stream through mvnrnd; a zero coefficient draws nothing.
% GyrosModel.m delegates here and stays the entry point of the MATLAB Function block of GyrosModel.slx and of
% codegen_GyrosModel. GyrosModel.slx in the same folder shadows GyrosModel.m in MATLAB code (calls resolve to
% the Simulink model), so MATLAB callers use this function.
% REFERENCE:
% 1) Crassidis, Markley and Cheng, Survey of Nonlinear Attitude Estimation Methods, Journal of Guidance,
%    Control, and Dynamics 30(1), 2007 (gyro model and its discrete-time simulation)
% 2) IEEE Std 952, Specification Format Guide and Test Procedure for Single-Axis Interferometric Fiber Optic Gyros
% -------------------------------------------------------------------------------------------------------------
%% INPUT
% i_dTrueAngRate          (3,1) double true angular rate of the spacecraft body (SCB axes) [rad/s]
% i_dScaleFactor          (3,1) double scale-factor errors per IMU axis [-]
% i_dOrthogErrMatrix      (3,3) double axis misalignment (non-orthogonality) matrix [-]
% i_dConfigMat_IMUfromSCB (3,3) double rotation from SCB to IMU axes [-]
% i_dSigmaRRW             (1,1) double RRW coefficient K [(rad/s)/sqrt(s)]
% i_dSigmaARW             (1,1) double ARW coefficient N [rad/sqrt(s)]
% i_dPrevBiasValue        (3,1) double bias of the previous sample (IMU axes) [rad/s]
% i_dSamplingTime         (1,1) double sampling period Ts [s]
% -------------------------------------------------------------------------------------------------------------
%% OUTPUT
% o_dMeasAngRate          (3,1) double measured angular rate (IMU axes) [rad/s]
% dNewBiasValue           (3,1) double bias of this sample (IMU axes) [rad/s]
% -------------------------------------------------------------------------------------------------------------
%% CHANGELOG
% 20-06-2024  Pietro Califano               GyrosModel (PhD course Lab2).
% 29-10-2026  Pietro Califano, Claude Opus 5.5  Move the body of GyrosModel here unchanged, so that MATLAB code
%                                               can call the model.
% 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Take the noise inputs as random walk coefficients,
%                                               not variances, and scale the bias step with sqrt(Ts).
% -------------------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% mvnrnd (Statistics and Machine Learning Toolbox).
% -------------------------------------------------------------------------------------------------------------

arguments (Input)
    i_dTrueAngRate          (3,1) double
    i_dScaleFactor          (3,1) double
    i_dOrthogErrMatrix      (3,3) double
    i_dConfigMat_IMUfromSCB (3,3) double
    i_dSigmaRRW             (1,1) double
    i_dSigmaARW             (1,1) double
    i_dPrevBiasValue        (3,1) double
    i_dSamplingTime         (1,1) double
end 

% Variables declaration
dNoiseInputRRW = zeros(3, 1);
dNewBiasValue  = zeros(3, 1);
dNoiseInputARW = zeros(3, 1);
o_dMeasAngRate = zeros(3, 1);

% Simulate White noise and random walk bias values
dNoiseInputRRW(:) = mvnrnd([0; 0; 0], i_dSigmaRRW^2 * i_dSamplingTime * eye(3));
dNoiseInputARW(:) = mvnrnd([0; 0; 0], i_dSigmaARW^2 / i_dSamplingTime * eye(3));

dNewBiasValue(:) = i_dPrevBiasValue + dNoiseInputRRW;


% Rotate the true rate into the IMU axes, apply misalignment and scale factor, add bias and white noise
o_dMeasAngRate(:) = ((eye(3) + diag(i_dScaleFactor)) * (i_dOrthogErrMatrix * i_dConfigMat_IMUfromSCB) * ...
                     i_dTrueAngRate) + dNewBiasValue + dNoiseInputARW;

end
