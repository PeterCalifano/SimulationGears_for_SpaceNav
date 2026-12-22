function strErrors = RunStarTrackerStepLoop(strModel, dStep_s, dOmegaST_radPerSec, options)
%% SIGNATURE
% strErrors = RunStarTrackerStepLoop(strModel, dStep_s, dOmegaST_radPerSec, options)
% -------------------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Call StarTrackerStep at every epoch of a known motion, for several independent runs, and collect the error
% parts that it returns. The function has no error model of its own. Each run has its own random streams and
% initial field errors. The errors do not depend on the attitude, so the truth attitude is the identity. The
% fixed errors do not enter the output.
% SimulateStarTrackerAttitude is the entry point for a simulator. It takes one epoch per call, estimates the
% motion from the attitudes and accepts the AA-STR and WHITE profiles only.
% -------------------------------------------------------------------------------------------------------------
%% INPUT
% strModel                   Resolved SStarTrackerModel settings.
% dStep_s                    Measurement interval [s].
% dOmegaST_radPerSec         [3xN] angular rate in tracker axes [rad/s].
% options.dFieldTravel_rad   [1xN] field travel since the previous epoch [rad]. The first value is not used.
%                            Default: transverse rate times the interval, for a constant rate.
% options.ui32Regime         [1xN] or scalar regime column (default 1). The interval before an epoch counts
%                            as dwell in the regime of that epoch.
% options.dNumRuns           Number of independent runs R (default 1).
% options.ui32Seed           Seed of the random streams (default 1).
% -------------------------------------------------------------------------------------------------------------
%% OUTPUT
% strErrors             dParts_arcsec [4xNx3xR]: white noise, HFSE, LFSE and their sum, per epoch, axis XYZ
%                       and run. dSigma_arcsec [3xN]: declared 1-sigma of the sum.
% -------------------------------------------------------------------------------------------------------------
%% CHANGELOG
% 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Add the epoch loop of the analysis scripts.
% -------------------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% MakeStarTrackerDrivers, InitStarTrackerState, StarTrackerStep.
% -------------------------------------------------------------------------------------------------------------
arguments (Input)
    strModel           (1,1) struct
    dStep_s            (1,1) double {mustBePositive}
    dOmegaST_radPerSec (3,:) double
    options.dFieldTravel_rad (1,:) double {mustBeNonnegative} = vecnorm(dOmegaST_radPerSec(1:2, :)) * dStep_s
    options.ui32Regime (1,:) uint32 {mustBePositive} = uint32(1)
    options.dNumRuns   (1,1) double {mustBeInteger, mustBePositive} = 1
    options.ui32Seed   (1,1) uint32 = uint32(1)
end

arguments (Output)
    strErrors (1,1) struct
end

%% Function code
dNumEpochs = size(dOmegaST_radPerSec, 2);
dFieldTravel_rad = options.dFieldTravel_rad;
dFieldTravel_rad(1) = 0;
ui32Regime = repmat(options.ui32Regime, 1, dNumEpochs / numel(options.ui32Regime));
dParts_rad = zeros(4, dNumEpochs, 3, options.dNumRuns);
dSigma_rad = zeros(3, dNumEpochs);
i64TagNs = int64(round((0:dNumEpochs - 1) * dStep_s * 1e9));
strInput = struct( ...
    'dDCM_INfromST', eye(3), ...
    'dExposureSec', 0.1, ...
    'ui32StarCount', uint32(10), ...
    'dThermalRad', zeros(3, 1));

for dRun = 1:options.dNumRuns
    % The driver streams of different head IDs are independent. Use one head ID per run.
    [strInitial, strDraws] = MakeStarTrackerDrivers(options.ui32Seed, uint32(dRun), uint64(1:dNumEpochs));
    strState = InitStarTrackerState(strModel, strInitial);
    for dEpoch = 1:dNumEpochs
        strInput.dOmegaST_RadPerSec = dOmegaST_radPerSec(:, dEpoch);
        strInput.i64TagNs = i64TagNs(dEpoch);
        strInput.ui64AttemptId = uint64(dEpoch);
        strInput.ui32Regime = ui32Regime(dEpoch);
        strInput.dFieldTravelRad = dFieldTravel_rad(dEpoch);
        strInput.dRegimeDwellSec = zeros(1, size(strModel.dTauHL_Sec, 2));
        if strModel.ui8CorrLaw == 2 && dEpoch > 1
            strInput.dRegimeDwellSec(ui32Regime(dEpoch)) = double(diff(i64TagNs(dEpoch-1:dEpoch))) * 1e-9;
        end
        [strPacket, strState, strTruth] = StarTrackerStep(strModel, strState, strInput, strDraws(dEpoch));
        dParts_rad(1:3, dEpoch, :, dRun) = [strTruth.dWhiteRad, strTruth.dHighRad, strTruth.dLowRad].';
        dSigma_rad(:, dEpoch) = sqrt(diag(strPacket.dCovST_Rad2));
    end
end
dParts_rad(4, :, :, :) = sum(dParts_rad(1:3, :, :, :), 1);
strErrors = struct( ...
    'dParts_arcsec', dParts_rad * 648000 / pi, ...
    'dSigma_arcsec', dSigma_rad * 648000 / pi);
end
