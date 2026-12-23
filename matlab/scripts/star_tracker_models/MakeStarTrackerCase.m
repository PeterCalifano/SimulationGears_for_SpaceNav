function [objTracker, charLabel, cellAxisNames] = MakeStarTrackerCase(enumProfile, options)
%% SIGNATURE
% [objTracker, charLabel, cellAxisNames] = MakeStarTrackerCase(enumProfile, options)
% -------------------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Complete a star tracker profile of SStarTrackerModel with the values that its source does not give, and
% return its names for the figures. The added values are assumed: the decorrelation angles of the HYDRA
% profiles, the alignment residual of every profile and the sigma of the WHITE control. For another unit, set
% up an SStarTrackerModel with the CUSTOM profile and pass it to the analysis scripts.
% -------------------------------------------------------------------------------------------------------------
%% INPUT
% enumProfile                   EnumStarTrackerProfile member or its name.
% options.dDecorrAngleHL_mrad   [2x1] HFSE and LFSE decorrelation angles of the HYDRA profiles [mrad].
% options.dAlignBound_arcsec    [3x1] half-widths of the uniform alignment residual [arcsec].
% options.dWhiteSigma_arcsec    Sigma of the WHITE control on each axis [arcsec].
% -------------------------------------------------------------------------------------------------------------
%% OUTPUT
% objTracker                    SStarTrackerModel settings, ready to resolve (except CUSTOM).
% charLabel, cellAxisNames      Names of the tracker and of its three axes.
% -------------------------------------------------------------------------------------------------------------
%% CHANGELOG
% 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Add the tracker cases of the analysis scripts.
% 23-12-2026  Pietro Califano, Claude (Opus 5.6)  Select the profile with EnumStarTrackerProfile.
% -------------------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% SStarTrackerModel, EnumStarTrackerProfile.
% -------------------------------------------------------------------------------------------------------------
arguments (Input)
    enumProfile (1,1) EnumStarTrackerProfile
    options.dDecorrAngleHL_mrad (2,1) double {mustBePositive} = [1; 20]
    options.dAlignBound_arcsec  (3,1) double {mustBeNonnegative} = [2; 2; 6]
    options.dWhiteSigma_arcsec  (1,1) double {mustBePositive} = 5
end

arguments (Output)
    objTracker    (1,1) SStarTrackerModel
    charLabel     (1,:) char
    cellAxisNames (1,3) cell
end

%% Function code
dRadPerArcsec = pi / 648000;
bWhite = enumProfile == EnumStarTrackerProfile.WHITE;
objTracker = SStarTrackerModel(enumProfile, 1, 1, ~bWhite * options.dAlignBound_arcsec * dRadPerArcsec);
if bWhite
    objTracker.dSigmaT_Rad = options.dWhiteSigma_arcsec * dRadPerArcsec * ones(3, 1);
elseif startsWith(char(enumProfile), 'HYDRA_')
    objTracker.ui8CorrLaw = uint8(1);
    objTracker.dDecorrAngleHL_Rad = options.dDecorrAngleHL_mrad * 1e-3;
end

strLabels = struct( ...
    'HYDRA_SPOT6_SPECTRAL', 'HYDRA, one head', ...
    'HYDRA_SPOT6_FUSED', 'HYDRA, fused', ...
    'HYDRA_BASELINE_EOL', 'HYDRA, end of life', ...
    'AA_STR_PSP_FULL', 'AA-STR', ...
    'AA_STR_PSP_ST1_ROLL', 'AA-STR, roll only', ...
    'WHITE', 'White noise tracker', ...
    'CUSTOM', 'Custom tracker');
charLabel = strLabels.(char(enumProfile));
cellAxisNames = {'Cross-boresight X', 'Cross-boresight Y', 'Boresight roll'};
if enumProfile == EnumStarTrackerProfile.HYDRA_SPOT6_FUSED
    cellAxisNames = {'Satellite X', 'Satellite Y', 'Satellite Z'};
end
end
