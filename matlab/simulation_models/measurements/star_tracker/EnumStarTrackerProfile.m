classdef EnumStarTrackerProfile < uint8
    %% DESCRIPTION
    % Error profile of a star tracker. SStarTrackerModel gives the values of each profile and their sources.
    % The names also convert from text, for example in a function argument or a property of this type.
    % -------------------------------------------------------------------------------------------------------------
    %% ENUMERATIONS
    % HYDRA_SPOT6_SPECTRAL: HYDRA, one head.
    % HYDRA_SPOT6_FUSED: HYDRA, three heads fused, in satellite axes.
    % HYDRA_BASELINE_EOL: HYDRA, end of life.
    % AA_STR_PSP_ST1_ROLL: AA-STR, errors about the boresight only.
    % AA_STR_PSP_FULL: AA-STR, errors on all axes.
    % WHITE: isotropic white noise with the sigma of the caller.
    % CUSTOM: calibration of the caller.
    % -------------------------------------------------------------------------------------------------------------
    %% CHANGELOG
    % 23-12-2026  Pietro Califano, Claude (Opus 5.6)  Add the star tracker profiles.
    % -------------------------------------------------------------------------------------------------------------
    %% DEPENDENCIES
    % [-]
    % -------------------------------------------------------------------------------------------------------------

    enumeration
        HYDRA_SPOT6_SPECTRAL (0)
        HYDRA_SPOT6_FUSED    (1)
        HYDRA_BASELINE_EOL   (2)
        AA_STR_PSP_ST1_ROLL  (3)
        AA_STR_PSP_FULL      (4)
        WHITE                (5)
        CUSTOM               (6)
    end
end
