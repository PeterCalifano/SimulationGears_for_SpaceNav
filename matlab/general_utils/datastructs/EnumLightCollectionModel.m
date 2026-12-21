classdef EnumLightCollectionModel < uint8
    %% DESCRIPTION
    % How the camera optics collect light across the field of view.
    % -------------------------------------------------------------------------------------------------------------
    %% CHANGELOG
    % 21-12-2026  Pietro Califano, Claude (Opus 5.5)  Replace the light-collection model text with an enum.
    % -------------------------------------------------------------------------------------------------------------
    %% ENUMERATIONS
    % NONE: no model given.
    % IDEAL_COSINE_FOURTH: ideal lens; the irradiance falls off with the fourth power of the cosine of the
    %                      field angle.
    % PARAXIAL: no field falloff; use it when the measured response already includes the vignetting.
    % -------------------------------------------------------------------------------------------------------------
    %% DEPENDENCIES
    % None.
    % -------------------------------------------------------------------------------------------------------------

    enumeration
        NONE (0)
        IDEAL_COSINE_FOURTH (1)
        PARAXIAL (2)
    end
end
