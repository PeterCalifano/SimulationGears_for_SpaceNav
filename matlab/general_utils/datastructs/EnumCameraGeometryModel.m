classdef EnumCameraGeometryModel < uint8
    %% DESCRIPTION
    % Projection model of a camera profile geometry.
    % -------------------------------------------------------------------------------------------------------------
    %% CHANGELOG
    % 21-12-2026  Pietro Califano, Claude (Opus 5.5)  Replace the camera profile geometry model text with an enum.
    % -------------------------------------------------------------------------------------------------------------
    %% ENUMERATIONS
    % PINHOLE: ideal pinhole projection without lens distortion.
    % -------------------------------------------------------------------------------------------------------------
    %% DEPENDENCIES
    % None.
    % -------------------------------------------------------------------------------------------------------------

    enumeration
        PINHOLE (1)
    end
end
