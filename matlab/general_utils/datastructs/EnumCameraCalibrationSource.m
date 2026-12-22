classdef EnumCameraCalibrationSource < uint8
    %% DESCRIPTION
    % Measured calibration that supplies a camera profile item: the flat field, the quantum
    % efficiency or the optics transmittance.
    % -------------------------------------------------------------------------------------------------------------
    %% CHANGELOG
    % 21-12-2026  Pietro Califano, Claude (Opus 5.5)  Replace the camera profile calibration text with an enum.
    % 21-12-2026  Pietro Califano, Claude (Opus 5.5)  Name the measured calibration generically.
    % -------------------------------------------------------------------------------------------------------------
    %% ENUMERATIONS
    % NONE:     no measured calibration. A flat field of NONE is uniform (one at every pixel).
    % MEASURED: measured camera data read from COSMICA_CAMERA_CAL_DIR: flats and a spectral response
    %           measured through the lens, which includes the optics transmittance.
    % -------------------------------------------------------------------------------------------------------------
    %% DEPENDENCIES
    % None.
    % -------------------------------------------------------------------------------------------------------------

    enumeration
        NONE (0)
        MEASURED (1)
    end
end
