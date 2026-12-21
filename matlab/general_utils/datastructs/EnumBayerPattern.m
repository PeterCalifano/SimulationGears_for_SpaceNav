classdef EnumBayerPattern < uint8
    %% DESCRIPTION
    % Colour filter tile of a Bayer detector. The name lists the 2-by-2 tile row by row from the
    % top-left pixel: GRBG has green and red in the top row, blue and green in the bottom row.
    % -------------------------------------------------------------------------------------------------------------
    %% CHANGELOG
    % 21-12-2026  Pietro Califano, Claude (Opus 5.5)  Replace the Bayer pattern text with an enum.
    % -------------------------------------------------------------------------------------------------------------
    %% ENUMERATIONS
    % NONE: no Bayer tile given.
    % GRBG, RGGB, GBRG, BGGR: the 2-by-2 tile, top row then bottom row.
    % -------------------------------------------------------------------------------------------------------------
    %% DEPENDENCIES
    % None.
    % -------------------------------------------------------------------------------------------------------------

    enumeration
        NONE (0)
        GRBG (1)
        RGGB (2)
        GBRG (3)
        BGGR (4)
    end
end
