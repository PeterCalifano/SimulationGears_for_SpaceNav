function dSpan = AttitudeTimeSpan(dQueryValue, dBreaks, dFirst, dLast) %#codegen
%% SIGNATURE
% dSpan = AttitudeTimeSpan(dQueryValue, dBreaks, dFirst, dLast)
% -------------------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Find by binary search the largest index in [dFirst, dLast] whose break is not above the
% query. A query on an interior break gets the interval on its right. A query on the final
% break gets the last valid interval, dLast.
% -------------------------------------------------------------------------------------------------------------
%% INPUT
% dQueryValue     Query inside the supported intervals, in the units of dBreaks.
% dBreaks         [1, M] sorted interval boundaries (sample epochs or spline knots).
% dFirst, dLast   Inclusive range of valid interval start indices.
% -------------------------------------------------------------------------------------------------------------
%% OUTPUT
% dSpan           Start index of the selected interval.
% -------------------------------------------------------------------------------------------------------------
%% CHANGELOG
% 13-12-2026  Pietro Califano, Codex GPT-6  Add interval lookup for attitude trajectories.
% 13-12-2026  Pietro Califano, Claude Opus 5.5  Readability pass.
% -------------------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% [-]
% -------------------------------------------------------------------------------------------------------------

arguments (Input)
    dQueryValue (1,1) double
    dBreaks     (1,:) double
    dFirst      (1,1) double
    dLast       (1,1) double
end

arguments (Output)
    dSpan (1,1) double
end

%% Function code

% Shrink [dFirst, dLast] while keeping dBreaks(dFirst) <= dQueryValue. Rounding the midpoint
% up guarantees progress when the range has two entries.
while dFirst < dLast
    dMidIdx = floor((dFirst + dLast + 1)/2);
    if dQueryValue < dBreaks(dMidIdx)
        dLast = dMidIdx - 1;
    else
        dFirst = dMidIdx;
    end
end
dSpan = dFirst;
end
