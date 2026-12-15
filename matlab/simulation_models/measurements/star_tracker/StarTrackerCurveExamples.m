function strExamples = StarTrackerCurveExamples()
%% SIGNATURE
% strExamples = StarTrackerCurveExamples()
% -------------------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Return labelled example calibration data from star trackers other than HYDRA. HYDRA settings
% do not use these curves. Keep the aggregate rate example and the count sensitivity separate.
% The rate table gives a total error that may already include count effects (gtsam-space-nav
% doc/developments/star_tracker_error_model_proposal.md, Sec. 2, "Rate, star count and
% quality"). Each record carries its source and a URL to the cited page.
% -------------------------------------------------------------------------------------------------------------
%% INPUT
% None.
% -------------------------------------------------------------------------------------------------------------
%% OUTPUT
% strExamples.strPst3s   PST3S-H5 published 3-sigma pointing and roll errors [arcsec] at three
%                        rates [rad/s] (TY-Space TYS-PST3S-H5-IDS, p. 1).
% strExamples.strCount   XYZ star-count gains sampled from the ICESat HD-1003 pointing
%                        approximation (NASA/TM-2013-208641 Vol. 10, Eq. (3.13)).
% -------------------------------------------------------------------------------------------------------------
%% CHANGELOG
% 13-12-2026  Pietro Califano, Codex GPT-6  Record labelled rate and count examples.
% 13-12-2026  Pietro Califano, Claude Opus 5.5  Readability pass.
% -------------------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% [-]
% -------------------------------------------------------------------------------------------------------------
arguments (Input)
end

arguments (Output)
    strExamples (1,1) struct
end

%% Function code

% Copy the PST3S-H5 dynamic performance table. The sheet gives one speed coordinate and no
% split of pointing error into X and Y, so use these values as aggregate specifications of
% that unit only.
strPst3s = struct( ...
    'charLabel', 'PST3S-H5 aggregate rate example from another unit; not HYDRA', ...
    'charSource', 'TY-Space TYS-PST3S-H5-IDS, p. 1, Dynamic Performance', ...
    'charSourceUrl', 'https://www.ty-space.net/wp-content/uploads/2026/ids/PST3S-H5-1-IDS.pdf#page=2', ...
    'dRateKnots_RadPerSec', deg2rad([0.1, 0.5, 1.0]), ...
    'dPointing3SigmaArcsec', [3, 5, 10], ...
    'dRoll3SigmaArcsec', [30, 50, 100]);

% Sample the ICESat HD-1003 relation sigma_pointing = sigma_star/sqrt(N) at four and nine
% stars, relative to a hypothetical one-star root. It assumes stars of equal quality. Apply
% it to X and Y only; the roll gain is unity.
dCountKnots = [4, 9];
dPointingGain = 1./sqrt(dCountKnots);
strCount = struct( ...
    'charLabel', 'ICESat HD-1003 pointing count example from another unit; not HYDRA', ...
    'charSource', 'NASA/TM-2013-208641 Vol. 10, Eq. (3.13)', ...
    'charSourceUrl', 'https://ntrs.nasa.gov/api/citations/20130014073/downloads/20130014073.pdf#page=36', ...
    'dReferenceCount', 1, ...
    'dCountKnots', dCountKnots, ...
    'dCountGainXYZ', [dPointingGain; dPointingGain; ones(size(dPointingGain))]);

strExamples = struct( ...
    'strPst3s', strPst3s, ...
    'strCount', strCount);
end
