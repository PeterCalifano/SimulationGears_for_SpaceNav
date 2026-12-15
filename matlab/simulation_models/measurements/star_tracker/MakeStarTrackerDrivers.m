function [strInitial, strDraws, dJitterUnit] = MakeStarTrackerDrivers(ui32Seed, ui32HeadId, ui64AttemptIds)
%% SIGNATURE
% [strInitial, strDraws, dJitterUnit] = MakeStarTrackerDrivers(ui32Seed, ui32HeadId, ui64AttemptIds)
% -------------------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Generate the recorded random drivers of one behavioural head on independent MATLAB streams,
% without touching the global RNG. Generate one draw record per scheduled attempt, in schedule
% order, and keep the array for replay. When resuming, pass the kept array and the state
% checkpoint. Each step draw depends on the trial seed, head ID, stream tag and full uint64
% attempt ID. Inserting or reordering attempts leaves the drivers for existing IDs identical.
% For legacy white replay, record the caller's randn(3,1) per exposure instead.
% Host only: the function uses RandStream.
% -------------------------------------------------------------------------------------------------------------
%% INPUT
% ui32Seed         Trial seed.
% ui32HeadId       Head identity. Reuse an ID only to pair realizations across runs.
% ui64AttemptIds   [Nx1] unique nonzero attempt IDs in chronological order, including attempts
%                  whose output is later discarded.
% -------------------------------------------------------------------------------------------------------------
%% OUTPUT
% strInitial    Initial drivers for InitStarTrackerState: dAlignUnit [3x1] signed uniform on
%               [-1, 1], dHUnit and dLUnit [3x1] stationary standard normal draws.
% strDraws      [Nx1] driver records for StarTrackerStep, one per scheduled attempt, each with
%               dHUnit, dLUnit and dWhiteUnit [3x1] standard normal draws.
% dJitterUnit   [3xN] standard normal exposure-jitter draws, one column per scheduled attempt.
%               Drawn only when requested.
% -------------------------------------------------------------------------------------------------------------
%% CHANGELOG
% 13-12-2026  Pietro Califano, Codex GPT-6  Add host-side driver generation independent of the
%                                            global RNG.
% 13-12-2026  Pietro Califano, Claude Opus 5.5  Readability pass.
% 13-12-2026  Codex, GPT-6  Key step draws by the complete attempt ID.
% 15-12-2026  Pietro Califano, Claude (Opus 5.5)  Draw the exposure-jitter driver on tag 7.
% -------------------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% RandStream.
% -------------------------------------------------------------------------------------------------------------
arguments (Input)
    ui32Seed       (1,1) uint32
    ui32HeadId     (1,1) uint32
    ui64AttemptIds (:,1) uint64
end

arguments (Output)
    strInitial  (1,1) struct
    strDraws    (:,1) struct
    dJitterUnit (3,:) double
end

%% Function code

% Check uniqueness over the whole schedule. StarTrackerStep compares only with the previous ID.
dNumAttempts = numel(ui64AttemptIds);
assert(all(ui64AttemptIds ~= 0) && numel(unique(ui64AttemptIds)) == dNumAttempts, ...
    'MakeStarTrackerDrivers:AttemptIds', 'Scheduled attempt IDs must be unique and nonzero.');

% Keep the run-level alignment and initial H/L streams at their original indices.
cellStreams = RandStream.create('mrg32k3a', ...
    'NumStreams', 2^35, ...
    'StreamIndices', 8*double(ui32HeadId) + (1:3), ...
    'Seed', double(ui32Seed), ...
    'CellOutput', true);

strInitial = struct( ...
    'dAlignUnit', 2*rand(cellStreams{1}, 3, 1) - 1, ...
    'dHUnit', randn(cellStreams{2}, 3, 1), ...
    'dLUnit', randn(cellStreams{3}, 3, 1));

% Split the attempt ID before conversion to double. Threefry stream index packs the 32-bit
% head and upper 20 bits of the ID. The substream packs the lower 44 bits and the drive tag
% (4: H, 5: L, 6: white, 7: exposure jitter). Both indices are exact doubles and no ID bits
% are discarded.
ui64LowMask = bitshift(uint64(1), 44) - uint64(1);
dAttemptHigh = double(bitshift(ui64AttemptIds, -44));
dAttemptLow = double(bitand(ui64AttemptIds, ui64LowMask));
[dStreamHigh, ~, dStreamIndex] = unique(dAttemptHigh);
dHighUnit = zeros(3, dNumAttempts);
dLowUnit = zeros(3, dNumAttempts);
dWhiteUnit = zeros(3, dNumAttempts);
dJitterUnit = zeros(3, dNumAttempts);
bDrawJitter = nargout > 2;
if dNumAttempts > 0
    cellAttemptStreams = RandStream.create('threefry4x64_20', ...
        'NumStreams', 2^52, ...
        'StreamIndices', 2^20*double(ui32HeadId) + dStreamHigh.' + 1, ...
        'Seed', double(ui32Seed), ...
        'NormalTransform', 'Inversion', ...
        'CellOutput', true);
    for dAttempt = 1:dNumAttempts
        objStream = cellAttemptStreams{dStreamIndex(dAttempt)};
        dSubstreamBase = 8*dAttemptLow(dAttempt);
        objStream.Substream = dSubstreamBase + 4;
        dHighUnit(:, dAttempt) = randn(objStream, 3, 1);
        objStream.Substream = dSubstreamBase + 5;
        dLowUnit(:, dAttempt) = randn(objStream, 3, 1);
        objStream.Substream = dSubstreamBase + 6;
        dWhiteUnit(:, dAttempt) = randn(objStream, 3, 1);
        if bDrawJitter
            objStream.Substream = dSubstreamBase + 7;
            dJitterUnit(:, dAttempt) = randn(objStream, 3, 1);
        end
    end
end

% Return XYZ columns in the caller's schedule order for replay.
strDraws = struct( ...
    'dHUnit', reshape(num2cell(dHighUnit, 1), [], 1), ...
    'dLUnit', reshape(num2cell(dLowUnit, 1), [], 1), ...
    'dWhiteUnit', reshape(num2cell(dWhiteUnit, 1), [], 1));
end
