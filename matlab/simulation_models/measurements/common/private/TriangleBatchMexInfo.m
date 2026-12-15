function [bUseMex, ui32NumThreads] = TriangleBatchMexInfo(charFacadeName, strRayData, dQueryCount)
%% SIGNATURE
% [bUseMex,ui32NumThreads] = TriangleBatchMexInfo(charFacadeName,strRayData,dQueryCount)
% -------------------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Discover a generated facade/kernel pair and its small capacity manifest without scanning geometry.
% Resolve the manifest beside the selected facade so MATLAB path changes cannot reuse another build's bounds.
% Cache successful manifest loads by absolute facade path. Build directories are immutable; clear functions
% after replacing artifacts in place. Do not cache missing artifacts or retain prepared geometry.
% Read the thread cap for each batch, permitting deterministic changes between calls. Missing artifacts or
% exceeded capacities select MATLAB; malformed thread settings fail with an actionable diagnostic.
% -------------------------------------------------------------------------------------------------------------
%% INPUT
% charFacadeName    Default generated batch facade basename.
% strRayData        Prepared immutable geometry.
% dQueryCount       Number of columns in the current batch.
% -------------------------------------------------------------------------------------------------------------
%% OUTPUT
% bUseMex           Selected facade/kernel are present and capacities contain every supplied array.
% ui32NumThreads    Positive MEX cap from SIMGEARS_TRIANGLE_THREADS; default one.
% -------------------------------------------------------------------------------------------------------------
%% CHANGELOG
% 17-11-2026  Pietro Califano, Codex (GPT-6.1)  Select bounded batch kernels and explicit thread caps.
% 17-11-2026  Pietro Califano, Codex (GPT-6.1)  Cache capacity manifests by the selected facade path.
% -------------------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% CodegenTriangleTracing capacity/signature manifest; MATLAB host path and environment utilities.
% -------------------------------------------------------------------------------------------------------------
arguments (Input)
    charFacadeName (1,:) char
    strRayData (1,1) struct
    dQueryCount (1,1) double
end
arguments (Output)
    bUseMex (1,1) logical
    ui32NumThreads (1,1) uint32
end

%% Function code
% Cache the loaded manifests by facade path for this MATLAB session
persistent cellFacadePaths cellSignatures
if isempty(cellFacadePaths)
    cellFacadePaths = cell(1, 0);
    cellSignatures = cell(1, 0);
end

% Default to one thread so adding a MEX path cannot consume all campaign cores.
ui32NumThreads = uint32(1);
charThreads = getenv('SIMGEARS_TRIANGLE_THREADS');
if ~isempty(charThreads)
    dThreads = str2double(charThreads);
    assert(isfinite(dThreads) && dThreads >= 1 && dThreads == fix(dThreads) && dThreads <= intmax('int32'), ...
        'TriangleBatchMexInfo:Threads', 'Set SIMGEARS_TRIANGLE_THREADS to a positive int32 integer.');
    ui32NumThreads = uint32(dThreads);
end

% Require the selected binary and facade to belong to the same generated build.
bUseMex = false;
charFacadePath = which(charFacadeName);
charKernelName = [charFacadeName, '_kernel'];
if isempty(charFacadePath) || exist(charKernelName, 'file') ~= 3
    return
end
charBuildRoot = fileparts(charFacadePath);
if ~strcmp(fileparts(which(charKernelName)), charBuildRoot)
    return
end

% Reuse only the selected build's successful lookup; path changes select a separate cache entry.
dCacheIndex = find(strcmp(cellFacadePaths, charFacadePath), 1);
if isempty(dCacheIndex)
    charSignature = fullfile(charBuildRoot, [charFacadeName, '_signature.mat']);
    if ~isfile(charSignature)
        return
    end
    strLoaded = load(charSignature, 'strSignature');
    strSignature = strLoaded.strSignature;
    if ~isfield(strSignature, 'ui32QueryCapacity')
        return
    end
    cellFacadePaths{end + 1} = charFacadePath;
    cellSignatures{end + 1} = strSignature;
else
    strSignature = cellSignatures{dCacheIndex};
end

% Inspect dimensions only; preparation owns full validation, which is too costly per batch.
dTriangles = max([size(strRayData.dVertex0, 2), size(strRayData.dEdge1, 2), ...
    size(strRayData.dEdge2, 2), size(strRayData.ui32TriangleOrder, 2)]);
dNodes = max([size(strRayData.dNodeMin, 2), size(strRayData.dNodeMax, 2), ...
    size(strRayData.ui32NodeLeft, 2), size(strRayData.ui32NodeRight, 2), ...
    size(strRayData.ui32LeafStart, 2), size(strRayData.ui32LeafCount, 2)]);
bUseMex = dTriangles <= double(strSignature.ui32TriangleCapacity) && ...
    dNodes <= double(strSignature.ui32NodeCapacity) && dQueryCount <= double(strSignature.ui32QueryCapacity);
end
