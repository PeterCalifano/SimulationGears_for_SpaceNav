function strBuild = CodegenTriangleTracing(charOutputRoot, strRayData, kwargs)
%% SIGNATURE
% strBuild = CodegenTriangleTracing(charOutputRoot, strRayData, Name=Value)
% -------------------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Compile generic tracing, exact ray/nearest-point batches or the complete prepared LiDAR sensor model.
% Validate geometry on the host and bound variable triangle/node dimensions. MEX builds use direct
% numeric arguments for legacy scalar kernels. Batch MEX builds retain one prepared snapshot and expose
% a constant-cost storage-identity entry point; unchanged queries pass only an empty geometry header.
% Generate a host facade that retains the public tracing or sensor interface.
% Native libraries retain the prepared struct interface with the same bounded arrays.
% Keep query values, geometry and sensor settings mutable. Reject populated destinations.
% Example: strBuild = CodegenTriangleTracing(charRoot, strRayData, bLidar=true);
% Output: A five-output LaserRangefinderPrepared_MEX and its maximum-capacity manifest.
% -------------------------------------------------------------------------------------------------------------
%% INPUT
% charOutputRoot       Empty artifact destination.
% strRayData           Validated numeric geometry from BuildTriangleRayData.
% kwargs.bLidar        Compile the complete sensor; false compiles TraceTriangleRay.
% kwargs.charKernel    ray (default), lidar, ray_batch or nearest_batch. bLidar=true retains its legacy meaning.
% kwargs.charTarget    mex or lib; default mex.
% kwargs.charKernelName Optional basename; empty selects the public default.
% kwargs.ui32MaxTriangles Maximum triangle columns; zero uses the supplied geometry capacity.
% kwargs.ui32MaxNodes     Maximum BVH node columns; zero uses the supplied geometry capacity.
%                         Batch defaults instead cover 20 million triangles and their balanced BVH.
% kwargs.ui32MaxQueries   Maximum batch columns; default one million, ignored for legacy scalar kernels.
% -------------------------------------------------------------------------------------------------------------
%% OUTPUT
% strBuild             Build paths, maximum capacities and numeric prototype.
% -------------------------------------------------------------------------------------------------------------
%% CHANGELOG
% 05-10-2026  Pietro Califano, Codex (GPT-6)  Add reusable prepared triangle tracing.
% 08-10-2026  Pietro Califano, Codex (GPT-6)  Generate direct-array MEX kernels and public facades.
% 09-10-2026  Pietro Califano, Codex (GPT-6)  Accept variable geometry within explicit capacity bounds.
% 17-11-2026  Pietro Califano, Codex (GPT-6.1)  Add bounded OpenMP ray and nearest-point batch kernels.
% 17-11-2026  Pietro Califano, Codex (GPT-6.1)  Cache batch geometry with retained storage identities.
% -------------------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% MATLAB Coder, ValidateTriangleRayData, TraceTriangleRay, TraceTriangleRayArrays,
% LaserRangefinderModel, LaserRangefinderModelArrays, ApplyLidarMeasurementError.
% ComputeFileSha256 (MathCore) for MEX source signatures.
% TraceTriangleRayBatchArrays, QueryTriangleNearestBatchArrays, QueryTriangleNearestPoint.
% TriangleBatchCachedQueries, TriangleBatchGeometryKey, private/TriangleBatchArrayIdentity.h.
% -------------------------------------------------------------------------------------------------------------
arguments (Input)
    charOutputRoot (1, :) char
    strRayData (1, 1) struct
    kwargs.bLidar (1, 1) logical = false
    kwargs.charKernel (1,:) char {mustBeMember(kwargs.charKernel, ...
        {'ray', 'lidar', 'ray_batch', 'nearest_batch'})} = 'ray'
    kwargs.charTarget (1, :) char {mustBeMember(kwargs.charTarget, {'mex', 'lib'})} = 'mex'
    kwargs.charKernelName (1, :) char = ''
    kwargs.ui32MaxTriangles (1, 1) uint32 = uint32(0)
    kwargs.ui32MaxNodes (1, 1) uint32 = uint32(0)
    kwargs.ui32MaxQueries (1,1) uint32 {mustBePositive} = uint32(1000000)
end

arguments (Output)
    strBuild (1, 1) struct
end

% Preserve the original selector while rejecting contradictory new selections before writing artifacts.
bLidar = kwargs.bLidar || strcmp(kwargs.charKernel, 'lidar');
bRayBatch = strcmp(kwargs.charKernel, 'ray_batch');
bNearestBatch = strcmp(kwargs.charKernel, 'nearest_batch');
bBatch = bRayBatch || bNearestBatch;
assert(~(bLidar && bBatch), 'CodegenTriangleTracing:Kernel', ...
    'Select either legacy LiDAR or a batch kernel.');

% Reject missing provenance support before compiling or creating build artifacts.
if strcmp(kwargs.charTarget, 'mex')
    assert(~isempty(which('ComputeFileSha256')), ...
        'CodegenTriangleTracing:MissingDependency', ...
        'Load the MathCore ComputeFileSha256 provider before generating a MEX signature.');
end

% Validate capacities before creating or populating the output directory.
ValidateTriangleRayData(strRayData);
ui32TriangleCapacity = kwargs.ui32MaxTriangles;
ui32NodeCapacity = kwargs.ui32MaxNodes;
if ui32TriangleCapacity == 0
    ui32TriangleCapacity = uint32(size(strRayData.dVertex0, 2));
    if bBatch
        ui32TriangleCapacity = max(ui32TriangleCapacity, uint32(20000000));
    end
end
if ui32NodeCapacity == 0
    ui32NodeCapacity = uint32(size(strRayData.dNodeMin, 2));
    if bBatch
        ui32NodeCapacity = max(ui32NodeCapacity, ...
            uint32(2 * 2^ceil(log2(max(1, double(ui32TriangleCapacity) / 8))) - 1));
    end
end
assert(size(strRayData.dVertex0, 2) <= ui32TriangleCapacity && ...
    size(strRayData.dNodeMin, 2) <= ui32NodeCapacity, ...
    'CodegenTriangleTracing:Capacity', 'Geometry exceeds the requested maximum capacities.');
charKernelName = kwargs.charKernelName;
if isempty(charKernelName)
    charKernelName = 'TraceTriangleRay_MEX';
    if bLidar
        charKernelName = 'LaserRangefinderPrepared_MEX';
    elseif bRayBatch
        charKernelName = 'TraceTriangleRayBatch_MEX';
    elseif bNearestBatch
        charKernelName = 'QueryTriangleNearestPointBatch_MEX';
    end
end
assert(isvarname(charKernelName), 'CodegenTriangleTracing:Name', ...
    'Select a valid kernel basename.');
if isfolder(charOutputRoot)
    strEntries = dir(charOutputRoot);
    assert(all(ismember({strEntries.name}, {'.', '..'})), ...
        'CodegenTriangleTracing:ExistingOutput', 'Select an empty build destination.');
end
if ~isfolder(charOutputRoot)
    mkdir(charOutputRoot);
end

% Bound only geometry columns; vector components, counters and flags stay fixed.
objConfig = coder.config(kwargs.charTarget);
objConfig.TargetLang = 'C++';
objConfig.EnableDynamicMemoryAllocation = false;
objConfig.EnableVariableSizing = true;
objConfig.GenerateReport = false;
if bBatch
    % Large bounds describe admissible inputs, not multi-gigabyte fixed stack allocations.
    objConfig.EnableDynamicMemoryAllocation = true;
    objConfig.DynamicMemoryAllocationThreshold = 0;
    objConfig.EnableOpenMP = true;
end
if strcmp(kwargs.charTarget, 'mex')
    objConfig.IntegrityChecks = false;
    objConfig.ResponsivenessChecks = false;
end
objRayType = coder.cstructname(coder.typeof(strRayData), 'STriangleRayData');
cellTriangleFields = {'dVertex0', 'dEdge1', 'dEdge2', 'ui32TriangleOrder'};
cellNodeFields = {'dNodeMin', 'dNodeMax', 'ui32NodeLeft', 'ui32NodeRight', ...
                  'ui32LeafStart', 'ui32LeafCount'};
cellBoundedFields = [cellTriangleFields, cellNodeFields];
for ui32Field = uint32(1):uint32(numel(cellBoundedFields))
    charField = cellBoundedFields{ui32Field};
    dMaxColumns = double(ui32NodeCapacity);
    if ui32Field <= numel(cellTriangleFields)
        dMaxColumns = double(ui32TriangleCapacity);
    end
    objRayType.Fields.(charField) = coder.typeof(strRayData.(charField), ...
        [size(strRayData.(charField), 1), dMaxColumns], [false, true]);
end

if bBatch
    objPointsType = coder.typeof(0, [3, double(kwargs.ui32MaxQueries)], [false, true]);
    objIntervalsType = coder.typeof(0, [1, double(kwargs.ui32MaxQueries)], [false, true]);
    objIdsType = coder.typeof(uint32(0), [1, double(kwargs.ui32MaxQueries)], [false, true]);
    ui8OutputCount = uint8(3);
    if bRayBatch
        charEntryPoint = 'TraceTriangleRayBatch';
        cellArguments = {objRayType, objPointsType, objPointsType, objIntervalsType, ...
            objIntervalsType, objIdsType, false, true};
    else
        charEntryPoint = 'QueryTriangleNearestPointBatch';
        cellArguments = {objRayType, objPointsType};
    end
elseif bLidar
    charEntryPoint = 'LaserRangefinderModel';
    objModelType = coder.typeof(struct('strRayData', strRayData));
    objModelType.Fields.strRayData = objRayType;
    cellArguments = {objModelType, [0; 0; 1], zeros(3, 1), 0, 0, zeros(3, 1), ...
                     [0; 1e5], false, false, false};
    ui8OutputCount = uint8(5);
else
    charEntryPoint = 'TraceTriangleRay';
    strQuery = struct('dDirection', [0; 0; 1], 'bAnyHit', false, 'bTwoSided', true, ...
                     'dMinDistance', 0, 'dMaxDistance', Inf, ...
                     'ui32IgnoreTriangle', uint32(0));
    cellArguments = {objRayType, zeros(3, 1), strQuery};
    ui8OutputCount = uint8(4);
end

% Direct numeric inputs retain the legacy scalar interfaces; batch MEX entry points own their snapshots.
charCompiledEntry = charEntryPoint;
charCompiledKernel = charKernelName;
cellGeometryFields = {'ui32TriangleCount', 'dVertex0', 'dEdge1', 'dEdge2', ...
                      'dNodeMin', 'dNodeMax', 'ui32NodeLeft', 'ui32NodeRight', ...
                      'ui32LeafStart', 'ui32LeafCount', 'ui32TriangleOrder', 'bUseBvh'};
if bNearestBatch
    cellGeometryFields = [cellGeometryFields(1:end - 1), {'ui32NodeCount', 'bUseBvh'}];
end

if strcmp(kwargs.charTarget, 'mex')
    charCompiledKernel = [charKernelName, '_kernel'];
    assert(isvarname(charCompiledKernel), 'CodegenTriangleTracing:Name', ...
        'Leave room for the generated _kernel suffix in the MEX basename.');

    if ~bBatch
        cellGeometryArgs = cell(1, numel(cellGeometryFields));
        for ui32Field = uint32(1):uint32(numel(cellGeometryFields))
            cellGeometryArgs{ui32Field} = objRayType.Fields.(cellGeometryFields{ui32Field});
        end
        if bLidar
            charCompiledEntry = 'LaserRangefinderModelArrays';
            cellArguments = [cellGeometryArgs, ...
                             {[0; 0; 1], zeros(3, 1), 0, 0, [0; 1e5], false, false}];
        else
            charCompiledEntry = 'TraceTriangleRayArrays';
            cellArguments = [cellGeometryArgs, {zeros(3, 1), strQuery}];
        end
    end
end

if bBatch && strcmp(kwargs.charTarget, 'mex')
    % Compile snapshot ownership and read-only buffer identities into the same process-local MEX.
    charCompiledEntry = 'TriangleBatchCachedQueries';
    objConfig.CustomInclude = fullfile(fileparts(which('TraceTriangleRay')), 'private');
    cellArguments = {objRayType, zeros(1, 23, 'uint64'), false, coder.Constant(bNearestBatch), ...
        objPointsType, objPointsType, objIntervalsType, objIntervalsType, objIdsType, ...
        false, true, uint32(1)};
    cellKeyFields = [cellGeometryFields(1:11), {'ui32NodeCount', 'bUseBvh'}];
    cellKeyArguments = cell(1, numel(cellKeyFields));
    for ui32Field = uint32(1):uint32(numel(cellKeyFields))
        cellKeyArguments{ui32Field} = objRayType.Fields.(cellKeyFields{ui32Field});
    end
    codegen('-config', objConfig, charCompiledEntry, '-args', cellArguments, '-nargout', '5', ...
        'TriangleBatchGeometryKey', '-args', cellKeyArguments, '-nargout', '1', ...
        '-d', fullfile(charOutputRoot, 'Build'), '-o', fullfile(charOutputRoot, charCompiledKernel));
else
    codegen('-config', objConfig, charCompiledEntry, '-args', cellArguments, ...
        '-nargout', num2str(ui8OutputCount), '-d', fullfile(charOutputRoot, 'Build'), ...
        '-o', fullfile(charOutputRoot, charCompiledKernel));
end

if strcmp(kwargs.charTarget, 'mex')
    WriteMexFacade_(charOutputRoot, charKernelName, charCompiledKernel, ...
                    cellGeometryFields, bLidar, bRayBatch, bNearestBatch);
end

% Record maximum capacities and separate builder provenance from numerical source identity.
strBuild = struct('charOutputRoot', charOutputRoot, 'charKernelName', charKernelName, ...
    'charEntryPoint', charEntryPoint, 'charTarget', kwargs.charTarget, ...
    'charCompiledEntryPoint', charCompiledEntry, ...
    'charCompiledKernelName', charCompiledKernel, ...
    'bDirectGeometryInputs', strcmp(kwargs.charTarget, 'mex') && ~bBatch, ...
    'bVariableGeometryInputs', true, ...
    'ui32TriangleCapacity', ui32TriangleCapacity, ...
    'ui32NodeCapacity', ui32NodeCapacity, ...
    'strRayData', strRayData);
if bBatch
    strBuild.ui32QueryCapacity = kwargs.ui32MaxQueries;
    strBuild.charThreadEnvironment = 'SIMGEARS_TRIANGLE_THREADS';
    strBuild.bPersistentGeometry = strcmp(kwargs.charTarget, 'mex');
end
if strcmp(kwargs.charTarget, 'mex')
    % Bind consumer selection to this builder and its numerical source dependencies.
    strSignature = rmfield(strBuild, 'strRayData');
    strSignature.ui32SchemaVersion = uint32(2);
    strSignature.charBuilderSha256 = ComputeFileSha256([mfilename('fullpath'), '.m']);
    cellSourceNames = {charEntryPoint, charCompiledEntry, 'LaserRangefinderNoiseModel', ...
                      'ApplyLidarMeasurementError', 'RayTraceTriangMesh', ...
                      'TraceTriangleRay', 'TraceTriangleRayArrays'};
    if bRayBatch
        cellSourceNames = {'TraceTriangleRayBatch', 'TraceTriangleRayBatchArrays', ...
            'TraceTriangleRay', 'TraceTriangleRayArrays'};
    elseif bNearestBatch
        cellSourceNames = {'QueryTriangleNearestPointBatch', ...
            'QueryTriangleNearestBatchArrays', 'QueryTriangleNearestPoint'};
    elseif ~bLidar
        cellSourceNames = {'TraceTriangleRay', 'TraceTriangleRayArrays'};
    end
    if bBatch
        strSignature.ui32SchemaVersion = uint32(3);
        cellSourceNames = [cellSourceNames, {'TriangleBatchCachedQueries', ...
            'TriangleBatchGeometryKey', 'private/TriangleBatchArrayIdentity.h'}];
    end
    if ~bNearestBatch
        cellSourceNames = [cellSourceNames, ...
            {'private/IntersectTriangleEdges.m', 'private/IntersectRayBounds.m'}];
    end
    strSignature.cellSources = cellSourceNames;
    strSignature.cellSourceHashes = cell(1, numel(cellSourceNames));
    charCommonRoot = fileparts(which('TraceTriangleRay'));
    for ui32Source = uint32(1):uint32(numel(cellSourceNames))
        charSource = which(cellSourceNames{ui32Source});
        if startsWith(cellSourceNames{ui32Source}, 'private/')
            charSource = fullfile(charCommonRoot, cellSourceNames{ui32Source});
        end
        strSignature.cellSourceHashes{ui32Source} = ComputeFileSha256(charSource);
    end
    save(fullfile(charOutputRoot, [charKernelName, '_signature.mat']), 'strSignature');
end
end

function WriteMexFacade_(charOutputRoot, charPublicName, charKernelName, cellFields, ...
                         bLidar, bRayBatch, bNearestBatch)
%% SIGNATURE
% WriteMexFacade_(charOutputRoot,charPublicName,charKernelName,cellFields,bLidar,bRayBatch,bNearestBatch)
% -------------------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Generate the host adapter from the public prepared-struct interface to the
% compiled numeric-array entry point. Keep all tracing and sensor policy in the
% compiled shared implementation. Delegate batch adapters to the snapshot-owning facade writer.
% -------------------------------------------------------------------------------------------------------------
%% INPUT
% charOutputRoot  Build directory containing the compiled kernel.
% charPublicName  Public facade basename.
% charKernelName  Compiled numeric kernel basename.
% cellFields      Ordered geometry field names matching the numeric entry point.
% bLidar          Generate the ten-input sensor facade; false selects generic tracing.
% bRayBatch       Generate the ray batch facade with an explicit final uint32 thread cap.
% bNearestBatch   Generate the nearest-point batch facade with an explicit final uint32 thread cap.
% -------------------------------------------------------------------------------------------------------------
%% OUTPUT
% None; write the generated MATLAB facade beside its MEX and signature.
% -------------------------------------------------------------------------------------------------------------
%% CHANGELOG
% 08-10-2026  Pietro Califano, Codex (GPT-6)  Preserve public interfaces with direct MEX arrays.
% 17-11-2026  Pietro Califano, Codex (GPT-6.1)  Adapt batch interfaces without changing legacy facades.
% 17-11-2026  Pietro Califano, Codex (GPT-6.1)  Delegate batch adapters to retained geometry dispatch.
% -------------------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% MATLAB file I/O.
% -------------------------------------------------------------------------------------------------------------

arguments (Input)
    charOutputRoot  (1, :) char
    charPublicName  (1, :) char
    charKernelName  (1, :) char
    cellFields     (1, :) cell
    bLidar         (1, 1) logical
    bRayBatch      (1,1) logical
    bNearestBatch  (1,1) logical
end

if bRayBatch || bNearestBatch
    WriteCachedMexFacade_(charOutputRoot, charPublicName, charKernelName, bNearestBatch);
    return
end

if bLidar
    charOutputs = 'dRange, bHit, bValid, dPoint, dError';
    % Public order is noise, legacy pruning, validity; retain it in the facade.
    cellInputLines = {sprintf('    %s(strModel, dDirection, dOrigin, dSigma, dBias, ...', ...
                             charPublicName), ...
                      '        dTargetPosition, dInterval, bNoise, bPruning, bChecks)'};
    charSetup = 'strData = strModel.strRayData;';
    charTrailingArgs = 'dDirection, dOrigin, dSigma, dBias, dInterval, bNoise, bChecks';
else
    charOutputs = 'bHit, dRange, dPoint, ui32TriangleId';
    cellInputLines = {sprintf('    %s(strData, dOrigin, strQuery)', charPublicName)};
    charSetup = '';
    charTrailingArgs = 'dOrigin, strQuery';
end

% Preserve the public argument order and keep the generated call readable.
cellLines = [{sprintf('function [%s] = ...', charOutputs)}, cellInputLines, ...
             {'% Generated by CodegenTriangleTracing; edit the owning source and rebuild.', ''}];
if ~isempty(charSetup)
    cellLines{end + 1} = charSetup;
    cellLines{end + 1} = '';
end
cellLines{end + 1} = sprintf('[%s] = %s(strData.%s, ...', ...
                           charOutputs, charKernelName, cellFields{1});

cellGeometryLines = cell(1, ceil((numel(cellFields) - 1) / 3));
dGeometryLine = 1;
for ui32Field = uint32(2):uint32(3):uint32(numel(cellFields))
    ui32Last = min(ui32Field + 2, uint32(numel(cellFields)));
    cellArguments = strcat('strData.', cellFields(ui32Field:ui32Last));
    cellGeometryLines{dGeometryLine} = ['    ', strjoin(cellArguments, ', '), ', ...'];
    dGeometryLine = dGeometryLine + 1;
end
cellLines = [cellLines, cellGeometryLines, {['    ', charTrailingArgs, ');'], '', 'end'}];

% Close the generated file on success and on any write failure.
charFacadePath = fullfile(charOutputRoot, [charPublicName, '.m']);
i32File = fopen(charFacadePath, 'w');
assert(i32File >= 0, 'CodegenTriangleTracing:FacadeWrite', ...
    'Unable to create the generated MEX facade: %s', charFacadePath);
objFileCleanup = onCleanup(@() fclose(i32File));
fprintf(i32File, '%s\n', cellLines{:});
end

function WriteCachedMexFacade_(charOutputRoot, charPublicName, charKernelName, bNearest)
%% SIGNATURE
% WriteCachedMexFacade_(charOutputRoot,charPublicName,charKernelName,bNearest)
% -------------------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Generate a prepared-struct adapter that retains the original MATLAB arrays while their storage key is
% cached. Copy-on-write protects those buffers from in-place edits and prevents address reuse. Query the
% snapshot with an empty header, preparing on a new key or retrying after a cleared/replaced MEX cache.
% -------------------------------------------------------------------------------------------------------------
%% INPUT
% charOutputRoot/charPublicName/charKernelName  Output directory and facade/kernel basenames.
% bNearest          Select the nearest-point public adapter instead of ray batches.
% -------------------------------------------------------------------------------------------------------------
%% OUTPUT
% None; write the generated adapter beside the multi-entry MEX.
% -------------------------------------------------------------------------------------------------------------
%% CHANGELOG
% 17-11-2026  Pietro Califano, Codex (GPT-6.1)  Retain cache-key storage and recover absent snapshots.
% -------------------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% TriangleBatchCachedQueries, TriangleBatchGeometryKey; MATLAB copy-on-write and file I/O.
% -------------------------------------------------------------------------------------------------------------
arguments (Input)
    charOutputRoot (1,:) char
    charPublicName (1,:) char
    charKernelName (1,:) char
    bNearest (1,1) logical
end

if bNearest
    charOutputs = 'dDistance, dClosestPoint, ui32TriangleId';
    charCacheOutputs = '~, dDistance, dClosestPoint, ui32TriangleId, bReady';
    cellInputLines = {sprintf('    %s(strData, dPoints, ui32NumThreads)', charPublicName)};
    cellQueryLines = {'        true, dPoints, zeros(3, 0), zeros(1, 0), zeros(1, 0), ...', ...
        '        zeros(1, 0, ''uint32''), false, true, ui32NumThreads);'};
else
    charOutputs = 'bHit, dDistance, ui32TriangleId';
    charCacheOutputs = 'bHit, dDistance, ~, ui32TriangleId, bReady';
    cellInputLines = {sprintf('    %s(strData, dOrigins, dDirections, ...', charPublicName), ...
        '        dMinDistances, dMaxDistances, ui32IgnoreTriangles, bAnyHit, bTwoSided, ui32NumThreads)'};
    cellQueryLines = {'        false, dOrigins, dDirections, dMinDistances, dMaxDistances, ...', ...
        '        ui32IgnoreTriangles, bAnyHit, bTwoSided, ui32NumThreads);'};
end

% Keep a retained input reference separate from the MEX-owned numeric snapshot and empty query header.
cellLines = [{sprintf('function [%s] = ...', charOutputs)}, cellInputLines, ...
    {'% Generated by CodegenTriangleTracing; edit the owning source and rebuild.', ...
    '% Retain source buffers so storage identities remain safe under MATLAB copy-on-write.', ...
    'persistent strRetainedData strEmptyData ui64LastKey', ...
    'if isempty(strEmptyData)', ...
    '    strEmptyData = struct(''ui32TriangleCount'', uint32(0), ''dVertex0'', zeros(3, 0), ...', ...
    '        ''dEdge1'', zeros(3, 0), ''dEdge2'', zeros(3, 0), ''dNodeMin'', zeros(3, 0), ...', ...
    '        ''dNodeMax'', zeros(3, 0), ''ui32NodeLeft'', zeros(1, 0, ''uint32''), ...', ...
    '        ''ui32NodeRight'', zeros(1, 0, ''uint32''), ''ui32LeafStart'', zeros(1, 0, ''uint32''), ...', ...
    '        ''ui32LeafCount'', zeros(1, 0, ''uint32''), ''ui32TriangleOrder'', zeros(1, 0, ''uint32''), ...', ...
    '        ''ui32NodeCount'', uint32(0), ''bUseBvh'', false);', ...
    '    ui64LastKey = zeros(1, 23, ''uint64'');', ...
    'end', ''}, ...
    {sprintf('ui64Key = %s(''TriangleBatchGeometryKey'', strData.ui32TriangleCount, ...', charKernelName), ...
    '    strData.dVertex0, strData.dEdge1, strData.dEdge2, strData.dNodeMin, strData.dNodeMax, ...', ...
    '    strData.ui32NodeLeft, strData.ui32NodeRight, strData.ui32LeafStart, strData.ui32LeafCount, ...', ...
    '    strData.ui32TriangleOrder, strData.ui32NodeCount, strData.bUseBvh);', ...
    'bPrepare = isempty(strRetainedData) || ~isequal(ui64LastKey, ui64Key);', ...
    'strInput = strEmptyData;', ...
    'if bPrepare', '    strInput = strData;', 'end', '', ...
    '% A missing or mismatched MEX snapshot requests one explicit preparation retry.', ...
    'for ui8Attempt = uint8(1):uint8(2)', ...
    sprintf('    [%s] = %s( ...', charCacheOutputs, charKernelName), ...
    '        ''TriangleBatchCachedQueries'', strInput, ui64Key, bPrepare, ...'}, cellQueryLines, ...
    {'    if bReady', '        break', '    end', ...
    '    bPrepare = true;', '    strInput = strData;', 'end', ...
    'assert(bReady, ''TriangleBatchMex:Cache'', ''Unable to prepare the requested geometry.'');', '', ...
    '% Publish the retained identity only after preparation and query evaluation succeed.', ...
    'if bPrepare', '    strRetainedData = strData;', '    ui64LastKey = ui64Key;', 'end', 'end'}];

i32File = fopen(fullfile(charOutputRoot, [charPublicName, '.m']), 'w');
assert(i32File >= 0, 'CodegenTriangleTracing:FacadeWrite', 'Unable to create the cached MEX facade.');
objFileCleanup = onCleanup(@() fclose(i32File));
fprintf(i32File, '%s\n', cellLines{:});
end
