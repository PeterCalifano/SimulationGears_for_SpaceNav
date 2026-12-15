function strShapeMesh = LoadShapeMesh(charMeshPath, options)
%% SIGNATURE
% strShapeMesh = LoadShapeMesh(charMeshPath, options)
% -------------------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Load validated geometry from an OBJ, ASCII STL, or binary STL file without
% changing its frame or length unit. Optional repair welds exactly duplicated
% vertices, removes degenerate triangles, and compacts unused vertices.
% Exact OBJ object selection precedes repair and removes unreferenced vertices without welding.
% OBJ texture and normal data are returned on request, with their own index arrays.
% -------------------------------------------------------------------------------------------------------------
%% INPUT
% charMeshPath:          Path to the source mesh file.
% options.bRepairMesh:   Apply deterministic geometry repair when true.
% options.charObjObjectNames: Exact case-sensitive OBJ names; empty array keeps all objects.
%                        "" selects unnamed faces; missing/empty requested objects are errors.
% options.bReadAuxiliary: Also return OBJ texture coordinates, normals and their face indices.
%                        Requires an OBJ with triangular faces in one index syntax and no repair.
% -------------------------------------------------------------------------------------------------------------
%% OUTPUT
% strShapeMesh:          Struct with row-major dVerticesPos, row-major
%                        ui32FaceVertexIds, source path, and geometry counts.
%                        With bReadAuxiliary: dTexCoords (T-by-2), dNormals (Q-by-3),
%                        ui32FaceTexCoordIds and ui32FaceNormalIds (F-by-3, or 0-by-3 when the
%                        faces carry no such index).
% -------------------------------------------------------------------------------------------------------------
%% CHANGELOG
% 14-11-2026  Pietro Califano, Claude Opus 5.5  Read slash-form faces and OBJ texture and normal
%                                   data on the fast path, so CShapeModel uses this reader only.
%                                   Review fixes: keep only the needed face indices as uint32,
%                                   reject signed and non-finite values, ignore trailing face comments.
% 29-09-2026  Pietro Califano, Codex gpt-6    Retain indented OBJ geometry in the fast reader.
% 28-08-2026  Pietro Califano     Promote validated shared OBJ/STL mesh loading.
% -------------------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% SelectObjFaceRecords, CompactShapeMeshVertices, base MATLAB file I/O and geometry functions.
% -------------------------------------------------------------------------------------------------------------

arguments(Input)
    charMeshPath (1, :) char
    options.bRepairMesh (1, 1) logical = true
    options.charObjObjectNames (1,:) string {mustBeNonmissing} = strings(1, 0)
    options.bReadAuxiliary (1, 1) logical = false
end

arguments(Output)
    strShapeMesh (1, 1) struct
end

% Reject missing input before format dispatch so every reader shares one boundary error.
if ~isfile(charMeshPath)
    error('LoadShapeMesh:MissingFile', 'Shape mesh file does not exist: %s', charMeshPath);
end

% Dispatch by the declared format; STL encoding is resolved from the file content.
[~, ~, charExtension] = fileparts(charMeshPath);
if ~isempty(options.charObjObjectNames) && ~strcmpi(charExtension, '.obj')
    error('LoadShapeMesh:ObjectSelectionRequiresObj', 'Object selection requires an OBJ source.');
end

% Texture and normal indices address the source vertices, so repair would invalidate them.
if options.bReadAuxiliary && ~strcmpi(charExtension, '.obj')
    error('LoadShapeMesh:AuxiliaryDataRequiresObj', ...
        'Texture and normal data require an OBJ source.');
end
if options.bReadAuxiliary && options.bRepairMesh
    error('LoadShapeMesh:RepairWithAuxiliaryDataUnsupported', ...
        'Mesh repair changes vertex indices and cannot be combined with texture or normal data.');
end

switch lower(charExtension)
    case '.obj'
        [dVerticesPos, ui32FaceVertexIds, strAuxiliary] = ReadObj_( ...
            charMeshPath, options.charObjObjectNames, options.bReadAuxiliary);
    case '.stl'
        [dVerticesPos, ui32FaceVertexIds] = ReadStl_(charMeshPath);
    otherwise
        error('LoadShapeMesh:UnsupportedExtension', ...
            'Unsupported shape mesh extension: %s', charExtension);
end

% Validate raw parser output before the optional index-changing repair step.
ValidateMesh_(dVerticesPos, ui32FaceVertexIds, charMeshPath);

% Compact before repair: excluded vertices must not change its mesh-scaled area tolerance.
if ~isempty(options.charObjObjectNames)
    [dVerticesPos, ui32FaceVertexIds] = CompactShapeMeshVertices(dVerticesPos, ui32FaceVertexIds);
end
if options.bRepairMesh
    [dVerticesPos, ui32FaceVertexIds] = RepairMesh_( ...
        dVerticesPos, ui32FaceVertexIds, charMeshPath);
end

% Expose one row-major geometry contract independently of the source format.
strShapeMesh = struct();
strShapeMesh.ui32FaceVertexIds = ui32FaceVertexIds;
strShapeMesh.dVerticesPos = dVerticesPos;
strShapeMesh.charSourcePath = charMeshPath;
strShapeMesh.charObjObjectNames = options.charObjObjectNames;
strShapeMesh.ui32NumVertices = uint32(size(dVerticesPos, 1));
strShapeMesh.ui32NumFaces = uint32(size(ui32FaceVertexIds, 1));
if options.bReadAuxiliary
    strShapeMesh.dTexCoords = strAuxiliary.dTexCoords;
    strShapeMesh.dNormals = strAuxiliary.dNormals;
    strShapeMesh.ui32FaceTexCoordIds = strAuxiliary.ui32FaceTexCoordIds;
    strShapeMesh.ui32FaceNormalIds = strAuxiliary.ui32FaceNormalIds;
end
end

function [dVerticesPos, ui32FaceVertexIds, strAuxiliary] = ReadObj_( ...
        charMeshPath, charObjObjectNames, bReadAuxiliary)
%% DESCRIPTION
% Parse OBJ geometry records and triangulate simple planar polygon faces.
% Texture and normal data are read only on the fast path, which keeps the source triangles.
% -------------------------------------------------------------------------------------------------------------

% Use the vectorized path for triangular faces written in one index syntax.
[bUsedFastPath, dVerticesPos, ui32FaceVertexIds, strAuxiliary] = ...
    TryReadTriangularObjFast_(charMeshPath, charObjObjectNames, bReadAuxiliary);
if bUsedFastPath
    return
end
if bReadAuxiliary
    error('LoadShapeMesh:AuxiliaryDataRequiresTriangles', ...
        ['Texture and normal data are read only from triangular faces in one index syntax ', ...
         '(v, v/vt, v/vt/vn or v//vn) with positive indices: %s'], charMeshPath);
end

% Fall back to record-wise parsing for polygons, slash indices, and relative indices.
i32FileId = fopen(charMeshPath, 'r');
if i32FileId < 0
    error('LoadShapeMesh:OpenFailed', 'Could not open OBJ file: %s', charMeshPath);
end
objCleanup = onCleanup(@() fclose(i32FileId));

% Grow temporary storage geometrically to avoid per-record reallocation.
dVerticesTmp = zeros(1000, 3);
ui32FacesTmp = zeros(1000, 3, 'uint32');
ui32NumVertices = uint32(0);
ui32NumFaces = uint32(0);
bSelectedObject = isempty(charObjObjectNames) || any(charObjObjectNames == "");

while true
    charLine = fgetl(i32FileId);
    if ~ischar(charLine)
        break
    end

    charLine = strtrim(charLine);
    if isempty(charLine) || startsWith(charLine, '#')
        continue
    end

    if ~isempty(charObjObjectNames) && (strcmp(charLine, 'o') || IsObjRecord_(charLine, 'o'))
        charObjectName = string(strtrim(regexprep(charLine(2:end), '#.*$', '')));
        bSelectedObject = any(charObjObjectNames == charObjectName);
        continue
    end

    % Vertices must be materialized in source order for later relative face indices.
    if IsObjRecord_(charLine, 'v')
        dVertex = sscanf(charLine(2:end), '%f');
        if numel(dVertex) < 3 || any(~isfinite(dVertex(1:3)))
            error('LoadShapeMesh:BadObjVertex', ...
                'OBJ vertex records must contain three finite coordinates.');
        end

        ui32NumVertices = ui32NumVertices + uint32(1);
        dVerticesTmp = EnsureDoubleRows_(dVerticesTmp, ui32NumVertices);
        dVerticesTmp(double(ui32NumVertices), :) = transpose(dVertex(1:3));
        continue
    end

    % Keep triangles unchanged and ear-clip only faces that contain more than three vertices.
    if IsObjRecord_(charLine, 'f')
        if ~bSelectedObject
            continue
        end
        % Drop a trailing comment, as the vertex and object branches already do.
        ui32PolygonVertexIds = ParseObjFace_(regexprep(charLine(2:end), '#.*$', ''), ui32NumVertices);
        if numel(ui32PolygonVertexIds) < 3
            error('LoadShapeMesh:BadObjFace', ...
                'OBJ faces must contain at least three vertex indices.');
        end

        if numel(ui32PolygonVertexIds) == 3
            ui32NewFaces = reshape(ui32PolygonVertexIds, 1, 3);
        else
            dVerticesDefined = dVerticesTmp(1:double(ui32NumVertices), :);
            ui32NewFaces = TriangulateObjPolygon_( ...
                ui32PolygonVertexIds, dVerticesDefined);
        end

        ui32NumNewFaces = uint32(size(ui32NewFaces, 1));
        ui32FacesTmp = EnsureUintRows_(ui32FacesTmp, ui32NumFaces + ui32NumNewFaces);
        ui32DestinationRows = ui32NumFaces + uint32(1):ui32NumFaces + ui32NumNewFaces;
        ui32FacesTmp(double(ui32DestinationRows), :) = ui32NewFaces;
        ui32NumFaces = ui32NumFaces + ui32NumNewFaces;
        continue
    end

    % Accept standard non-geometry payload without introducing texture or material ownership.
    if IsIgnoredObjRecord_(charLine)
        continue
    end

    charRecordType = regexp(charLine, '^\S+', 'match', 'once');
    error('LoadShapeMesh:UnsupportedObjRecord', ...
        'Unsupported OBJ record "%s".', charRecordType);
end

% Trim unused geometric-growth capacity before returning the parsed geometry.
dVerticesPos = dVerticesTmp(1:double(ui32NumVertices), :);
ui32FaceVertexIds = ui32FacesTmp(1:double(ui32NumFaces), :);
end

function [bUsedFastPath, dVerticesPos, ui32FaceVertexIds, strAuxiliary] = ...
        TryReadTriangularObjFast_(charMeshPath, charObjObjectNames, bReadAuxiliary)
%% DESCRIPTION
% Parse OBJ files whose faces are triangles written in one index syntax (v, v/vt, v/vt/vn
% or v//vn) with vectorized block reads. Return false for inputs requiring the general path.
% -------------------------------------------------------------------------------------------------------------

% Leave the fallback result valid until the complete fast-path contract is proven.
bUsedFastPath = false;
dVerticesPos = zeros(0, 3);
ui32FaceVertexIds = zeros(0, 3, 'uint32');
strAuxiliary = struct();

charFileText = fileread(charMeshPath);

% Locate the face records and apply the object selection before any fallback decision.
% With lineanchors, $ matches only before \n, so \r? admits CRLF line endings.
[dFaceStarts, dFaceEnds] = regexp(charFileText, '^[ \t]*f[ \t]+[^\r\n]*\r?$', ...
    'start', 'end', 'lineanchors');
if ~isempty(charObjObjectNames)
    [dFaceStarts, dFaceEnds] = SelectObjFaceRecords( ...
        charFileText, dFaceStarts, dFaceEnds, charObjObjectNames);
end

% Unsupported vertex records and non-finite coordinates go to the general parser.
[bParsed, dVertexValues] = ReadValueRecords_(charFileText, 'v', 3, bReadAuxiliary);
if ~bParsed || isempty(dFaceStarts) || any(~isfinite(dVertexValues), 'all')
    return
end

[bParsed, ui32FaceIds, ui32FaceTexCoordIds, ui32FaceNormalIds] = ...
    ReadTriangleFaces_(charFileText, dFaceStarts, dFaceEnds, bReadAuxiliary);
if ~bParsed
    return
end

% Validate index bounds before publishing the parsed geometry.
if any(ui32FaceIds == 0, 'all') || max(ui32FaceIds, [], 'all') > size(dVertexValues, 2)
    error('LoadShapeMesh:BadFaceIndex', ...
        'OBJ face index exceeds the vertices defined in the file.');
end

if bReadAuxiliary
    strAuxiliary.dTexCoords = ReadAuxiliaryValues_(charFileText, 'vt', 2, ui32FaceTexCoordIds);
    strAuxiliary.dNormals = ReadAuxiliaryValues_(charFileText, 'vn', 3, ui32FaceNormalIds);
    strAuxiliary.ui32FaceTexCoordIds = ui32FaceTexCoordIds;
    strAuxiliary.ui32FaceNormalIds = ui32FaceNormalIds;
end

dVerticesPos = transpose(dVertexValues);
ui32FaceVertexIds = ui32FaceIds;
bUsedFastPath = true;
end

function [bParsed, ui32FaceVertexIds, ui32FaceTexCoordIds, ui32FaceNormalIds] = ...
        ReadTriangleFaces_(charFileText, dFaceStarts, dFaceEnds, bReadAuxiliary)
%% DESCRIPTION
% Read triangular faces in the index syntax of the first face: v, v/vt, v/vt/vn or v//vn.
% bParsed is false for polygons, mixed syntaxes and relative indices.
% -------------------------------------------------------------------------------------------------------------

ui32FaceVertexIds = zeros(0, 3, 'uint32');
ui32FaceTexCoordIds = zeros(0, 3, 'uint32');
ui32FaceNormalIds = zeros(0, 3, 'uint32');

% Choose the scan format from the first face; records in another syntax leave text unread.
charFirstFace = strtrim(charFileText(dFaceStarts(1):dFaceEnds(1)));
if ~isempty(regexp(charFirstFace, '^f\s+\d+//\d+', 'once'))
    charFaceFormat = ' f %u//%u %u//%u %u//%u';
    dVertexRows = [1, 3, 5];
    dTexCoordRows = zeros(1, 0);
    dNormalRows = [2, 4, 6];
elseif ~isempty(regexp(charFirstFace, '^f\s+\d+/\d+/\d+', 'once'))
    charFaceFormat = ' f %u/%u/%u %u/%u/%u %u/%u/%u';
    dVertexRows = [1, 4, 7];
    dTexCoordRows = [2, 5, 8];
    dNormalRows = [3, 6, 9];
elseif ~isempty(regexp(charFirstFace, '^f\s+\d+/\d+', 'once'))
    charFaceFormat = ' f %u/%u %u/%u %u/%u';
    dVertexRows = [1, 3, 5];
    dTexCoordRows = [2, 4, 6];
    dNormalRows = zeros(1, 0);
else
    charFaceFormat = ' f %u %u %u';
    dVertexRows = [1, 2, 3];
    dTexCoordRows = zeros(1, 0);
    dNormalRows = zeros(1, 0);
end

% Keep the vertex indices, and the texture and normal indices only when they are requested.
dValuesPerFace = numel(dVertexRows) + numel(dTexCoordRows) + numel(dNormalRows);
dKeptRows = dVertexRows;
if bReadAuxiliary
    dKeptRows = [dVertexRows, dTexCoordRows, dNormalRows];
end
[bParsed, ui32FaceValues] = ReadRecordRuns_(charFileText, dFaceStarts, dFaceEnds, ...
    charFaceFormat, dValuesPerFace, dKeptRows, true, bReadAuxiliary);
if ~bParsed
    return
end

% Split the kept rows into vertex, texture and normal indices, one face per row.
ui32FaceVertexIds = transpose(ui32FaceValues(1:3, :));
if bReadAuxiliary && ~isempty(dTexCoordRows)
    ui32FaceTexCoordIds = transpose(ui32FaceValues(4:6, :));
end
if bReadAuxiliary && ~isempty(dNormalRows)
    dFirstNormalRow = 4 + numel(dTexCoordRows);
    ui32FaceNormalIds = transpose(ui32FaceValues(dFirstNormalRow:dFirstNormalRow + 2, :));
end
end

function dValues = ReadAuxiliaryValues_(charFileText, charRecordName, dNumKept, ui32FaceIds)
%% DESCRIPTION
% Read the texture or normal records of the fast path as rows and check the face indices
% that address them.
% -------------------------------------------------------------------------------------------------------------

% Reject short, uneven or non-finite records.
[bParsed, dRecordValues, dNumRecords] = ReadValueRecords_(charFileText, charRecordName, dNumKept, true);
if dNumRecords > 0 && ~bParsed
    error('LoadShapeMesh:BadObjAuxiliaryRecord', ...
        'OBJ %s records must hold at least %d numbers each, with the same count in every record.', ...
        charRecordName, dNumKept);
end
if any(~isfinite(dRecordValues), 'all')
    error('LoadShapeMesh:BadObjAuxiliaryRecord', ...
        'OBJ %s records must hold finite numbers.', charRecordName);
end
dValues = transpose(dRecordValues);

% Every face index must address one of the records.
if ~isempty(ui32FaceIds) && (any(ui32FaceIds == 0, 'all') || ...
        max(ui32FaceIds, [], 'all') > size(dValues, 1))
    error('LoadShapeMesh:BadAuxiliaryIndex', ...
        'OBJ face index exceeds the %s records defined in the file.', charRecordName);
end
end

function [bParsed, dValues, dNumRecords] = ReadValueRecords_(charFileText, charRecordName, dNumKept, ...
        bAllowManyRuns)
%% DESCRIPTION
% Read all v, vt or vn records with the value count of the first record and keep the first
% dNumKept values of each as one column. Extra values, such as vertex colours, are skipped.
% bParsed is false when there is no record or a record holds another number of values.
% bAllowManyRuns is passed to ReadRecordRuns_.
% -------------------------------------------------------------------------------------------------------------

[dStarts, dEnds] = regexp(charFileText, ['^[ \t]*', charRecordName, '[ \t]+[^\r\n]*\r?$'], ...
    'start', 'end', 'lineanchors');
dNumRecords = numel(dStarts);
bParsed = false;
dValues = zeros(dNumKept, 0);
if dNumRecords == 0
    return
end

charFirstRecord = strtrim(charFileText(dStarts(1):dEnds(1)));
dValuesPerRecord = numel(sscanf(charFirstRecord(numel(charRecordName) + 1:end), '%f'));
if dValuesPerRecord < dNumKept
    return
end

charFormat = [' ', charRecordName, repmat(' %f', 1, dValuesPerRecord)];
[bParsed, dRecordValues] = ReadRecordRuns_(charFileText, dStarts, dEnds, ...
    charFormat, dValuesPerRecord, 1:dNumKept, false, bAllowManyRuns);
if bParsed
    dValues = dRecordValues;
end
end

function [bParsed, varValues] = ReadRecordRuns_(charFileText, dStarts, dEnds, charFormat, ...
        dValuesPerRecord, dKeptRows, bUnsignedValues, bAllowManyRuns)
%% DESCRIPTION
% Read records with one sscanf call per run of adjacent records, at most 250000 records per
% call, and keep rows dKeptRows of each record: uint32 for unsigned values, double otherwise.
% bParsed is false when a call reads fewer values than expected or leaves text unread,
% which flags records outside the format, or when an unsigned value carries a sign. Without
% bAllowManyRuns, more than 10000 runs also give false, because the general parser is faster.
% -------------------------------------------------------------------------------------------------------------

bParsed = false;
dNumRecords = numel(dStarts);
if bUnsignedValues
    varValues = zeros(numel(dKeptRows), dNumRecords, 'uint32');
else
    varValues = zeros(numel(dKeptRows), dNumRecords);
end

% Split runs where other records separate two records; adjacent matches are 2 characters apart.
dRunBreaks = find(dStarts(2:end) - dEnds(1:end - 1) > 3);
dRunFirsts = [1, dRunBreaks + 1];
dRunLasts = [dRunBreaks, dNumRecords];

% Records interleaved one per run would cost one call each; the general parser handles them.
if numel(dRunFirsts) > 10000 && ~bAllowManyRuns
    return
end

% Scan each run in blocks of at most 250000 records to bound the sscanf payload.
dMaxRecordsPerCall = 250000;
for idxRun = 1:numel(dRunFirsts)
    for dBlockFirst = dRunFirsts(idxRun):dMaxRecordsPerCall:dRunLasts(idxRun)
        dBlockLast = min(dBlockFirst + dMaxRecordsPerCall - 1, dRunLasts(idxRun));
        charBlock = charFileText(dStarts(dBlockFirst):dEnds(dBlockLast));

        % sscanf maps "-1" to the largest unsigned value and accepts "+1", so signs are caught here.
        if bUnsignedValues && any(charBlock == '-' | charBlock == '+')
            return
        end

        % A partial scan or trailing text leaves the file to the general parser.
        [dBlockValues, dNumRead, ~, dNextIndex] = sscanf(charBlock, charFormat, ...
            [dValuesPerRecord, Inf]);
        dNumBlockRecords = dBlockLast - dBlockFirst + 1;
        if dNumRead ~= dValuesPerRecord * dNumBlockRecords || ...
                ~all(isspace(charBlock(dNextIndex:end)))
            return
        end
        varValues(:, dBlockFirst:dBlockLast) = dBlockValues(dKeptRows, :);
    end
end
bParsed = true;
end

function bMatches = IsObjRecord_(charLine, charRecordName)
bMatches = startsWith(charLine, [charRecordName, ' ']) || ...
    startsWith(charLine, [charRecordName, sprintf('\t')]);
end

function bIgnored = IsIgnoredObjRecord_(charLine)
cellIgnoredRecords = {'vt', 'vn', 'vp', 'o', 'g', 's', 'usemtl', 'mtllib'};
bIgnored = false;
for ui32RecordIdx = uint32(1):uint32(numel(cellIgnoredRecords))
    if IsObjRecord_(charLine, cellIgnoredRecords{double(ui32RecordIdx)})
        bIgnored = true;
        return
    end
end
end

function ui32VertexIds = ParseObjFace_(charFaceText, ui32NumVertices)
cellFaceTokens = regexp(strtrim(charFaceText), '\s+', 'split');
ui32VertexIds = zeros(numel(cellFaceTokens), 1, 'uint32');

for ui32TokenIdx = uint32(1):uint32(numel(cellFaceTokens))
    % Geometry uses the first slash-delimited field; texture and normal indices are ignored.
    cellTokenParts = regexp(cellFaceTokens{double(ui32TokenIdx)}, '/', 'split');
    dRawIndex = str2double(cellTokenParts{1});
    if ~isfinite(dRawIndex) || dRawIndex == 0.0 || dRawIndex ~= fix(dRawIndex)
        error('LoadShapeMesh:BadFaceIndex', ...
            'OBJ face indices must be finite nonzero integers.');
    end

    if dRawIndex < 0.0
        dRawIndex = double(ui32NumVertices) + 1.0 + dRawIndex;
    end

    % Relative indices are resolved against vertices defined before this face.
    if dRawIndex < 1.0 || dRawIndex > double(ui32NumVertices)
        error('LoadShapeMesh:BadFaceIndex', ...
            'OBJ face index exceeds the vertices defined before the face.');
    end

    ui32VertexIds(double(ui32TokenIdx)) = uint32(dRawIndex);
end
end

function ui32Triangles = TriangulateObjPolygon_(ui32PolygonVertexIds, dVerticesPos)
%% DESCRIPTION
% Ear-clip a simple planar OBJ polygon in its dominant projection plane.
% -------------------------------------------------------------------------------------------------------------

% Scale geometric tolerances to the polygon while retaining an absolute floor.
dPolygonVertices = dVerticesPos(double(ui32PolygonVertexIds), :);
dMeshScale = max(max(dPolygonVertices, [], 1) - min(dPolygonVertices, [], 1));
dLengthTolerance = max(100.0 .* eps(max(max(abs(dPolygonVertices), [], 'all'), 1.0)), ...
    1.0e-12 .* max(dMeshScale, 1.0));

% Newell's method supplies a stable polygon normal without assuming a convex face.
dNextVertices = dPolygonVertices([2:end, 1], :);
dNewellNormal = sum(cross(dPolygonVertices, dNextVertices, 2), 1);
dNormalNorm = norm(dNewellNormal);
if dNormalNorm <= dLengthTolerance * max(dMeshScale, 1.0)
    error('LoadShapeMesh:BadObjFace', ...
        'OBJ polygon is degenerate or self-intersecting.');
end

% Enforce planarity before reducing the polygon to a two-dimensional problem.
dUnitNormal = dNewellNormal ./ dNormalNorm;
dPlaneDistance = abs((dPolygonVertices - dPolygonVertices(1, :)) * transpose(dUnitNormal));
if max(dPlaneDistance) > dLengthTolerance
    error('LoadShapeMesh:BadObjFace', 'OBJ polygon vertices must be coplanar.');
end

% Drop the dominant normal dimension to maximize projected area and numerical stability.
[~, dDropDimension] = max(abs(dUnitNormal));
ui32KeepDimensions = setdiff(uint32(1:3), uint32(dDropDimension), 'stable');
dPolygon2d = dPolygonVertices(:, double(ui32KeepDimensions));
dNext2d = dPolygon2d([2:end, 1], :);
dSignedDoubleArea = sum(dPolygon2d(:, 1) .* dNext2d(:, 2) - ...
    dNext2d(:, 1) .* dPolygon2d(:, 2));
dAreaTolerance = max(100.0 .* eps(max(abs(dSignedDoubleArea), 1.0)), ...
    1.0e-14 .* max(dMeshScale .* dMeshScale, 1.0));
if abs(dSignedDoubleArea) <= dAreaTolerance
    error('LoadShapeMesh:BadObjFace', 'OBJ polygon has zero projected area.');
end

dWindingSign = sign(dSignedDoubleArea);

% Remove one valid ear per pass while preserving the source winding.
ui32NumPolygonVertices = uint32(numel(ui32PolygonVertexIds));
ui32Remaining = uint32(1):ui32NumPolygonVertices;
ui32Triangles = zeros(double(ui32NumPolygonVertices - uint32(2)), 3, 'uint32');
ui32TriangleCount = uint32(0);

while numel(ui32Remaining) > 3
    bFoundEar = false;

    for ui32RemainingIdx = uint32(1):uint32(numel(ui32Remaining))
        ui32PreviousIdx = ui32Remaining(mod(double(ui32RemainingIdx) - 2, numel(ui32Remaining)) + 1);
        ui32CurrentIdx = ui32Remaining(double(ui32RemainingIdx));
        ui32NextIdx = ui32Remaining(mod(double(ui32RemainingIdx), numel(ui32Remaining)) + 1);

        dPrevious = dPolygon2d(double(ui32PreviousIdx), :);
        dCurrent = dPolygon2d(double(ui32CurrentIdx), :);
        dNext = dPolygon2d(double(ui32NextIdx), :);

        % A reflex or numerically flat corner cannot be an ear for this winding.
        dEarCross = Cross2d_(dCurrent - dPrevious, dNext - dCurrent);
        if dWindingSign * dEarCross <= dAreaTolerance
            continue
        end

        ui32OtherIndices = setdiff(ui32Remaining, ...
            [ui32PreviousIdx, ui32CurrentIdx, ui32NextIdx], 'stable');
        bContainsOtherVertex = false;

        % An ear is valid only when no other remaining vertex lies inside it.
        for ui32OtherIdx = ui32OtherIndices
            if IsPointInTriangle2d_(dPolygon2d(double(ui32OtherIdx), :), ...
                    dPrevious, dCurrent, dNext, dWindingSign, dAreaTolerance)
                bContainsOtherVertex = true;
                break
            end
        end
        if bContainsOtherVertex
            continue
        end

        % Emit the ear in source-index space, then remove its center from the polygon.
        ui32TriangleCount = ui32TriangleCount + uint32(1);
        ui32Triangles(double(ui32TriangleCount), :) = ui32PolygonVertexIds( ...
            double([ui32PreviousIdx, ui32CurrentIdx, ui32NextIdx]));
        ui32Remaining(double(ui32RemainingIdx)) = [];
        bFoundEar = true;
        break
    end

    if ~bFoundEar
        error('LoadShapeMesh:BadObjFace', ...
            'OBJ polygon must be simple and triangulable.');
    end
end

% The final three vertices form the last triangle without another search pass.
ui32TriangleCount = ui32TriangleCount + uint32(1);
ui32Triangles(double(ui32TriangleCount), :) = ui32PolygonVertexIds(double(ui32Remaining));
end

function dCross = Cross2d_(dVector1, dVector2)
dCross = dVector1(1) .* dVector2(2) - dVector1(2) .* dVector2(1);
end

function bInside = IsPointInTriangle2d_(dPoint, dVertex1, dVertex2, dVertex3, ...
        dWindingSign, dTolerance)
dCross1 = dWindingSign * Cross2d_(dVertex2 - dVertex1, dPoint - dVertex1);
dCross2 = dWindingSign * Cross2d_(dVertex3 - dVertex2, dPoint - dVertex2);
dCross3 = dWindingSign * Cross2d_(dVertex1 - dVertex3, dPoint - dVertex3);
bInside = all([dCross1, dCross2, dCross3] >= -dTolerance);
end

function [dVerticesPos, ui32FaceVertexIds] = ReadStl_(charMeshPath)
%% DESCRIPTION
% Classify STL encoding and dispatch to the matching parser.
% -------------------------------------------------------------------------------------------------------------

strFileInfo = dir(charMeshPath);
dFileSizeBytes = double(strFileInfo.bytes);
[bBinaryStl, bAsciiStl, dExpectedBinaryBytes] = ClassifyStl_( ...
    charMeshPath, dFileSizeBytes);

if bBinaryStl
    [dVerticesPos, ui32FaceVertexIds] = ReadBinaryStl_(charMeshPath);
elseif bAsciiStl
    [dVerticesPos, ui32FaceVertexIds] = ReadAsciiStl_(charMeshPath);
elseif dExpectedBinaryBytes > dFileSizeBytes
    error('LoadShapeMesh:TruncatedBinaryStl', ...
        'Binary STL triangle count requires %.0f bytes, but the file contains %.0f bytes.', ...
        dExpectedBinaryBytes, dFileSizeBytes);
else
    error('LoadShapeMesh:BinaryStlSizeMismatch', ...
        'Binary STL file size does not match its triangle-count header.');
end
end

function [bBinaryStl, bAsciiStl, dExpectedBinaryBytes] = ClassifyStl_( ...
        charMeshPath, dFileSizeBytes)
%% DESCRIPTION
% Prefer an exact binary-size match because a binary header may begin with `solid`.
% -------------------------------------------------------------------------------------------------------------

bBinaryStl = false;
bAsciiStl = false;
dExpectedBinaryBytes = inf;

i32FileId = fopen(charMeshPath, 'r', 'ieee-le');
if i32FileId < 0
    error('LoadShapeMesh:OpenFailed', 'Could not open STL file: %s', charMeshPath);
end
objCleanup = onCleanup(@() fclose(i32FileId));
ui8Prefix = fread(i32FileId, min(84.0, dFileSizeBytes), 'uint8=>uint8');

% A complete binary STL has an exact size implied by its triangle count.
if dFileSizeBytes >= 84.0
    fseek(i32FileId, 80, 'bof');
    ui32NumTriangles = fread(i32FileId, 1, 'uint32=>uint32');
    dExpectedBinaryBytes = 84.0 + 50.0 .* double(ui32NumTriangles);
    bBinaryStl = dExpectedBinaryBytes == dFileSizeBytes;
end

% Interpret `solid` as ASCII only after excluding an exact binary layout.
charPrefix = lower(strtrim(char(transpose(ui8Prefix))));
bAsciiStl = ~bBinaryStl && startsWith(charPrefix, 'solid');

if dFileSizeBytes < 84.0 && ~bAsciiStl
    dExpectedBinaryBytes = 84.0;
end
end

function [dVerticesPos, ui32FaceVertexIds] = ReadAsciiStl_(charMeshPath)
%% DESCRIPTION
% Parse the ASCII STL grammar with explicit facet and loop state.
% -------------------------------------------------------------------------------------------------------------

i32FileId = fopen(charMeshPath, 'r');
if i32FileId < 0
    error('LoadShapeMesh:OpenFailed', 'Could not open ASCII STL file: %s', charMeshPath);
end
objCleanup = onCleanup(@() fclose(i32FileId));

dVerticesTmp = zeros(3000, 3);
ui32NumVertices = uint32(0);
ui32NumFacets = uint32(0);
ui32FacetVertexCount = uint32(0);
bInsideFacet = false;
bInsideLoop = false;

% Track grammar state so malformed ordering fails at the offending record.
while true
    charLine = fgetl(i32FileId);
    if ~ischar(charLine)
        break
    end

    charLine = strtrim(charLine);
    charLowerLine = lower(charLine);

    if isempty(charLine) || strcmp(charLowerLine, 'solid') || ...
            startsWith(charLowerLine, 'solid ')
        continue
    elseif startsWith(charLowerLine, 'facet normal ')
        if bInsideFacet || bInsideLoop
            error('LoadShapeMesh:BadAsciiStl', ...
                'ASCII STL contains nested facet declarations.');
        end

        bInsideFacet = true;
        ui32FacetVertexCount = uint32(0);
    elseif strcmp(charLowerLine, 'outer loop')
        if ~bInsideFacet || bInsideLoop
            error('LoadShapeMesh:BadAsciiStl', ...
                'ASCII STL outer loop is outside a facet.');
        end

        bInsideLoop = true;
    elseif startsWith(charLowerLine, 'vertex ')
        if ~bInsideFacet || ~bInsideLoop
            error('LoadShapeMesh:BadAsciiStl', ...
                'ASCII STL vertex is outside a facet loop.');
        end
        dVertex = sscanf(charLine(7:end), '%f');
        if numel(dVertex) ~= 3 || any(~isfinite(dVertex))
            error('LoadShapeMesh:BadAsciiStl', ...
                'ASCII STL vertex must contain three finite coordinates.');
        end

        ui32FacetVertexCount = ui32FacetVertexCount + uint32(1);
        if ui32FacetVertexCount > uint32(3)
            error('LoadShapeMesh:BadAsciiStl', ...
                'ASCII STL facets must contain exactly three vertices.');
        end
        ui32NumVertices = ui32NumVertices + uint32(1);
        dVerticesTmp = EnsureDoubleRows_(dVerticesTmp, ui32NumVertices);
        dVerticesTmp(double(ui32NumVertices), :) = transpose(dVertex);
    elseif strcmp(charLowerLine, 'endloop')
        if ~bInsideLoop || ui32FacetVertexCount ~= uint32(3)
            error('LoadShapeMesh:BadAsciiStl', ...
                'ASCII STL loop must end after exactly three vertices.');
        end

        bInsideLoop = false;
    elseif strcmp(charLowerLine, 'endfacet')
        if ~bInsideFacet || bInsideLoop || ui32FacetVertexCount ~= uint32(3)
            error('LoadShapeMesh:BadAsciiStl', ...
                'ASCII STL facet termination is incomplete or out of order.');
        end

        bInsideFacet = false;
        ui32NumFacets = ui32NumFacets + uint32(1);
    elseif startsWith(charLowerLine, 'endsolid')
        if bInsideFacet || bInsideLoop
            error('LoadShapeMesh:BadAsciiStl', ...
                'ASCII STL ended before closing its final facet.');
        end
    else
        error('LoadShapeMesh:BadAsciiStl', ...
            'Unsupported ASCII STL record: %s', charLine);
    end
end

% A valid file contains one closed three-vertex loop per completed facet.
if bInsideFacet || bInsideLoop || ui32NumFacets == uint32(0) || ...
        double(ui32NumVertices) ~= 3.0 * double(ui32NumFacets)
    error('LoadShapeMesh:BadAsciiStl', 'ASCII STL facet structure is incomplete.');
end

% ASCII STL repeats vertices per facet, so faces map to consecutive triples.
dVerticesPos = dVerticesTmp(1:double(ui32NumVertices), :);
ui32FaceVertexIds = uint32(reshape(1:double(ui32NumVertices), 3, []).');
end

function [dVerticesPos, ui32FaceVertexIds] = ReadBinaryStl_(charMeshPath)
%% DESCRIPTION
% Parse fixed-width little-endian binary STL triangle records.
% -------------------------------------------------------------------------------------------------------------

i32FileId = fopen(charMeshPath, 'r', 'ieee-le');
if i32FileId < 0
    error('LoadShapeMesh:OpenFailed', 'Could not open binary STL file: %s', charMeshPath);
end
objCleanup = onCleanup(@() fclose(i32FileId));

% Skip the descriptive header and allocate one independent vertex triple per face.
fread(i32FileId, 80, 'uint8');
ui32NumTriangles = fread(i32FileId, 1, 'uint32=>uint32');
dVerticesPos = zeros(double(ui32NumTriangles) .* 3, 3);
ui32FaceVertexIds = zeros(double(ui32NumTriangles), 3, 'uint32');

for ui32TriangleIdx = uint32(1):ui32NumTriangles
    % Consume the complete 50-byte record, retaining geometry and validating truncation.
    [~, dNormalValuesRead] = fread(i32FileId, 3, 'float32');
    [dTriangleVertices, dVertexValuesRead] = fread(i32FileId, [3, 3], 'float32=>double');
    [~, dAttributeValuesRead] = fread(i32FileId, 1, 'uint16');
    if dNormalValuesRead ~= 3.0 || dVertexValuesRead ~= 9.0 || dAttributeValuesRead ~= 1.0
        error('LoadShapeMesh:TruncatedBinaryStl', ...
            'Binary STL triangle record %u is incomplete.', ui32TriangleIdx);
    end

    % Preserve face order by assigning each record to a consecutive vertex triple.
    ui32VertexStart = (ui32TriangleIdx - uint32(1)) .* uint32(3) + uint32(1);
    ui32VertexIds = ui32VertexStart:ui32VertexStart + uint32(2);
    dVerticesPos(double(ui32VertexIds), :) = transpose(dTriangleVertices);
    ui32FaceVertexIds(double(ui32TriangleIdx), :) = ui32VertexIds;
end
end

function [dVerticesPos, ui32FaceVertexIds] = RepairMesh_( ...
        dVerticesPos, ui32FaceVertexIds, charMeshPath)
%% DESCRIPTION
% Weld exact duplicates, reject degenerate faces, and compact unreferenced vertices.
% -------------------------------------------------------------------------------------------------------------

% Remap all faces through one deterministic exact-coordinate vertex set.
[dVerticesPos, ~, dVertexMap] = unique(dVerticesPos, 'rows');
ui32FaceVertexIds = reshape(uint32(dVertexMap(double(ui32FaceVertexIds))), ...
    size(ui32FaceVertexIds));

% Remove repeated-index and near-zero-area triangles using a mesh-scaled tolerance.
dMeshExtent = max(max(dVerticesPos, [], 1) - min(dVerticesPos, [], 1));
dAreaScale = max(dMeshExtent .* dMeshExtent, realmin);
dAreaTolerance = 100.0 .* eps(dAreaScale);

dVertex1 = dVerticesPos(double(ui32FaceVertexIds(:, 1)), :);
dVertex2 = dVerticesPos(double(ui32FaceVertexIds(:, 2)), :);
dVertex3 = dVerticesPos(double(ui32FaceVertexIds(:, 3)), :);

bDistinctIndices = ui32FaceVertexIds(:, 1) ~= ui32FaceVertexIds(:, 2) & ...
    ui32FaceVertexIds(:, 1) ~= ui32FaceVertexIds(:, 3) & ...
    ui32FaceVertexIds(:, 2) ~= ui32FaceVertexIds(:, 3);
dDoubleArea = vecnorm(cross(dVertex2 - dVertex1, dVertex3 - dVertex1, 2), 2, 2);
ui32FaceVertexIds = ui32FaceVertexIds(bDistinctIndices & dDoubleArea > dAreaTolerance, :);

if isempty(ui32FaceVertexIds)
    error('LoadShapeMesh:DegenerateMesh', ...
        'Shape mesh has no nondegenerate triangles: %s', charMeshPath);
end

% Compact the surviving vertex set and rewrite faces to contiguous one-based indices.
[dVerticesPos, ui32FaceVertexIds] = CompactShapeMeshVertices(dVerticesPos, ui32FaceVertexIds);
end

function ValidateMesh_(dVerticesPos, ui32FaceVertexIds, charMeshPath)
%% DESCRIPTION
% Enforce the format-independent geometry contract before optional repair.
% -------------------------------------------------------------------------------------------------------------

if isempty(dVerticesPos) || isempty(ui32FaceVertexIds)
    error('LoadShapeMesh:EmptyMesh', ...
        'Shape mesh has no usable triangles: %s', charMeshPath);
end

if any(~isfinite(dVerticesPos), 'all')
    error('LoadShapeMesh:BadVertex', ...
        'Shape mesh contains non-finite vertex coordinates: %s', charMeshPath);
end

if max(ui32FaceVertexIds, [], 'all') > uint32(size(dVerticesPos, 1))
    error('LoadShapeMesh:BadFaceIndex', ...
        'Shape mesh face index exceeds vertex count: %s', charMeshPath);
end
end

function dRows = EnsureDoubleRows_(dRows, ui32RequiredRows)
if ui32RequiredRows <= uint32(size(dRows, 1))
    return
end

% Double capacity so record-wise parsing remains amortized linear.
dRows(end + 1:double(ui32RequiredRows) * 2, :) = 0.0;
end

function ui32Rows = EnsureUintRows_(ui32Rows, ui32RequiredRows)
if ui32RequiredRows <= uint32(size(ui32Rows, 1))
    return
end

% Double capacity so polygon triangulation does not reallocate for every face.
ui32Rows(end + 1:double(ui32RequiredRows) * 2, :) = uint32(0);
end
