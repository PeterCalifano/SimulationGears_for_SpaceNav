function ui64GeometryKey = TriangleBatchGeometryKey(ui32TriangleCount, dVertex0, dEdge1, dEdge2, ...
    dNodeMin, dNodeMax, ui32NodeLeft, ui32NodeRight, ui32LeafStart, ui32LeafCount, ...
    ui32TriangleOrder, ui32NodeCount, bUseBvh) %#codegen
%% SIGNATURE
% ui64GeometryKey = TriangleBatchGeometryKey(ui32TriangleCount,dVertex0,dEdge1,dEdge2,...)
% -------------------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Identify MATLAB array storage without reading or copying geometry contents. Direct numeric arguments
% make the generated MEX gateway alias input buffers instead of importing struct fields. Include every address,
% column count and active scalar header. The generated host adapter MUST retain the input struct until its
% key is replaced: MATLAB copy-on-write then prevents modification and address reuse beneath a live key.
% This is an identity key, not a content hash. Distinct allocations safely cause a fresh preparation even
% when their values match. This entry point is for generated MEX use only.
% -------------------------------------------------------------------------------------------------------------
%% INPUT
% ui32TriangleCount/NodeCount/bUseBvh   Active prepared header.
% dVertex0/dEdge1/dEdge2               (3,T) retained triangle buffers.
% dNodeMin/dNodeMax                    (3,M) retained BVH bounds.
% ui32NodeLeft/Right/LeafStart/LeafCount (1,M) retained node indices.
% ui32TriangleOrder                   (1,T) retained source permutation.
% -------------------------------------------------------------------------------------------------------------
%% OUTPUT
% ui64GeometryKey   (1,23) ten buffer addresses, ten column counts, triangle/node counts and BVH selection.
% -------------------------------------------------------------------------------------------------------------
%% CHANGELOG
% 17-11-2026  Pietro Califano, Codex (GPT-6.1)  Identify retained geometry through copy-on-write storage.
% -------------------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% private/TriangleBatchArrayIdentity.h; MATLAB Coder MEX array aliases and MATLAB copy-on-write semantics.
% -------------------------------------------------------------------------------------------------------------
arguments (Input)
    ui32TriangleCount (1,1) uint32
    dVertex0 (3,:) double
    dEdge1 (3,:) double
    dEdge2 (3,:) double
    dNodeMin (3,:) double
    dNodeMax (3,:) double
    ui32NodeLeft (1,:) uint32
    ui32NodeRight (1,:) uint32
    ui32LeafStart (1,:) uint32
    ui32LeafCount (1,:) uint32
    ui32TriangleOrder (1,:) uint32
    ui32NodeCount (1,1) uint32
    bUseBvh (1,1) logical
end
arguments (Output)
    ui64GeometryKey (1,23) uint64
end

%% Function code
% Allow only generated code, which can read buffer addresses through the C header
assert(~coder.target('MATLAB'), 'TriangleBatchGeometryKey:MexOnly', ...
    'Use the generated batch facade to manage retained geometry identities.');

coder.cinclude('TriangleBatchArrayIdentity.h');
ui64GeometryKey = zeros(1, 23, 'uint64');

% Borrow each heterogeneous numeric argument directly; never assemble an imported struct or cell payload.
ui64GeometryKey(1) = ArrayAddress_(dVertex0);
ui64GeometryKey(2) = ArrayAddress_(dEdge1);
ui64GeometryKey(3) = ArrayAddress_(dEdge2);
ui64GeometryKey(4) = ArrayAddress_(dNodeMin);
ui64GeometryKey(5) = ArrayAddress_(dNodeMax);
ui64GeometryKey(6) = ArrayAddress_(ui32NodeLeft);
ui64GeometryKey(7) = ArrayAddress_(ui32NodeRight);
ui64GeometryKey(8) = ArrayAddress_(ui32LeafStart);
ui64GeometryKey(9) = ArrayAddress_(ui32LeafCount);
ui64GeometryKey(10) = ArrayAddress_(ui32TriangleOrder);

% Append the column count of each buffer
ui64GeometryKey(11:20) = uint64([size(dVertex0, 2), size(dEdge1, 2), size(dEdge2, 2), ...
    size(dNodeMin, 2), size(dNodeMax, 2), size(ui32NodeLeft, 2), size(ui32NodeRight, 2), ...
    size(ui32LeafStart, 2), size(ui32LeafCount, 2), size(ui32TriangleOrder, 2)]);

% Append the active header values, so a header change also changes the key
ui64GeometryKey(21:23) = uint64([ui32TriangleCount, ui32NodeCount, uint32(bUseBvh)]);
end

function ui64Address = ArrayAddress_(dOrUi32Array)
%% SIGNATURE
% ui64Address = ArrayAddress_(dOrUi32Array)
% -------------------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Pass a numeric variable by read-only reference; coder.rref requires a variable rather than a struct field.
% Do not cast or reshape this polymorphic input, because its original buffer identity is required.
% -------------------------------------------------------------------------------------------------------------
%% INPUT
% dOrUi32Array     Original double or uint32 geometry array, validated by the generated MEX gateway.
% -------------------------------------------------------------------------------------------------------------
%% OUTPUT
% ui64Address      Opaque buffer address while the host retains the original input.
% -------------------------------------------------------------------------------------------------------------
%% CHANGELOG
% 17-11-2026  Pietro Califano, Codex (GPT-6.1)  Borrow heterogeneous geometry buffers without conversion.
% -------------------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% TriangleBatchArrayIdentity.h; MATLAB Coder read-only reference support.
% -------------------------------------------------------------------------------------------------------------
arguments (Input)
    dOrUi32Array
end
arguments (Output)
    ui64Address (1,1) uint64
end

%% Function code
% Return zero for an empty array, whose data pointer may be null
coder.inline('always');
ui64Address = uint64(0);
if ~isempty(dOrUi32Array)
    ui64Address = coder.ceval('TriangleBatchArrayAddress', coder.rref(dOrUi32Array));
end
end
