function tests = testDatasetConversionFromSimStates
% Function-based tests for conversions between datasets and CSimulationState arrays.
% -------------------------------------------------------------------------------------------------------------
%% CHANGELOG
% 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Call the intermediate representation with its current
%                                                 interface and remove the search for other checkouts.
%                                                 Merge testReferenceImagesDatasetRates.
% 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Convert an image dataset to states and back. Check
%                                                 the pose in target and body axes.
% -------------------------------------------------------------------------------------------------------------
tests = functiontests(localfunctions);
end

function testRoundTripConversion(testCase)
[objDataset, data] = buildReferenceDataset();

[arrSimStates, dManStartOut, dManDeltaVOut, dManTimegridsOut] = SReferenceMissionDesign.toSimulationStates(objDataset);

objDatasetRoundtrip = SReferenceMissionDesign.FromSimulationStates(arrSimStates, ...
                                    "dManoeuvresStartTimestamps", dManStartOut, ...
                                    "dManoeuvresDeltaV_W", dManDeltaVOut, ...
                                    "dManoeuvresTimegrids", dManTimegridsOut, ...
                                    "dEarthPosition_W", data.dEarthPosition_W, ...
                                    "enumWorldFrame", objDataset.enumWorldFrame, ...
                                    "charLengthUnits", objDataset.charLengthUnits, ...
                                    "cellAdditionalBodiesTags", objDataset.cellAdditionalBodiesTags, ...
                                    "cellAdditionalTargetFrames", objDataset.cellAdditionalTargetFrames);

verifyEqual(testCase, numel(arrSimStates), numel(data.dTimestamps));
verifyMissionDatasetMatches(testCase, objDatasetRoundtrip, objDataset, 1e-9);
end

function testIntermediateRepresentationGivesBothDatasets(testCase)
[objDataset, data] = buildReferenceDataset();

[arrSimStates, dManStartOut, dManDeltaVOut, dManTimegridsOut] = SReferenceMissionDesign.toSimulationStates(objDataset);

assumeTrue(testCase, exist('cameraIntrinsics', 'class') == 8, 'cameraIntrinsics not available.');
objCamera = buildCamera();
bImageAcquisitionMask = logical([1, 0, 1]);

objIntermediate = SDatasetFromSimStateIntermediateRepr( ...
    uint32(numel(arrSimStates)), ...
    arrSimStates, ...
    objCamera, ...
    char(string(objDataset.enumWorldFrame)), ...
    objDataset.charLengthUnits, ...
    bImageAcquisitionMask, ...
    dManTimegridsOut, ...
    dManStartOut, ...
    dManDeltaVOut, ...
    data.dEarthPosition_W, ...
    objDataset.cellAdditionalBodiesTags, ...
    objDataset.cellAdditionalTargetFrames);

objDatasetFromIntermediate = SReferenceMissionDesign.FromSimStatesIntermediateRepr(objIntermediate);

verifyMissionDatasetMatches(testCase, objDatasetFromIntermediate, objDataset, 1e-9);

objImagesDataset = SReferenceImagesDataset.FromSimStatesIntermediateRepr(objIntermediate);

verifyEqual(testCase, string(objImagesDataset.enumWorldFrame), string(objDataset.enumWorldFrame));
verifyEqual(testCase, objImagesDataset.dPosSC_W, objDataset.dPosSC_W, 'AbsTol', 1e-9);
verifyEqual(testCase, objImagesDataset.dVelSC_W, objDataset.dVelSC_W, 'AbsTol', 1e-9);
verifyEqual(testCase, objImagesDataset.dDCM_SCfromW, objDataset.dDCM_SCfromW, 'AbsTol', 1e-9);
verifyEqual(testCase, objImagesDataset.dDCM_TBfromW, objDataset.dDCM_TBfromW, 'AbsTol', 1e-9);
verifyEqual(testCase, objImagesDataset.dTargetPosition_W, objDataset.dTargetPosition_W, 'AbsTol', 1e-9);
verifyEqual(testCase, objImagesDataset.dSunPosition_W, objDataset.dSunPosition_W, 'AbsTol', 1e-9);
verifyEqual(testCase, objImagesDataset.dRelativeTimestamps, objDataset.dRelativeTimestamps, 'AbsTol', 1e-12);
verifyEqual(testCase, objImagesDataset.dManoeuvresStartTimestamps, objDataset.dManoeuvresStartTimestamps);
verifyEqual(testCase, objImagesDataset.dManoeuvresDeltaV_SC, objDataset.dManoeuvresDeltaV_SC);
verifyEqual(testCase, objImagesDataset.objCamera.FocalLength, objCamera.FocalLength, 'AbsTol', 1e-12);
verifyEqual(testCase, objImagesDataset.objCamera.PrincipalPoint, objCamera.PrincipalPoint, 'AbsTol', 1e-12);
verifyEqual(testCase, objImagesDataset.bImageAcquisitionMask, bImageAcquisitionMask);
end

function testImagesDatasetRoundTrip(testCase)
[objMission, data] = buildReferenceDataset();
objImages = SReferenceImagesDataset.FromSReferenceMissionDesign(objMission);
objImages.objCamera = buildCamera();
objImages.bImageAcquisitionMask = logical([1, 0, 1]);

[arrSimStates, dManStart, dManDeltaV, dManTimegrids, objCamera, bMask] = ...
    SReferenceImagesDataset.toSimulationStates(objImages);
verifyEqual(testCase, objCamera.FocalLength, [500, 600]);
verifyEqual(testCase, bMask, logical([1, 0, 1]));

objRoundTrip = SReferenceImagesDataset.FromSimulationStates(arrSimStates, ...
    objCamera=objCamera, ...
    bImageAcquisitionMask=bMask, ...
    dManoeuvresStartTimestamps=dManStart, ...
    dManoeuvresDeltaV_W=dManDeltaV, ...
    dManoeuvresTimegrids=dManTimegrids, ...
    dEarthPosition_W=data.dEarthPosition_W, ...
    enumWorldFrame="IN", ...
    charLengthUnits="km");

verifyMissionDatasetMatches(testCase, objRoundTrip, objImages, 1e-9);
verifyEqual(testCase, objRoundTrip.objCamera.FocalLength, [500, 600]);
verifyEqual(testCase, objRoundTrip.bImageAcquisitionMask, logical([1, 0, 1]));
end

function testSpacecraftPoseInTargetAndBodyAxes(testCase)
% Three quarter turns about different axes. World components of the axes:
%   target, at [10; 0; 0]:            x = +Y, y = -X, z = +Z
%   additional body, at [10; 5; -3]:  x = +Z, y = +Y, z = -X
%   spacecraft, at [10; 5; 0]:        x = +X, y = +Z, z = -Y
% The columns of the expected rotations are the spacecraft axes in the axes of the target or of the body.
dDCM_TBfromW   = [0, 1, 0; -1, 0, 0; 0, 0, 1];
dDCM_BodyFromW = [0, 0, 1; 0, 1, 0; -1, 0, 0];
dDCM_SCfromW   = [1, 0, 0; 0, 0, 1; 0, -1, 0];
objDataset = SReferenceMissionDesign(EnumFrameName.IN, 0, [10; 5; 0; 0; 2; 0], dDCM_TBfromW, [10; 0; 0], ...
    [1.5e11; 0; 0], zeros(3, 1), "dDCM_SCfromW", dDCM_SCfromW);
objDataset.cellAdditionalBodiesPos_W = {[10; 5; -3]};
objDataset.cellAdditionalBodiesDCM_TBfromW = {dDCM_BodyFromW};

objState = SReferenceMissionDesign.toSimulationStates(objDataset);

verifyEqual(testCase, objState.objCameraPose_TB.translation(), [5; 0; 0]);
verifyEqual(testCase, objState.objCameraPose_TB.dVelocity_Frame, [2; 0; 0]);
verifyEqual(testCase, objState.objCameraPose_TB.rotation(), [0, 0, -1; -1, 0, 0; 0, 1, 0], 'AbsTol', 1e-15);

% x of the spacecraft is -z of the body, y is +x and z is -y
verifyEqual(testCase, objState.obj3rdCameraPose_TB(1).translation(), [3; 0; 0]);
verifyEqual(testCase, objState.obj3rdCameraPose_TB(1).rotation(), [0, 1, 0; 0, 0, -1; -1, 0, 0], 'AbsTol', 1e-15);
end

function testImagesDatasetKeepsSourceRates(testCase)
% The attitude is constant, so a rate derived from the attitude samples would be zero. The rates of the source
% are kept, also when they are zero or absent.
for cellRates = {[], zeros(3, 3), [0.1, 0.2, 0.3; -0.4, 0.0, 0.4; 0.0, 0.6, 0.7]}
    objMission = SReferenceMissionDesign(EnumFrameName.IN, [0.0, 15.0, 40.0], ...
        reshape(1.0:18.0, 6, 3), repmat(eye(3), 1, 1, 3), zeros(3, 3), ...
        repmat([1.5e11; 0.0; 0.0], 1, 3), zeros(3, 3), dTargetAngVel_IN=cellRates{1});
    objMission.charLengthUnits = 'm';
    objImages = SReferenceImagesDataset.FromSReferenceMissionDesign(objMission);
    verifyEqual(testCase, objImages.dTargetAngVel_IN, objMission.dTargetAngVel_IN);
    verifyEqual(testCase, objImages.dTimestamps, objMission.dTimestamps);
    verifyEqual(testCase, objImages.dStateSC_W, objMission.dStateSC_W);
    verifyEqual(testCase, objImages.dDCM_TBfromW, objMission.dDCM_TBfromW);
    verifyEqual(testCase, objImages.dSunPosition_W, objMission.dSunPosition_W);
    verifyEqual(testCase, objImages.charLengthUnits, objMission.charLengthUnits);
end
end

function [objDataset, data] = buildReferenceDataset()
data.dTimestamps = [0, 10, 20];
data.dRelativeTimestamps = [0, 12, 25];

data.dPosSC_W = [0, 1, 2; 10, 11, 12; 20, 21, 22];
data.dVelSC_W = [0.1, 0.2, 0.3; 0.4, 0.5, 0.6; 0.7, 0.8, 0.9];
data.dStateSC_W = [data.dPosSC_W; data.dVelSC_W];

data.dDCM_TBfromW = cat(3, rotZ(0.1), rotZ(0.2), rotZ(0.3));
data.dDCM_SCfromW = cat(3, rotZ(-0.1), rotZ(-0.2), rotZ(-0.3));

data.dTargetPosition_W = 100 + data.dPosSC_W;
data.dSunPosition_W    = 1000 + data.dPosSC_W;
data.dEarthPosition_W  = [2, 3, 4; 5, 6, 7; 8, 9, 10];

data.dManoeuvresStartTimestamps = [5, 15];
data.dManoeuvresDeltaV_SC       = [0.1, 0.0; 0.0, 0.2; 0.0, 0.0];
data.dManoeuvresTimegrids       = [];

data.cellAdditionalBodiesPos_W = { ...
    [10, 11, 12; 20, 21, 22; 30, 31, 32], ...
    [100, 110, 120; 200, 210, 220; 300, 310, 320] ...
    };
data.cellAdditionalBodiesDCM_TBfromW = { ...
    cat(3, rotX(0.05), rotX(0.1), rotX(0.15)), ...
    cat(3, rotZ(0.2), rotZ(0.4), rotZ(0.6)) ...
    };
data.cellAdditionalBodiesTags = {"Phobos", "Deimos"};
data.cellAdditionalTargetFrames = {"PHO", "DEI"};
data.charLengthUnits = "km";

objDataset = SReferenceMissionDesign(EnumFrameName.IN, ...
                                     data.dTimestamps, ...
                                     data.dStateSC_W, ...
                                     data.dDCM_TBfromW, ...
                                     data.dTargetPosition_W, ...
                                     data.dSunPosition_W, ...
                                     data.dEarthPosition_W, ...
                                     "dDCM_SCfromW", data.dDCM_SCfromW, ...
                                     "dRelativeTimestamps", data.dRelativeTimestamps, ...
                                     "dManoeuvresStartTimestamps", data.dManoeuvresStartTimestamps, ...
                                     "dManoeuvresDeltaV_SC", data.dManoeuvresDeltaV_SC, ...
                                     "dManoeuvresTimegrids", data.dManoeuvresTimegrids);

objDataset.cellAdditionalBodiesPos_W = data.cellAdditionalBodiesPos_W;
objDataset.cellAdditionalBodiesDCM_TBfromW = data.cellAdditionalBodiesDCM_TBfromW;
objDataset.cellAdditionalBodiesTags = data.cellAdditionalBodiesTags;
objDataset.cellAdditionalTargetFrames = data.cellAdditionalTargetFrames;
objDataset.charLengthUnits = data.charLengthUnits;
end

function verifyMissionDatasetMatches(testCase, actual, expected, tol)
verifyEqual(testCase, string(actual.enumWorldFrame), string(expected.enumWorldFrame));
verifyEqual(testCase, actual.dPosSC_W, expected.dPosSC_W, 'AbsTol', tol);
verifyEqual(testCase, actual.dVelSC_W, expected.dVelSC_W, 'AbsTol', tol);
verifyEqual(testCase, actual.dDCM_SCfromW, expected.dDCM_SCfromW, 'AbsTol', tol);
verifyEqual(testCase, actual.dDCM_TBfromW, expected.dDCM_TBfromW, 'AbsTol', tol);
verifyEqual(testCase, actual.dTargetPosition_W, expected.dTargetPosition_W, 'AbsTol', tol);
verifyEqual(testCase, actual.dSunPosition_W, expected.dSunPosition_W, 'AbsTol', tol);
verifyEqual(testCase, actual.dEarthPosition_W, expected.dEarthPosition_W, 'AbsTol', tol);
verifyEqual(testCase, actual.dRelativeTimestamps, expected.dRelativeTimestamps, 'AbsTol', 1e-12);
verifyEqual(testCase, actual.dManoeuvresStartTimestamps, expected.dManoeuvresStartTimestamps);
verifyEqual(testCase, actual.dManoeuvresDeltaV_SC, expected.dManoeuvresDeltaV_SC);
verifyEqual(testCase, actual.dManoeuvresTimegrids, expected.dManoeuvresTimegrids);
verifyEqual(testCase, string(actual.charLengthUnits), string(expected.charLengthUnits));
verifyEqual(testCase, string(actual.cellAdditionalBodiesTags), string(expected.cellAdditionalBodiesTags));
verifyEqual(testCase, string(actual.cellAdditionalTargetFrames), string(expected.cellAdditionalTargetFrames));

verifyCellArrayEqual(testCase, actual.cellAdditionalBodiesPos_W, expected.cellAdditionalBodiesPos_W, tol);
verifyCellArrayEqual(testCase, actual.cellAdditionalBodiesDCM_TBfromW, expected.cellAdditionalBodiesDCM_TBfromW, tol);
end

function verifyCellArrayEqual(testCase, actual, expected, tol)
verifyEqual(testCase, numel(actual), numel(expected));
for idx = 1:numel(expected)
    verifyEqual(testCase, actual{idx}, expected{idx}, 'AbsTol', tol);
end
end

function objCamera = buildCamera()
objCamera = CCameraIntrinsics([500, 600], [320, 240], [480, 640]);
end

function dDCM = rotZ(theta)
c = cos(theta);
s = sin(theta);
dDCM = [c, -s, 0; s, c, 0; 0, 0, 1];
end

function dDCM = rotX(theta)
c = cos(theta);
s = sin(theta);
dDCM = [1, 0, 0; 0, c, -s; 0, s, c];
end
