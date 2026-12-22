function objTests = testCameraIntrinsicsAlignment()
%% SIGNATURE
% objTests = testCameraIntrinsicsAlignment()
% -------------------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Verify MATLAB [H,W] image order, [fx,fy] focal lengths and metadata copying.
% -------------------------------------------------------------------------------------------------------------
%% INPUT
% None.
% -------------------------------------------------------------------------------------------------------------
%% OUTPUT
% objTests  MATLAB function-test suite.
% -------------------------------------------------------------------------------------------------------------
%% CHANGELOG
% 18-10-2026  Pietro Califano, Codex GPT-6  Check FoV, modern K and metadata preservation.
% 11-11-2026  Pietro Califano, Claude Opus 5.5  Add the standard header.
% 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Check 60 and 90 deg; take the copy cases of
%                                                 testCameraSensorMetadata.
% -------------------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% CCameraIntrinsics, SCameraSensorMetadata.
% -------------------------------------------------------------------------------------------------------------
objTests = functiontests(localfunctions);
end

function testFoVAndModernKUseTheirDeclaredAxisOrders(testCase)
% The image is 480 rows by 800 columns. Focal lengths of 400*sqrt(3) and 240 px give 60 deg across the
% columns and 90 deg across the rows, so a swapped axis shows.
dImageSizeHW_px = [480, 800];
dFocalLength_uv_px = [400*sqrt(3), 240];
objCamera = CCameraIntrinsics(dFocalLength_uv_px, [400.5, 240.5], dImageSizeHW_px, uint32(3));

verifyEqual(testCase, objCamera.GetFovHW(), [pi/2; pi/3], 'AbsTol', 1e-12);
verifyEqual(testCase, objCamera.dMeanIFovInRad, [pi/960; pi/2400], 'AbsTol', 1e-12);
verifyEqual(testCase, objCamera.K, [400*sqrt(3), 0, 400.5; 0, 240, 240.5; 0, 0, 1]);
verifyEqual(testCase, CCameraIntrinsics.computeFovInDegrees( ...
    dImageSizeHW_px(:), dFocalLength_uv_px(:)), [90, 60], 'AbsTol', 1e-12);
end

function testCopyKeepsGeometryAndOwnMetadata(testCase)
% A copy keeps K, the image size and the metadata. Changing the metadata of the copy leaves the original.
objCamera = CCameraIntrinsics([1200, 800], [400.5, 240.5], [480, 800], uint32(3));
objCamera.objSensorMetadata = SCameraSensorMetadata('dGainElectronsPerDN', 42);
objCopy = CCameraIntrinsics.fromCameraIntrinsics(objCamera, uint32(3));

verifyEqual(testCase, objCopy.K, objCamera.K);
verifyEqual(testCase, objCopy.ImageSize, objCamera.ImageSize);
verifyEqual(testCase, objCopy.ui32NumOfChannels, uint32(3));
verifyEqual(testCase, objCopy.objSensorMetadata.dGainElectronsPerDN, 42);
objCopy.objSensorMetadata = SCameraSensorMetadata('dGainElectronsPerDN', 7);
verifyEqual(testCase, objCamera.objSensorMetadata.dGainElectronsPerDN, 42);

% A plain toolbox camera has no metadata to copy.
objCopy = CCameraIntrinsics.fromCameraIntrinsics(cameraIntrinsics([500, 510], [50, 40], [80, 100]));
verifyEqual(testCase, objCopy.K, [500, 0, 50; 0, 510, 40; 0, 0, 1]);
verifyEmpty(testCase, objCopy.objSensorMetadata.dGainElectronsPerDN);
end
