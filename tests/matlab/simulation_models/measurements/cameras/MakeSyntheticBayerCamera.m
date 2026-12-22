function objCamera = MakeSyntheticBayerCamera(cellMetadata, options)
%% SIGNATURE
% objCamera = MakeSyntheticBayerCamera(cellMetadata, Name=Value)
% --------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Build a small camera with a complete synthetic GRBG detector for the CSensorCamera tests: 128x128
% pixels of 2.2 um, 12 bits, 2 e-/DN, 64 DN offset, equal response in each band and no optics.
% --------------------------------------------------------------------------------------------------
%% INPUT
% cellMetadata     SCameraSensorMetadata name and value pairs that replace the values below.
% dFocal_px        Focal length in pixels. The default is a 50 mm lens.
% dPrincipal_px    Principal point [x, y] in pixels. The default is the image centre.
% --------------------------------------------------------------------------------------------------
%% OUTPUT
% objCamera        Camera with sensor metadata.
% --------------------------------------------------------------------------------------------------
%% CHANGELOG
% 18-12-2026  Pietro Califano, Claude (Opus 5.5)  Define the detector in testSensorIntegration.
% 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Share it between the camera tests.
% --------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% CCameraIntrinsics, SCameraSensorMetadata, EnumBayerPattern, EnumLightCollectionModel.
% --------------------------------------------------------------------------------------------------

%% Function code
arguments (Input)
    cellMetadata (1,:) cell = {}
    options.dFocal_px (1,1) double = 50 / 0.0022
    options.dPrincipal_px (1,2) double = [64.5, 64.5]
end
arguments (Output)
    objCamera (1,1) CCameraIntrinsics
end

% MATLAB uses the last value of a repeated name, so the caller's pairs come last.
objCamera = CCameraIntrinsics(options.dFocal_px * [1, 1], options.dPrincipal_px, [128, 128]);
objCamera.objSensorMetadata = SCameraSensorMetadata( ...
    'dGainElectronsPerDN', 2, ...
    'dReadNoiseSigmaElectrons', 5, ...
    'dDarkCurrentElectronsPerSec', 0, ...
    'dFullWellElectrons', 6300, ...
    'dDetectorBitDepth', 12, ...
    'dOffsetElectrons', 128, ...
    'dExposureLimits_s', [0.0001, 0.001], ...
    'dPixelPitchMicrometers', [2.2, 2.2], ...
    'dFNumber', 2.8, ...
    'dQuantumEfficiencyWavelengthNm', [400, 700], ...
    'charWavebandNames', ["red", "green", "blue"], ...
    'dWavebandQuantumEfficiency', 0.5*ones(2, 3), ...
    'enumBayerPattern', EnumBayerPattern.GRBG, ...
    'enumLightCollectionModel', EnumLightCollectionModel.PARAXIAL, ...
    cellMetadata{:});
end
