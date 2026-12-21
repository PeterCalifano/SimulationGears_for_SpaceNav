classdef testSensorIntegration < matlab.unittest.TestCase
    %% DESCRIPTION
    % Use a small synthetic plate to measure exposure linearity, shot variance, dark maps and replay.
    % EMVA 1288 Linear 4.0, sections 2.4-2.7 and 6.5-6.6, equations 29, 30 and 50.
    % --------------------------------------------------------------------------------------------------
    %% CHANGELOG
    % 16-12-2026  Pietro Califano, Codex (gpt-6.3-astra)  Exercise exposure and maps through bindings.
    % 18-12-2026  Pietro Califano, Claude (Opus 5.5)  Acquire with and without detector noise.
    % 21-12-2026  Pietro Califano, Claude (Opus 5.5)  Pass the Bayer tile and the light-collection model as enums.
    % --------------------------------------------------------------------------------------------------
    %% DEPENDENCIES
    % Spectra-RT, CSensorCamera, SubmitSpectraFrame, physical/plate.obj.
    % --------------------------------------------------------------------------------------------------

    methods (TestMethodSetup)
        function requireSensor(self)
            self.assumeEqual(getenv('SG_TEST_SENSOR'), '1');
        end
    end

    methods (Test, TestTags = {'NativeSensor'})
        function geometryOnly(self)
            % An off-centre pinhole with unequal axes preserves the supplied units and array order.
            objRenderer = spectra_rt.CSpectralRayTracerWrapper(false);
            objCleanup = onCleanup(@() objRenderer.cleanup());
            objGeometry = spectra_rt.SCameraGeometry(32, 24, [15;17], [12;13], [2;3]);
            objRenderer.configureCameraParameters(objGeometry);
            self.verifyEqual(objRenderer.getCameraFocalLengthEigen_mm(), [15;17]);
            self.verifyEqual(objRenderer.getFilmPixelSizeEigen_um(), [2;3]);
            self.verifyEqual(objRenderer.getFrameBufferSizeEigen(), [32;24]);
            self.verifyFalse(logical(objRenderer.hasSensorConfiguration()));
        end

        function photonTransfer(self)
            % Independent detector draws at identical transport keys cancel spatial variation.
            objRenderer = PlateCamera_();
            objCleanup = onCleanup(@() objRenderer.cleanup());
            objRequest = SImageRequest(uint32(3), int32(1), 0, [0;0;-149597870700], ...
                [0;0;-2], eye(3), zeros(3,1), eye(3));
            dCodes = zeros(128,128,2);
            for dIndex = 1:2
                objRenderer.setDetectorNoise(0, 0, true, uint64(dIndex));
                SubmitSpectraFrame(objRequest, objRenderer, false, 695700000);
                objFrame = objRenderer.captureSensorFrame();
                dCodes(:,:,dIndex) = objFrame.getDigitalCodes();
                delete(objFrame);
            end
            % A Poisson signal at two electrons per code has variance/mean of one half.
            dMean_DN = mean(dCodes, 'all') - 64;
            dDifference_DN = dCodes(:,:,1) - dCodes(:,:,2);
            self.verifyGreaterThan(dMean_DN, 100);
            self.verifyLessThan(max(dCodes(:)), 3214);
            self.verifyEqual(var(dDifference_DN(:)) / (2*dMean_DN), 0.5, 'RelTol', 0.05);
        end

        function commandStep(self)
            % A zero-response stripe stays dark when integration time changes by four orders.
            objRenderer = PlateCamera_();
            objCleanup = onCleanup(@() objRenderer.cleanup());
            objNoise = SImageErrorsPipelineSettings(bAddShotNoise=true);
            self.verifyError(@() AssertHostedCameraNoiseCompatible(objNoise, objRenderer), ...
                'AssertHostedCameraNoiseCompatible:NativeDetectorProvider');
            objRenderer.setDetectorNoise(0, 0, false, uint64(43));
            objRenderer.setDetectorResponseMaps([ones(128,64),zeros(128,64)], [], uint32(0), uint32(0));
            dCommands_s = [1e-6, 1.25e-6, 0.020, 1e-6];
            dCharge_e = zeros(size(dCommands_s));
            for dIndex = 1:numel(dCommands_s)
                objRequest = SImageRequest(uint32(dIndex), int32(dIndex), dIndex, ...
                    [0;0;-149597870700], [0;0;-2], eye(3), zeros(3,1), eye(3), ...
                    dExposure_s=dCommands_s(dIndex));
                objRenderer.setFilmExposureTime_s(objRequest.dExposure_s);
                SubmitSpectraFrame(objRequest, objRenderer, false, 695700000);
                objFrame = objRenderer.captureSensorFrame();
                dCodes = objFrame.getDigitalCodes();
                dCharge_e(dIndex) = mean(objFrame.getExpectedElectrons(), 'all');
                self.verifyEqual(unique(dCodes(:,65:end)), 64);
                if dIndex == 3
                    self.verifyEqual(unique(dCodes(:,1:64)), 3214);
                end
                delete(objFrame);
            end
            self.verifyGreaterThan(dCharge_e(1), 0);
            self.verifyEqual(dCharge_e / dCharge_e(1), dCommands_s / dCommands_s(1), 'RelTol', 0.005);
        end

        function nativeMapsAndReplay(self)
            % At zero sensitivity only the independently programmed dark stripe remains.
            [dFirst, dNext] = AcquireDarkPair_(false);
            self.verifyEqual(dFirst, dNext);
            self.verifyEqual(unique(dFirst(:,1:64)), 64);
            self.verifyEqual(unique(dFirst(:,65:end)), 74);

            % Sampling is keyed by exposure and detector seed, independently of transport.
            [dFirst, dNext] = AcquireDarkPair_(true);
            [dReplay, dNextReplay] = AcquireDarkPair_(true);
            self.verifyEqual(dFirst, dReplay);
            self.verifyEqual(dNext, dNextReplay);
            self.verifyEqual(mean(dFirst(:,65:end) - dFirst(:,1:64), 'all'), 10, 'AbsTol', 0.2);
            dFirst = dFirst - mean(dFirst, 1);
            dNext = dNext - mean(dNext, 1);
            dCorrelation = corrcoef(dFirst(:), dNext(:));
            fprintf('MAP replay corr %.6g\n', dCorrelation(1,2));
            self.verifyLessThan(abs(dCorrelation(1,2)), 3/sqrt(numel(dFirst)));
        end

        function detectorNoiseSwitch(self)
            % Without noise the detector seed has no effect. With noise it changes the codes.
            dClean_DN = AcquirePlate_(false, uint64(1));
            self.verifyEqual(AcquirePlate_(false, uint64(2)), dClean_DN);
            dNoisy_DN = AcquirePlate_(true, uint64(1));
            self.verifyNotEqual(AcquirePlate_(true, uint64(2)), dNoisy_DN);

            % Both modes measure the same plate, so the mean codes agree within one ADC step.
            self.verifyGreaterThan(mean(dClean_DN, 'all'), 100);
            self.verifyLessThan(max(dNoisy_DN, [], 'all'), 3214);
            self.verifyEqual(mean(dNoisy_DN, 'all'), mean(dClean_DN, 'all'), 'AbsTol', 1);
        end

        function noiseModeMismatch(self)
            % Refuse a frame when the renderer noise flag differs from the camera configuration.
            for bEnableDetectorNoise = [false, true]
                [objSensor, objRenderer, objRequest] = PlateSensor_(bEnableDetectorNoise, uint64(1));
                objCleanup = onCleanup(@() objRenderer.cleanup());
                objRenderer.setDetectorNoise(0, 5, ~bEnableDetectorNoise, uint64(1));
                self.verifyError(@() objSensor.acquire(objRequest), 'CSensorCamera:Stale');
                clear objCleanup;
            end
        end
    end
end

function dCodes_DN = AcquirePlate_(bEnableDetectorNoise, ui64Seed)
%% SIGNATURE
% dCodes_DN = AcquirePlate_(bEnableDetectorNoise, ui64Seed)
% --------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Acquire one ADC plane of the plate through CSensorCamera.
% --------------------------------------------------------------------------------------------------
%% INPUT
% bEnableDetectorNoise   Draw the detector noise.
% ui64Seed               Detector stream key.
% --------------------------------------------------------------------------------------------------
%% OUTPUT
% dCodes_DN              ADC codes, including the 64 DN offset.
% --------------------------------------------------------------------------------------------------
%% CHANGELOG
% 18-12-2026  Pietro Califano, Claude (Opus 5.5)  First version.
% --------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% PlateSensor_.
% --------------------------------------------------------------------------------------------------

%% Function code
arguments (Input)
    bEnableDetectorNoise (1,1) logical
    ui64Seed (1,1) uint64
end
arguments (Output)
    dCodes_DN (128,128) double
end

[objSensor, objRenderer, objRequest] = PlateSensor_(bEnableDetectorNoise, ui64Seed);
objCleanup = onCleanup(@() objRenderer.cleanup());
[~, ui16Raw] = objSensor.acquire(objRequest);
dCodes_DN = double(ui16Raw);
end

function [objSensor, objRenderer, objRequest] = PlateSensor_(bEnableDetectorNoise, ui64Seed)
%% SIGNATURE
% [objSensor, objRenderer, objRequest] = PlateSensor_(bEnableDetectorNoise, ui64Seed)
% --------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Bind CSensorCamera to the plate with a synthetic Bayer detector: 12 bits, 2 e-/DN and 128 e-
% offset, with a flat response in each band.
% --------------------------------------------------------------------------------------------------
%% INPUT
% bEnableDetectorNoise   Draw the detector noise.
% ui64Seed               Detector stream key.
% --------------------------------------------------------------------------------------------------
%% OUTPUT
% objSensor     Camera under test.
% objRenderer   Native renderer. The caller cleans it up.
% objRequest    Frontal view of the plate.
% --------------------------------------------------------------------------------------------------
%% CHANGELOG
% 18-12-2026  Pietro Califano, Claude (Opus 5.5)  First version.
% --------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% PlateScene_, CSensorCamera, CCameraIntrinsics, SCameraSensorMetadata, SImageRequest.
% --------------------------------------------------------------------------------------------------

%% Function code
arguments (Input)
    bEnableDetectorNoise (1,1) logical
    ui64Seed (1,1) uint64
end
arguments (Output)
    objSensor (1,1) CSensorCamera
    objRenderer (1,1) spectra_rt.CSpectralRayTracerWrapper
    objRequest (1,1) SImageRequest
end

% A 50 mm lens on 2.2 um pixels, with the principal point at the detector centre.
dExposure_s = 0.0002;
dFocal_px = 50 / 0.0022;
objCamera = CCameraIntrinsics([dFocal_px, dFocal_px], [64.5, 64.5], [128, 128]);
objCamera.objSensorMetadata = SCameraSensorMetadata( ...
    dGainElectronsPerDN=2, ...
    dReadNoiseSigmaElectrons=5, ...
    dDarkCurrentElectronsPerSec=0, ...
    dFullWellElectrons=6300, ...
    dDetectorBitDepth=12, ...
    dOffsetElectrons=128, ...
    dPixelPitchMicrometers=[2.2, 2.2], ...
    dFNumber=2.8, ...
    dQuantumEfficiencyWavelengthNm=[400, 700], ...
    charWavebandNames=["red", "green", "blue"], ...
    dWavebandQuantumEfficiency=0.5*ones(2, 3), ...
    enumBayerPattern=EnumBayerPattern.GRBG, ...
    enumLightCollectionModel=EnumLightCollectionModel.PARAXIAL);

% Configure the sensor before building the pipeline, in the order the simulator uses.
objRenderer = PlateScene_();
objRenderer.setSpectralRenderSettings(5778, uint32(3));
objSensor = CSensorCamera(objRenderer, objCamera, ones(128), dExposure_s, [0.0001, 0.001], ...
    ui64Seed, 695700000, bEnableDetectorNoise);
objRenderer.setNumSampleRaysPerPixel(uint32(4));
objRenderer.setNumDirectLightSamplesPerLight(uint32(2));
objRenderer.buildPipelineAndSBT();

objRequest = SImageRequest(uint32(3), int32(1), 0, [0;0;-149597870700], [0;0;-2], eye(3), ...
    zeros(3,1), eye(3), ...
    objImageErrorSettings=SImageErrorsPipelineSettings(), ...
    dExposure_s=dExposure_s, ...
    dLengthUnit_m=1);
end

function objRenderer = PlateScene_()
%% SIGNATURE
% objRenderer = PlateScene_()
% --------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Uniform Hapke plate lit by a solar sphere. IAU Resolution B3 (2015) gives the solar radius.
% --------------------------------------------------------------------------------------------------
%% INPUT
% None.
% --------------------------------------------------------------------------------------------------
%% OUTPUT
% objRenderer   Native renderer with scene and light, before any camera configuration.
% --------------------------------------------------------------------------------------------------
%% CHANGELOG
% 18-12-2026  Pietro Califano, Claude (Opus 5.5)  Split the scene from PlateCamera_.
% --------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% spectra_rt.CSpectralRayTracerWrapper, physical/plate.obj.
% --------------------------------------------------------------------------------------------------

%% Function code
arguments (Output)
    objRenderer (1,1) spectra_rt.CSpectralRayTracerWrapper
end

charPlate = fullfile(fileparts(mfilename('fullpath')), 'physical', 'plate.obj');
objRenderer = spectra_rt.CSpectralRayTracerWrapper(true);
objRenderer.loadMeshModelWithUnits(charPlate, 1, false);
objRenderer.setMeshHapkeMaterial(0.35, 0.2, 0.5, 0.5, 0.02, 0, 0, 0.1, 0);
objRenderer.buildGeometryFromLoadedModel();
objRenderer.addSphereLight([0; 0; -149597870700], 695700000, 1);
end

function objRenderer = PlateCamera_()
%% SIGNATURE
% objRenderer = PlateCamera_()
% --------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Synthetic linear full-band detector of the plate scene. Electronic parameters are controlled
% inputs for EMVA 1288 tests.
% --------------------------------------------------------------------------------------------------
%% INPUT
% None.
% --------------------------------------------------------------------------------------------------
%% OUTPUT
% objRenderer   Native monochrome renderer.
% --------------------------------------------------------------------------------------------------
%% CHANGELOG
% 16-12-2026  Pietro Califano, Codex (gpt-6.3-astra)  Bind a synthetic detector and plate.
% 18-12-2026  Pietro Califano, Claude (Opus 5.5)  Take the scene from PlateScene_.
% --------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% PlateScene_, AssertHostedCameraNoiseCompatible.
% --------------------------------------------------------------------------------------------------

%% Function code
arguments (Output)
    objRenderer (1,1) spectra_rt.CSpectralRayTracerWrapper
end

objRenderer = PlateScene_();
% The same wrapper can supply hosted images until physical acquisition is configured.
AssertHostedCameraNoiseCompatible(SImageErrorsPipelineSettings(bAddShotNoise=true), objRenderer);
objGeometry = spectra_rt.SCameraGeometry(128, 128, [50;50], [64;64], [2.2;2.2]);
objRadiometry = spectra_rt.SCameraRadiometry(2.8, false, [], [400, 0.5; 700, 0.5], 'MONO');
objRadiometry.setDigitization(12, 6300, 2, 128, 0.0002);
objRenderer.setSpectralRenderSettings(5778, uint32(1));
objRenderer.configureCameraParameters(objGeometry, objRadiometry);
objRenderer.setNumSampleRaysPerPixel(uint32(4));
objRenderer.setNumDirectLightSamplesPerLight(uint32(2));
objRenderer.buildPipelineAndSBT();
end

function [dFirst, dNext] = AcquireDarkPair_(bNoise)
%% SIGNATURE
% [dFirst, dNext] = AcquireDarkPair_(bNoise)
% --------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Use an illuminated detector with zero responsivity and 0 or 20 dark electrons per exposure.
% --------------------------------------------------------------------------------------------------
%% INPUT
% bNoise   Enable the native random draws.
% --------------------------------------------------------------------------------------------------
%% OUTPUT
% dFirst   Codes at the first ID.
% dNext    Codes at an adjacent ID.
% --------------------------------------------------------------------------------------------------
%% CHANGELOG
% 15-12-2026  Pietro Califano, Codex (GPT-6)  Check map orientation, rate replacement, replay and frame independence.
% --------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% PlateCamera_, SImageRequest
% --------------------------------------------------------------------------------------------------

%% Function code

arguments (Input)
    bNoise (1,1) logical
end
arguments (Output)
    dFirst (128,128) double
    dNext (128,128) double
end

% Use a key that would be corrupted by conversion to double.
ui64Seed = bitshift(uint64(1), 60) + uint64(3);
dDarkMap_eps = [zeros(128,64), 100000 * ones(128,64)];
objRenderer = PlateCamera_();
objRenderer.setDetectorNoise(0, 5, bNoise, ui64Seed);
objRenderer.setDetectorResponseMaps(zeros(128), dDarkMap_eps, uint32(0), uint32(0));
objCleanup = onCleanup(@() objRenderer.cleanup());
dCodes = zeros(128,128,2);
for dIndex = 1:2
    objRequest = SImageRequest(uint32(300 + dIndex), int32(dIndex), dIndex, ...
        [0; 0; -149597870700], [0; 0; -2], eye(3), zeros(3,1), eye(3), ...
        objImageErrorSettings=SImageErrorsPipelineSettings(), dLengthUnit_m=1);
    SubmitSpectraFrame(objRequest, objRenderer, false, 695700000);
    objFrame = objRenderer.captureSensorFrame();
    dCodes(:,:,dIndex) = objFrame.getDigitalCodes();
    delete(objFrame);
end
dFirst = dCodes(:,:,1);
dNext = dCodes(:,:,2);
end
