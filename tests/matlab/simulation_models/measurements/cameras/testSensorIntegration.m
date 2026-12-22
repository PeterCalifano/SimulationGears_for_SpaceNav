classdef testSensorIntegration < matlab.unittest.TestCase
    %% DESCRIPTION
    % Use a small synthetic plate to measure exposure linearity, shot variance, dark maps and replay.
    % Check the Bayer sites, optics, light falloff and geometry of images from CSensorCamera.
    % EMVA 1288 Linear 4.0, sections 2.4-2.7 and 6.5-6.6, equations 29, 30 and 50.
    % --------------------------------------------------------------------------------------------------
    %% CHANGELOG
    % 16-12-2026  Pietro Califano, Codex (gpt-6.3-astra)  Exercise exposure and maps through bindings.
    % 18-12-2026  Pietro Califano, Claude (Opus 5.5)  Acquire with and without detector noise.
    % 21-12-2026  Pietro Califano, Claude (Opus 5.5)  Pass the Bayer tile and the light-collection model as enums.
    % 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Test the camera values through CSensorCamera.
    % 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Give the reason when the tests are skipped.
    % 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Test cameras with an off-centre principal point.
    % 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Test the raw codes and the 8-bit image.
    % --------------------------------------------------------------------------------------------------
    %% DEPENDENCIES
    % Spectra-RT, CSensorCamera, MakeSyntheticBayerCamera, SubmitSpectraFrame, QueryCameraSurface,
    % physical/plate.obj.
    % --------------------------------------------------------------------------------------------------

    methods (TestMethodSetup)
        function requireSensor(self)
            self.assumeEqual(getenv('SG_TEST_SENSOR'), '1', ['Set SG_TEST_SENSOR=1 to run these ', ...
                'tests. They need a GPU and a Spectra-RT build with the physical-camera functions.']);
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
            objCamera = MakeSyntheticBayerCamera();
            dClean_DN = AcquirePlate_(objCamera, ui64Seed=1);
            self.verifyEqual(AcquirePlate_(objCamera, ui64Seed=2), dClean_DN);
            dNoisy_DN = AcquirePlate_(objCamera, ui64Seed=1, bEnableDetectorNoise=true);
            self.verifyNotEqual(AcquirePlate_(objCamera, ui64Seed=2, bEnableDetectorNoise=true), dNoisy_DN);

            % Both modes measure the same plate, so the mean codes agree within one ADC step.
            self.verifyGreaterThan(mean(dClean_DN, 'all'), 100);
            self.verifyLessThan(max(dNoisy_DN, [], 'all'), 3214);
            self.verifyEqual(mean(dNoisy_DN, 'all'), mean(dClean_DN, 'all'), 'AbsTol', 1);
        end

        function noiseModeMismatch(self)
            % Refuse a frame when the renderer noise flag differs from the camera configuration.
            for bEnableDetectorNoise = [false, true]
                [objSensor, objRenderer] = PlateSensor_(MakeSyntheticBayerCamera(), ...
                    bEnableDetectorNoise=bEnableDetectorNoise);
                objCleanup = onCleanup(@() objRenderer.cleanup());
                objRenderer.setDetectorNoise(0, 5, ~bEnableDetectorNoise, uint64(1));
                self.verifyError(@() objSensor.acquire(PlateRequest_()), 'CSensorCamera:Stale');
                clear objCleanup;
            end
        end

        function rawCodesAndByteImage(self)
            % acquire keeps the 64 DN offset of the sky and codes above one byte on the plate.
            [objSensor, objRenderer] = PlateSensor_(MakeSyntheticBayerCamera({}, dFocal_px=60));
            objCleanup = onCleanup(@() objRenderer.cleanup());
            ui16Raw = objSensor.acquire(PlateRequest_(dCameraPosition=[0; 0; -4]));
            self.verifyEqual(ui16Raw(1, 1), uint16(64));
            self.verifyGreaterThan(ui16Raw(64, 64), 255);

            % With 12 bits, one byte is 16 codes above the offset.
            self.verifyEqual(objSensor.convertRawToUint8(uint16([0, 64; 1664, 4095])), uint8([0, 0; 100, 252]));
        end

        function missingNoiseSourceIsZero(self)
            % A camera without noise values warns and gives the image of a camera with zero values.
            objNoValues = MakeSyntheticBayerCamera( ...
                {'dReadNoiseSigmaElectrons', [], 'dDarkCurrentElectronsPerSec', []});
            objZeros = MakeSyntheticBayerCamera( ...
                {'dReadNoiseSigmaElectrons', 0, 'dDarkCurrentElectronsPerSec', 0});
            for bEnableDetectorNoise = [false, true]
                dCodes_DN = self.verifyWarning( ...
                    @() AcquirePlate_(objNoValues, bEnableDetectorNoise=bEnableDetectorNoise), ...
                    'CSensorCamera:MissingNoise');
                self.verifyEqual(dCodes_DN, ...
                    AcquirePlate_(objZeros, bEnableDetectorNoise=bEnableDetectorNoise));
            end
        end

        function bayerSitesUseTheirBand(self)
            % Efficiencies of 0.1, 0.3 and 0.6 in R, G and B give signals of 1 to 3 to 6. A GRBG tile
            % has G and R in its first row, B and G in its second row.
            dSignal_DN = AcquirePlate_(MakeSyntheticBayerCamera( ...
                {'dWavebandQuantumEfficiency', repmat([0.1, 0.3, 0.6], 2, 1)})) - 64;
            dTile_DN = [mean(dSignal_DN(1:2:end, 1:2:end), 'all'), mean(dSignal_DN(1:2:end, 2:2:end), 'all'); ...
                        mean(dSignal_DN(2:2:end, 1:2:end), 'all'), mean(dSignal_DN(2:2:end, 2:2:end), 'all')];
            self.verifyEqual(dTile_DN / dTile_DN(1, 2), [3, 1; 6, 3], 'RelTol', 0.01);
        end

        function transmittanceScalesSignal(self)
            % Optics that pass half of the light halve the signal, as a scalar and as a table.
            dNoOptics_DN = mean(AcquirePlate_(MakeSyntheticBayerCamera()), 'all') - 64;
            dScalar_DN = mean(AcquirePlate_(MakeSyntheticBayerCamera( ...
                {'dOpticsTransmittance', 0.5})), 'all') - 64;
            dTable_DN = mean(AcquirePlate_(MakeSyntheticBayerCamera( ...
                {'dOpticsWavelengthNm', [400, 700], 'dOpticsTransmittanceSamples', [0.5, 0.5]})), 'all') - 64;
            self.verifyEqual([dScalar_DN, dTable_DN] / dNoOptics_DN, [0.5, 0.5], 'RelTol', 0.005);
        end

        function cosineFourthFalloff(self)
            % With a focal length of 59.5 px, column 124 sees the plate 45 deg off the axis, where the
            % cosine-fourth law leaves one quarter of the paraxial signal. The axis keeps all of it.
            cellCosine = {'enumLightCollectionModel', EnumLightCollectionModel.IDEAL_COSINE_FOURTH};
            dParaxial_DN = AcquirePlate_(MakeSyntheticBayerCamera({}, dFocal_px=59.5), ...
                dCameraPosition=[0; 0; -0.5]) - 64;
            dCosine_DN = AcquirePlate_(MakeSyntheticBayerCamera(cellCosine, dFocal_px=59.5), ...
                dCameraPosition=[0; 0; -0.5]) - 64;
            dRatio = dCosine_DN(64:65, [64, 124]) ./ dParaxial_DN(64:65, [64, 124]);
            self.verifyEqual(dRatio, [1, 0.25; 1, 0.25], 'RelTol', 0.01);
        end

        function plateEdgesMatchPinhole(self)
            % From 4 m, 60 px of focal length image the 2 m plate on 30 px. Moving the camera by 0.4 m
            % and -0.8 m moves the plate by -6 and 12 px from the image centre (64.5, 64.5). Profiles
            % averaged inside the plate show the edges with few samples per pixel.
            dSignal_DN = AcquirePlate_(MakeSyntheticBayerCamera({}, dFocal_px=60), ...
                dCameraPosition=[0.4; -0.8; -4]) - 64;
            dRowProfile_DN = mean(dSignal_DN(70:83, :), 1);
            dColumnProfile_DN = mean(dSignal_DN(:, 52:65), 2)';
            self.verifyEqual(find(dRowProfile_DN > max(dRowProfile_DN) / 2), 44:73);
            self.verifyEqual(find(dColumnProfile_DN > max(dColumnProfile_DN) / 2), 62:91);
        end

        function offCentrePointMovesPlate(self)
            % With the camera and the plate of plateEdgesMatchPinhole, the plate edges are 21 px left,
            % 9 px right, 3 px above and 27 px below the principal point. The points are off the
            % image centre by whole pixels, by half a pixel and by other fractions.
            RequirePrincipalPoint_(self);
            for dPrincipal_px = [57.5, 65, 64.75; 71.5, 64, 58.3]
                dSignal_DN = AcquirePlate_(MakeSyntheticBayerCamera({}, dFocal_px=60, ...
                    dPrincipal_px=dPrincipal_px'), ...
                    dCameraPosition=[0.4; -0.8; -4], ...
                    ui32RaysPerPixel=1024) - 64;
                self.verifyEqual(MeasurePlateEdges_(dSignal_DN), ...
                    dPrincipal_px([1, 1, 2, 2])' + [-21, 9, -3, 27], 'AbsTol', 0.1);
            end
        end

        function wholePixelOffsetShiftsImage(self)
            % A principal point 7 px to the left and 5 px below moves the whole image by that much.
            % Each pixel draws its own rays, which leaves a few percent of noise at the plate edges.
            RequirePrincipalPoint_(self);
            dCentred_DN = AcquirePlate_(MakeSyntheticBayerCamera({}, dFocal_px=60), ...
                dCameraPosition=[0; 0; -4], ...
                ui32RaysPerPixel=1024) - 64;
            dMoved_DN = AcquirePlate_(MakeSyntheticBayerCamera({}, dFocal_px=60, ...
                dPrincipal_px=[57.5, 69.5]), ...
                dCameraPosition=[0; 0; -4], ...
                ui32RaysPerPixel=1024) - 64;
            self.verifyEqual(dMoved_DN, circshift(dCentred_DN, [5, -7]), ...
                'AbsTol', 0.1 * max(dCentred_DN, [], 'all'));
        end

        function cosineFourthFollowsPrincipalPoint(self)
            % As in cosineFourthFalloff, 59.5 px from the principal point leave one quarter of the
            % signal. The point is (24.5, 84.5), so this is column 84 and row 25.
            RequirePrincipalPoint_(self);
            cellCosine = {'enumLightCollectionModel', EnumLightCollectionModel.IDEAL_COSINE_FOURTH};
            dParaxial_DN = AcquirePlate_(MakeSyntheticBayerCamera({}, dFocal_px=59.5, ...
                dPrincipal_px=[24.5, 84.5]), ...
                dCameraPosition=[0; 0; -0.5], ...
                ui32RaysPerPixel=1024) - 64;
            dCosine_DN = AcquirePlate_(MakeSyntheticBayerCamera(cellCosine, dFocal_px=59.5, ...
                dPrincipal_px=[24.5, 84.5]), ...
                dCameraPosition=[0; 0; -0.5], ...
                ui32RaysPerPixel=1024) - 64;
            dRatio = dCosine_DN ./ dParaxial_DN;
            self.verifyEqual(dRatio(84:85, [24, 84]), [1, 0.25; 1, 0.25], 'RelTol', 0.01);
            self.verifyEqual(dRatio([84, 25], 24:25), [1, 1; 0.25, 0.25], 'RelTol', 0.01);
        end

        function surfaceQueryUsesPrincipalPoint(self)
            % From 4 m with 60 px of focal length, one pixel spans 1/15 m of the plate plane. The
            % offsets (0, 0), (6, -12) and (15, -30) px see (0, 0), (0.4, -0.8) and (1, -2) m; the
            % last one is outside the 2 m plate.
            RequirePrincipalPoint_(self);
            objCamera = MakeSyntheticBayerCamera({}, dFocal_px=60, dPrincipal_px=[50.25, 71]);
            [objSensor, objRenderer] = PlateSensor_(objCamera);
            objCleanup = onCleanup(@() objRenderer.cleanup());
            objRequest = PlateRequest_(dCameraPosition=[0; 0; -4]);
            objSensor.acquire(objRequest);
            strHits = QueryCameraSurface(objRequest, objRenderer, objCamera, ...
                [50.25, 56.25, 65.25; 71, 59, 41]);
            self.verifyEqual(strHits.triangle_valid', [true, true, false]);
            self.verifyEqual(strHits.position_m(1:2, :), [0, 0, 0; 0.4, -0.8, 0], 'AbsTol', 1e-5);
        end

        function millimetreMesh(self)
            % The same scene scaled by 1000 in a millimetre mesh gives the same signal.
            objCamera = MakeSyntheticBayerCamera();
            self.verifyEqual(mean(AcquirePlate_(objCamera, dMeshUnit_m=0.001), 'all'), ...
                mean(AcquirePlate_(objCamera), 'all'), 'AbsTol', 1);
        end

        function invalidRequestFails(self)
            % The metadata allow 0.1 ms to 1 ms and the mesh is in metres. An ID may be used once.
            [objSensor, objRenderer] = PlateSensor_(MakeSyntheticBayerCamera());
            objCleanup = onCleanup(@() objRenderer.cleanup());
            self.verifyError(@() objSensor.acquire(PlateRequest_(dExposure_s=0.002)), 'CSensorCamera:Exposure');
            self.verifyError(@() objSensor.acquire(PlateRequest_(dMeshUnit_m=1000)), 'CSensorCamera:Unit');
            objSensor.acquire(PlateRequest_());
            self.verifyError(@() objSensor.acquire(PlateRequest_()), 'CSensorCamera:FrameID');
        end
    end
end

function dCodes_DN = AcquirePlate_(objCamera, options)
%% SIGNATURE
% dCodes_DN = AcquirePlate_(objCamera, Name=Value)
% --------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Acquire one frame of the plate through CSensorCamera.
% --------------------------------------------------------------------------------------------------
%% INPUT
% objCamera              128x128 camera with a 64 DN offset.
% bEnableDetectorNoise   Draw the detector noise.
% ui64Seed               Detector stream key.
% dCameraPosition        Camera position in mesh units. The camera looks along +z.
% dMeshUnit_m            Length of one mesh unit in metres.
% ui32RaysPerPixel       Rays per pixel.
% --------------------------------------------------------------------------------------------------
%% OUTPUT
% dCodes_DN              ADC codes, including the offset.
% --------------------------------------------------------------------------------------------------
%% CHANGELOG
% 18-12-2026  Pietro Califano, Claude (Opus 5.5)  First version.
% 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Take the camera, its position and the mesh unit.
% --------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% PlateSensor_, PlateRequest_.
% --------------------------------------------------------------------------------------------------

%% Function code
arguments (Input)
    objCamera (1,1) CCameraIntrinsics
    options.bEnableDetectorNoise (1,1) logical = false
    options.ui64Seed (1,1) uint64 = 1
    options.dCameraPosition (3,1) double = [0; 0; -2]
    options.dMeshUnit_m (1,1) double = 1
    options.ui32RaysPerPixel (1,1) uint32 = 4
end
arguments (Output)
    dCodes_DN (128,128) double
end

[objSensor, objRenderer] = PlateSensor_(objCamera, ...
    bEnableDetectorNoise=options.bEnableDetectorNoise, ...
    ui64Seed=options.ui64Seed, ...
    dMeshUnit_m=options.dMeshUnit_m);
objCleanup = onCleanup(@() objRenderer.cleanup());
objRenderer.setNumSampleRaysPerPixel(options.ui32RaysPerPixel);
dCodes_DN = double(objSensor.acquire(PlateRequest_( ...
    dCameraPosition=options.dCameraPosition, ...
    dMeshUnit_m=options.dMeshUnit_m)));
end

function RequirePrincipalPoint_(testCase)
%% SIGNATURE
% RequirePrincipalPoint_(testCase)
% --------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Skip the test when the loaded Spectra-RT build does not apply the principal point.
% --------------------------------------------------------------------------------------------------
%% INPUT
% testCase   Running test.
% --------------------------------------------------------------------------------------------------
%% OUTPUT
% None.
% --------------------------------------------------------------------------------------------------
%% CHANGELOG
% 22-12-2026  Pietro Califano, Claude (Opus 5.6)  First version.
% --------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% spectra_rt.CSpectralRayTracerWrapper.
% --------------------------------------------------------------------------------------------------

%% Function code
arguments (Input)
    testCase (1,1) matlab.unittest.TestCase
end

testCase.assumeTrue(ismember('getCameraPrincipalPointEigen_px', ...
    methods('spectra_rt.CSpectralRayTracerWrapper')), ...
    'Needs a Spectra-RT build that applies the principal point of a pinhole camera.');
end

function dEdges_px = MeasurePlateEdges_(dSignal_DN)
%% SIGNATURE
% dEdges_px = MeasurePlateEdges_(dSignal_DN)
% --------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Measure where the bright rectangle starts and ends: where the signal reaches half of its value
% inside the rectangle. Linear interpolation between two pixels gives this to better than 0.1 px.
% --------------------------------------------------------------------------------------------------
%% INPUT
% dSignal_DN   Image without offset, with one bright rectangle at least 12 px wide.
% --------------------------------------------------------------------------------------------------
%% OUTPUT
% dEdges_px    Left, right, top and bottom edge in MATLAB pixel coordinates.
% --------------------------------------------------------------------------------------------------
%% CHANGELOG
% 22-12-2026  Pietro Califano, Claude (Opus 5.6)  First version.
% --------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% None.
% --------------------------------------------------------------------------------------------------

%% Function code
arguments (Input)
    dSignal_DN (:,:) double
end
arguments (Output)
    dEdges_px (1,4) double
end

% Average the rows and the columns inside the rectangle.
bBright = dSignal_DN > max(dSignal_DN, [], 'all') / 2;
dRows = find(any(bBright, 2));
dColumns = find(any(bBright, 1));
cellProfiles = {mean(dSignal_DN(dRows(4:end-3), :), 1), mean(dSignal_DN(:, dColumns(4:end-3)), 2)'};

% Read each profile from its start and from its end.
dEdges_px = zeros(1, 4);
for dAxis = 1:2
    dProfile = cellProfiles{dAxis};
    dEdges_px(2*dAxis - 1) = HalfSignalPosition_(dProfile);
    dEdges_px(2*dAxis) = numel(dProfile) + 1 - HalfSignalPosition_(flip(dProfile));
end
end

function dPosition_px = HalfSignalPosition_(dProfile)
%% SIGNATURE
% dPosition_px = HalfSignalPosition_(dProfile)
% --------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Find where a rising profile first reaches half of the signal 3 to 6 px inside its bright part.
% --------------------------------------------------------------------------------------------------
%% INPUT
% dProfile       Signal along one image axis.
% --------------------------------------------------------------------------------------------------
%% OUTPUT
% dPosition_px   Position in MATLAB pixel coordinates.
% --------------------------------------------------------------------------------------------------
%% CHANGELOG
% 22-12-2026  Pietro Califano, Claude (Opus 5.6)  First version.
% --------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% None.
% --------------------------------------------------------------------------------------------------

%% Function code
arguments (Input)
    dProfile (1,:) double
end
arguments (Output)
    dPosition_px (1,1) double
end

dFirst = find(dProfile > max(dProfile) / 2, 1);
dHalf = mean(dProfile(dFirst + (3:6))) / 2;
dFirst = find(dProfile > dHalf, 1);
dPosition_px = dFirst - (dProfile(dFirst) - dHalf) / (dProfile(dFirst) - dProfile(dFirst - 1));
end

function [objSensor, objRenderer] = PlateSensor_(objCamera, options)
%% SIGNATURE
% [objSensor, objRenderer] = PlateSensor_(objCamera, Name=Value)
% --------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Bind CSensorCamera to the plate with a 0.2 ms exposure.
% --------------------------------------------------------------------------------------------------
%% INPUT
% objCamera              128x128 camera with sensor metadata.
% bEnableDetectorNoise   Draw the detector noise.
% ui64Seed               Detector stream key.
% dMeshUnit_m            Length of one mesh unit in metres.
% --------------------------------------------------------------------------------------------------
%% OUTPUT
% objSensor     Camera under test.
% objRenderer   Native renderer. The caller cleans it up.
% --------------------------------------------------------------------------------------------------
%% CHANGELOG
% 18-12-2026  Pietro Califano, Claude (Opus 5.5)  First version.
% 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Take the camera and the mesh unit.
% --------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% PlateScene_, CSensorCamera.
% --------------------------------------------------------------------------------------------------

%% Function code
arguments (Input)
    objCamera (1,1) CCameraIntrinsics
    options.bEnableDetectorNoise (1,1) logical = false
    options.ui64Seed (1,1) uint64 = 1
    options.dMeshUnit_m (1,1) double = 1
end
arguments (Output)
    objSensor (1,1) CSensorCamera
    objRenderer (1,1) spectra_rt.CSpectralRayTracerWrapper
end

% Configure the sensor before building the pipeline, in the order the simulator uses.
objRenderer = PlateScene_(options.dMeshUnit_m);
objRenderer.setSpectralRenderSettings(5778, uint32(3));
objSensor = CSensorCamera(objRenderer, objCamera, ones(128), 0.0002, options.ui64Seed, 695700000, ...
    options.bEnableDetectorNoise);
objRenderer.setNumSampleRaysPerPixel(uint32(4));
objRenderer.setNumDirectLightSamplesPerLight(uint32(2));
objRenderer.buildPipelineAndSBT();
end

function objRequest = PlateRequest_(options)
%% SIGNATURE
% objRequest = PlateRequest_(Name=Value)
% --------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Request a view of the plate along +z with the Sun behind the camera.
% --------------------------------------------------------------------------------------------------
%% INPUT
% dExposure_s       Commanded exposure in seconds.
% dCameraPosition   Camera position in mesh units.
% dMeshUnit_m       Length of one mesh unit in metres.
% --------------------------------------------------------------------------------------------------
%% OUTPUT
% objRequest        Request with timestamp ID 3.
% --------------------------------------------------------------------------------------------------
%% CHANGELOG
% 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Split the request from PlateSensor_.
% --------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% SImageRequest.
% --------------------------------------------------------------------------------------------------

%% Function code
arguments (Input)
    options.dExposure_s (1,1) double = 0.0002
    options.dCameraPosition (3,1) double = [0; 0; -2]
    options.dMeshUnit_m (1,1) double = 1
end
arguments (Output)
    objRequest (1,1) SImageRequest
end

objRequest = SImageRequest(uint32(3), int32(1), 0, [0; 0; -149597870700 / options.dMeshUnit_m], ...
    options.dCameraPosition, eye(3), zeros(3,1), eye(3), ...
    dExposure_s=options.dExposure_s, ...
    dLengthUnit_m=options.dMeshUnit_m);
end

function objRenderer = PlateScene_(dMeshUnit_m)
%% SIGNATURE
% objRenderer = PlateScene_(dMeshUnit_m)
% --------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Uniform Hapke plate lit by a solar sphere. IAU Resolution B3 (2015) gives the solar radius.
% --------------------------------------------------------------------------------------------------
%% INPUT
% dMeshUnit_m   Length of one mesh unit in metres. The plate is two units wide.
% --------------------------------------------------------------------------------------------------
%% OUTPUT
% objRenderer   Native renderer with scene and light, before any camera configuration.
% --------------------------------------------------------------------------------------------------
%% CHANGELOG
% 18-12-2026  Pietro Califano, Claude (Opus 5.5)  Split the scene from PlateCamera_.
% 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Take the mesh unit.
% --------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% spectra_rt.CSpectralRayTracerWrapper, physical/plate.obj.
% --------------------------------------------------------------------------------------------------

%% Function code
arguments (Input)
    dMeshUnit_m (1,1) double
end
arguments (Output)
    objRenderer (1,1) spectra_rt.CSpectralRayTracerWrapper
end

charPlate = fullfile(fileparts(mfilename('fullpath')), 'physical', 'plate.obj');
objRenderer = spectra_rt.CSpectralRayTracerWrapper(true);
objRenderer.loadMeshModelWithUnits(charPlate, dMeshUnit_m, false);
objRenderer.setMeshHapkeMaterial(0.35, 0.2, 0.5, 0.5, 0.02, 0, 0, 0.1, 0);
objRenderer.buildGeometryFromLoadedModel();
objRenderer.addSphereLight([0; 0; -149597870700] / dMeshUnit_m, 695700000 / dMeshUnit_m, 1);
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

objRenderer = PlateScene_(1);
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
