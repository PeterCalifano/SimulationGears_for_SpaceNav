classdef (Sealed) CSensorCamera < handle
    %% DESCRIPTION
    % Physical camera rendered by Spectra-RT. The constructor passes the camera geometry, optics,
    % detector response and noise to the renderer. acquire renders one frame and reads its ADC codes.
    % The calibration comes with objCamera and its sensor metadata.
    % --------------------------------------------------------------------------------------------------
    %% CHANGELOG
    % 16-12-2026  Pietro Califano, Codex (gpt-6.3-astra)  Bind geometry and radiometry once.
    % 18-12-2026  Pietro Califano, Claude (Opus 5.5)  Add bEnableDetectorNoise to acquire without noise.
    % 21-12-2026  Pietro Califano, Claude (Opus 5.5)  Read the Bayer tile and the light-collection model as enums.
    % --------------------------------------------------------------------------------------------------
    %% DEPENDENCIES
    % CCameraIntrinsics, spectra_rt, SImageRequest, SubmitSpectraFrame, CodesToUint8WithoutBias,
    % EnumBayerPattern, EnumLightCollectionModel.
    % --------------------------------------------------------------------------------------------------

    properties (SetAccess = private)
        dWorldUnit_m (1,1) double
    end

    properties (Access = private)
        objRenderer
        dLastFrame (1,1) double = -1
        dExposureLimits_s (1,2) double
        dSunRadius_m (1,1) double
        enumBayerPattern (1,1) EnumBayerPattern
        bEnableDetectorNoise (1,1) logical
    end

    methods
        function self = CSensorCamera(objRenderer, objCamera, dSensitivity, dExposure_s, ...
                                      dExposureLimits_s, ui64Seed, dSunRadius_m, bEnableDetectorNoise)
            %% SIGNATURE
            % self = CSensorCamera(objRenderer, objCamera, dSensitivity, dExposure_s, ...
            %                      dExposureLimits_s, ui64Seed, dSunRadius_m, bEnableDetectorNoise)
            % --------------------------------------------------------------------------------------
            %% DESCRIPTION
            % Configure the camera of a renderer whose scene is already built. Spectra-RT measures the
            % principal point from the image corner. MATLAB pixel centres start at (1,1).
            % --------------------------------------------------------------------------------------
            %% INPUT
            % objRenderer           Scene with calibrated illumination and built geometry.
            % objCamera             Physical intrinsics and validated detector metadata.
            % dSensitivity          Relative sensitivity of each pixel.
            % dExposure_s           Initial integration duration in seconds.
            % dExposureLimits_s     Inclusive allowed durations in seconds.
            % ui64Seed              Detector stream key.
            % dSunRadius_m          Physical radius of the moving source in metres.
            % bEnableDetectorNoise  Draw shot, dark and read noise. False keeps the mean signal and
            %                       mean dark charge, with full-well clipping and quantization.
            % --------------------------------------------------------------------------------------
            %% OUTPUT
            % self            Camera for one acquisition sequence.
            % --------------------------------------------------------------------------------------
            %% CHANGELOG
            % 16-12-2026  Pietro Califano, Codex (gpt-6.3-astra)  Apply typed camera parameters.
            % 18-12-2026  Pietro Califano, Claude (Opus 5.5)  Add bEnableDetectorNoise.
            % --------------------------------------------------------------------------------------
            %% DEPENDENCIES
            % spectra_rt.SCameraGeometry, spectra_rt.SCameraRadiometry.
            % --------------------------------------------------------------------------------------

            %% Function code
            arguments (Input)
                objRenderer (1,1)
                objCamera (1,1) CCameraIntrinsics
                dSensitivity (:,:) double {mustBeFinite, mustBeNonnegative}
                dExposure_s (1,1) double {mustBeFinite, mustBePositive}
                dExposureLimits_s (1,2) double {mustBeFinite, mustBePositive}
                ui64Seed (1,1) uint64
                dSunRadius_m (1,1) double {mustBeFinite, mustBePositive}
                bEnableDetectorNoise (1,1) logical = true
            end
            arguments (Output)
                self (1,1) CSensorCamera
            end

            % Check the renderer bindings, the initial exposure and the calibration before any renderer call.
            assert(ismethod(objRenderer, 'configureCameraParameters') && ...
                ismethod(objRenderer, 'setFilmExposureTime_s'), 'CSensorCamera:Provider', ...
                'Load the Spectra-RT physical camera bindings.');
            assert(dExposure_s >= dExposureLimits_s(1) && dExposure_s <= dExposureLimits_s(2), ...
                'CSensorCamera:Exposure', 'Invalid initial integration time.');
            objMetadata = objCamera.objSensorMetadata;
            assert(objMetadata.enumBayerPattern ~= EnumBayerPattern.NONE && ...
                objMetadata.enumLightCollectionModel ~= EnumLightCollectionModel.NONE && ...
                isequal(size(dSensitivity), objCamera.ImageSize), ...
                'CSensorCamera:Calibration', 'Supply a complete sensor and one sensitivity value per pixel.');

            % Pass the geometry in millimetres and micrometres.
            dPitch_um = objMetadata.dPixelPitchMicrometers(:);
            dFocal_mm = objCamera.FocalLength(:) .* dPitch_um / 1000;
            objGeometry = spectra_rt.SCameraGeometry(objCamera.ImageSize(2), objCamera.ImageSize(1), ...
                dFocal_mm, objCamera.PrincipalPoint(:) - 0.5, dPitch_um);

            % Pass the optics transmission and the detector response as wavelength tables.
            dOptics = [objMetadata.dOpticsWavelengthNm(:), objMetadata.dOpticsTransmittanceSamples(:)];
            if isempty(dOptics)
                dOptics = [];
            end
            dResponse = [objMetadata.dQuantumEfficiencyWavelengthNm(:), objMetadata.dWavebandQuantumEfficiency];
            objRadiometry = spectra_rt.SCameraRadiometry(objMetadata.dFNumber, ...
                objMetadata.enumLightCollectionModel == EnumLightCollectionModel.IDEAL_COSINE_FOURTH, ...
                dOptics, dResponse, char(objMetadata.enumBayerPattern));
            objRadiometry.setDigitization(objMetadata.dDetectorBitDepth, objMetadata.dFullWellElectrons, ...
                objMetadata.dGainElectronsPerDN, objMetadata.dOffsetElectrons, dExposure_s);
            objRenderer.configureCameraParameters(objGeometry, objRadiometry);

            % Set the dark current, the read noise and the relative sensitivity of each pixel.
            objRenderer.setDetectorNoise(objMetadata.dDarkCurrentElectronsPerSec, ...
                objMetadata.dReadNoiseSigmaElectrons, bEnableDetectorNoise, ui64Seed);
            objRenderer.setDetectorResponseMaps(dSensitivity, [], uint32(0), uint32(0));

            % Read the geometry and the exposure back from the renderer.
            assert(isequal(flipud(objRenderer.getFrameBufferSizeEigen())', objCamera.ImageSize) && ...
                all(abs(objRenderer.getCameraFocalLengthEigen_mm() - dFocal_mm) <= 1e-6*dFocal_mm) && ...
                all(abs(objRenderer.getFilmPixelSizeEigen_um() - dPitch_um) <= 1e-6*dPitch_um) && ...
                abs(objRenderer.getFilmExposureTime_s() - dExposure_s) <= 1e-6*dExposure_s, ...
                'CSensorCamera:Geometry', 'The renderer does not hold the requested geometry and exposure.');

            self.objRenderer = objRenderer;
            self.dWorldUnit_m = objRenderer.getWorldUnit_m();
            self.dSunRadius_m = dSunRadius_m;
            self.dExposureLimits_s = dExposureLimits_s;
            self.enumBayerPattern = objMetadata.enumBayerPattern;
            self.bEnableDetectorNoise = bEnableDetectorNoise;
        end

        function [ui8Image, ui16Raw] = acquire(self, objRequest)
            %% SIGNATURE
            % [ui8Image, ui16Raw] = self.acquire(objRequest)
            % --------------------------------------------------------------------------------------------------
            %% DESCRIPTION
            % Render one frame and read its ADC codes. Navigation receives only the 8-bit image.
            % --------------------------------------------------------------------------------------------------
            %% INPUT
            % self          Configured sensor.
            % objRequest    One pose, with strictly increasing timestamp ID.
            % --------------------------------------------------------------------------------------------------
            %% OUTPUT
            % ui8Image      8-bit image without the detector offset.
            % ui16Raw       ADC codes as read, for saving the raw frame.
            % --------------------------------------------------------------------------------------------------
            %% CHANGELOG
            % 15-12-2026  Pietro Califano, Codex (GPT-6)  Separate the raw codes from the navigation image.
            % 16-12-2026  Pietro Califano, Codex (gpt-6.3-astra)  Set exposure and acquire the ADC plane.
            % 18-12-2026  Pietro Califano, Claude (Opus 5.5)  Compare the frame noise flag with the configured one.
            % --------------------------------------------------------------------------------------------------
            %% DEPENDENCIES
            % SubmitSpectraFrame, CodesToUint8WithoutBias, CSensorFrameFacade.
            % --------------------------------------------------------------------------------------------------

            %% Function code

            arguments (Input)
                self (1,1) CSensorCamera
                objRequest (1,1) SImageRequest
            end
            arguments (Output)
                ui8Image (:,:) uint8
                ui16Raw (:,:) uint16
            end

            % The frame ID must increase, fit in an int32 and keep the renderer sample index below 2^32.
            AssertNoHostedEffects(objRequest.objImageErrorSettings);
            dFrame = double(objRequest.ui32TimestampID);
            assert(dFrame > self.dLastFrame && dFrame <= double(intmax('int32')) && ...
                (dFrame + 1) * double(self.objRenderer.getNumSampleRaysPerPixel()) <= 2^32, ...
                'CSensorCamera:FrameID', 'Duplicate, decreasing or overflowing exposure ID.');
            assert(objRequest.dLengthUnit_m == self.dWorldUnit_m, ...
                'CSensorCamera:Unit', 'Positions must use the configured mesh unit.');

            % Set the exposure, render the frame and read its ADC codes.
            dCommand_s = objRequest.dExposure_s;
            assert(dCommand_s >= self.dExposureLimits_s(1) && dCommand_s <= self.dExposureLimits_s(2), ...
                'CSensorCamera:Exposure', 'Exposure outside the configured camera limits.');
            self.objRenderer.setFilmExposureTime_s(dCommand_s);
            SubmitSpectraFrame(objRequest, self.objRenderer, false, self.dSunRadius_m);
            self.dLastFrame = dFrame;
            objFrame = self.objRenderer.captureSensorFrame();
            objRelease = onCleanup(@() delete(objFrame));
            strMeta = jsondecode(objFrame.getMetadataJson());
            assert(strcmp(strMeta.frame_id, sprintf('%u', objRequest.ui32TimestampID)) && ...
                abs(strMeta.exposure_s - dCommand_s) <= 1e-6*dCommand_s && ...
                strcmp(strMeta.bayer_pattern, char(self.enumBayerPattern)) && strMeta.has_sensitivity_map && ...
                strMeta.sample_noise == self.bEnableDetectorNoise, ...
                'CSensorCamera:Stale', 'Unexpected detector frame, exposure or readout.');

            dCodes = objFrame.getDigitalCodes();
            ui8Image = CodesToUint8WithoutBias(dCodes, uint8(strMeta.detector_bit_depth), ...
                [strMeta.height_px, strMeta.width_px], strMeta.gain_electrons_per_DN, strMeta.offset_electrons);
            if nargout > 1
                ui16Raw = uint16(dCodes);
            end
        end
    end
end
