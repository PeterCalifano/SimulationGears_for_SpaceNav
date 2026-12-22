classdef (Sealed) CSensorCamera < handle
    %% DESCRIPTION
    % Physical camera rendered by Spectra-RT. The constructor passes the camera geometry, optics,
    % detector response and noise to the renderer. acquire renders one frame and returns its raw ADC
    % codes. convertRawToUint8 gives the 8-bit image of a raw frame.
    % The calibration comes with objCamera and its sensor metadata.
    % --------------------------------------------------------------------------------------------------
    %% CHANGELOG
    % 16-12-2026  Pietro Califano, Codex (gpt-6.3-astra)  Bind geometry and radiometry once.
    % 18-12-2026  Pietro Califano, Claude (Opus 5.5)  Add bEnableDetectorNoise to acquire without noise.
    % 21-12-2026  Pietro Califano, Claude (Opus 5.5)  Read the Bayer tile and the light-collection model as enums.
    % 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Take the exposure limits from the sensor metadata.
    % 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Check the camera values before any renderer call.
    % 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Return the raw codes; convert to 8 bits in a method.
    % --------------------------------------------------------------------------------------------------
    %% DEPENDENCIES
    % CCameraIntrinsics, spectra_rt, SImageRequest, SubmitSpectraFrame, ConvertRawToUint8,
    % EnumBayerPattern, EnumLightCollectionModel.
    % --------------------------------------------------------------------------------------------------

    properties (SetAccess = private)
        dWorldUnit_m (1,1) double

        % Shortest and longest commanded exposure, from the sensor metadata.
        dExposureLimits_s (1,2) double
    end

    properties (Access = private)
        objRenderer
        dLastFrame (1,1) double = -1
        dSunRadius_m (1,1) double
        dBitDepth (1,1) double
        dGain_e_per_DN (1,1) double
        dOffset_e (1,1) double
        enumBayerPattern (1,1) EnumBayerPattern
        bEnableDetectorNoise (1,1) logical
    end

    methods
        function self = CSensorCamera(objRenderer, objCamera, dSensitivity, dExposure_s, ...
                                      ui64Seed, dSunRadius_m, bEnableDetectorNoise)
            %% SIGNATURE
            % self = CSensorCamera(objRenderer, objCamera, dSensitivity, dExposure_s, ...
            %                      ui64Seed, dSunRadius_m, bEnableDetectorNoise)
            % --------------------------------------------------------------------------------------
            %% DESCRIPTION
            % Configure the camera of a renderer whose scene is already built. Spectra-RT measures the
            % principal point from the image corner. MATLAB pixel centres start at (1,1).
            % A missing read noise or dark current counts as zero and gives a warning. Any other missing
            % detector value is an error.
            % --------------------------------------------------------------------------------------
            %% INPUT
            % objRenderer           Scene with calibrated illumination and built geometry.
            % objCamera             Physical intrinsics and sensor metadata. A principal point off the
            %                       image centre needs a Spectra-RT build that applies it.
            % dSensitivity          Relative sensitivity of each pixel.
            % dExposure_s           Initial integration duration in seconds, inside the limits of the
            %                       sensor metadata.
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
            % 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Name missing values, apply the scalar
            %                                                 transmittance, check that the renderer
            %                                                 applies the principal point.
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
                ui64Seed (1,1) uint64
                dSunRadius_m (1,1) double {mustBeFinite, mustBePositive}
                bEnableDetectorNoise (1,1) logical = true
            end
            arguments (Output)
                self (1,1) CSensorCamera
            end

            % Check that the metadata describes a physical detector and names every value it needs.
            objMetadata = objCamera.objSensorMetadata;
            assert(objMetadata.enumBayerPattern ~= EnumBayerPattern.NONE && ...
                objMetadata.enumLightCollectionModel ~= EnumLightCollectionModel.NONE && ...
                isequal(size(dSensitivity), objCamera.ImageSize), ...
                'CSensorCamera:Calibration', 'Supply a complete sensor and one sensitivity value per pixel.');
            charNeeded = ["dGainElectronsPerDN", "dFullWellElectrons", "dDetectorBitDepth", ...
                "dOffsetElectrons", "dFNumber", "dPixelPitchMicrometers", "dExposureLimits_s"];
            bMissing = arrayfun(@(charName) isempty(objMetadata.(charName)), charNeeded);
            assert(~any(bMissing), 'CSensorCamera:MissingValue', 'The sensor metadata has no %s.', ...
                strjoin(charNeeded(bMissing), ', '));

            % Check the values that the renderer or the 8-bit conversion cannot represent.
            assert(objMetadata.dDetectorBitDepth >= 8 && objMetadata.dDetectorBitDepth <= 16 && ...
                objMetadata.dOffsetElectrons >= 0, 'CSensorCamera:Digitization', ...
                'Give a bit depth from 8 to 16 and a nonnegative offset.');

            % A Spectra-RT build without this getter always projects through the image centre.
            bAppliesPrincipalPoint = ismethod(objRenderer, 'getCameraPrincipalPointEigen_px');
            dCentre_px = (flip(objCamera.ImageSize) + 1) / 2;
            assert(bAppliesPrincipalPoint || isequal(objCamera.PrincipalPoint, dCentre_px), ...
                'CSensorCamera:PrincipalPoint', ['The principal point %s px is not the image centre ', ...
                '%s px. This Spectra-RT build does not apply the principal point.'], ...
                mat2str(objCamera.PrincipalPoint), mat2str(dCentre_px));

            self.dExposureLimits_s = objMetadata.dExposureLimits_s;
            assert(dExposure_s >= self.dExposureLimits_s(1) && dExposure_s <= self.dExposureLimits_s(2), ...
                'CSensorCamera:Exposure', 'Initial exposure outside the limits of the camera.');
            assert(ismethod(objRenderer, 'configureCameraParameters') && ...
                ismethod(objRenderer, 'setFilmExposureTime_s'), 'CSensorCamera:Provider', ...
                'Load the Spectra-RT physical camera bindings.');

            % Pass the geometry in millimetres and micrometres.
            dPitch_um = objMetadata.dPixelPitchMicrometers(:);
            dFocal_mm = objCamera.FocalLength(:) .* dPitch_um / 1000;
            dPrincipal_px = objCamera.PrincipalPoint(:) - 0.5;
            objGeometry = spectra_rt.SCameraGeometry(objCamera.ImageSize(2), objCamera.ImageSize(1), ...
                dFocal_mm, dPrincipal_px, dPitch_um);

            % Pass the detector response and the optics transmission as wavelength tables. A scalar
            % transmission is constant over the wavelengths of the response.
            dResponse = [objMetadata.dQuantumEfficiencyWavelengthNm(:), objMetadata.dWavebandQuantumEfficiency];
            if ~isempty(objMetadata.dOpticsTransmittanceSamples)
                dOptics = [objMetadata.dOpticsWavelengthNm(:), objMetadata.dOpticsTransmittanceSamples(:)];
            elseif ~isempty(objMetadata.dOpticsTransmittance)
                dOptics = [dResponse([1, end], 1), repmat(objMetadata.dOpticsTransmittance, 2, 1)];
            else
                dOptics = [];
            end
            objRadiometry = spectra_rt.SCameraRadiometry(objMetadata.dFNumber, ...
                objMetadata.enumLightCollectionModel == EnumLightCollectionModel.IDEAL_COSINE_FOURTH, ...
                dOptics, dResponse, char(objMetadata.enumBayerPattern));
            objRadiometry.setDigitization(objMetadata.dDetectorBitDepth, objMetadata.dFullWellElectrons, ...
                objMetadata.dGainElectronsPerDN, objMetadata.dOffsetElectrons, dExposure_s);
            objRenderer.configureCameraParameters(objGeometry, objRadiometry);

            % Use zero for a noise source without a value, and name it in a warning.
            dDarkCurrent_e_per_s = objMetadata.dDarkCurrentElectronsPerSec;
            if isempty(dDarkCurrent_e_per_s)
                warning('CSensorCamera:MissingNoise', ...
                    'The sensor metadata has no dDarkCurrentElectronsPerSec. The camera has no dark current.');
                dDarkCurrent_e_per_s = 0;
            end
            dReadNoiseSigma_e = objMetadata.dReadNoiseSigmaElectrons;
            if isempty(dReadNoiseSigma_e)
                warning('CSensorCamera:MissingNoise', ...
                    'The sensor metadata has no dReadNoiseSigmaElectrons. The camera has no read noise.');
                dReadNoiseSigma_e = 0;
            end

            % Set the dark current, the read noise and the relative sensitivity of each pixel.
            objRenderer.setDetectorNoise(dDarkCurrent_e_per_s, dReadNoiseSigma_e, bEnableDetectorNoise, ui64Seed);
            objRenderer.setDetectorResponseMaps(dSensitivity, [], uint32(0), uint32(0));

            % Read the geometry and the exposure back from the renderer, which stores single precision.
            assert(isequal(flipud(objRenderer.getFrameBufferSizeEigen())', objCamera.ImageSize) && ...
                all(abs(objRenderer.getCameraFocalLengthEigen_mm() - dFocal_mm) <= 1e-6*dFocal_mm) && ...
                all(abs(objRenderer.getFilmPixelSizeEigen_um() - dPitch_um) <= 1e-6*dPitch_um) && ...
                abs(objRenderer.getFilmExposureTime_s() - dExposure_s) <= 1e-6*dExposure_s, ...
                'CSensorCamera:Geometry', 'The renderer does not hold the requested geometry and exposure.');
            assert(~bAppliesPrincipalPoint || all(abs(objRenderer.getCameraPrincipalPointEigen_px() - ...
                dPrincipal_px) <= 1e-6*flip(objCamera.ImageSize(:))), 'CSensorCamera:Geometry', ...
                'The renderer does not hold the requested principal point.');

            self.objRenderer = objRenderer;
            self.dWorldUnit_m = objRenderer.getWorldUnit_m();
            self.dSunRadius_m = dSunRadius_m;
            self.dBitDepth = objMetadata.dDetectorBitDepth;
            self.dGain_e_per_DN = objMetadata.dGainElectronsPerDN;
            self.dOffset_e = objMetadata.dOffsetElectrons;
            self.enumBayerPattern = objMetadata.enumBayerPattern;
            self.bEnableDetectorNoise = bEnableDetectorNoise;
        end

        function ui16Raw = acquire(self, objRequest)
            %% SIGNATURE
            % ui16Raw = self.acquire(objRequest)
            % --------------------------------------------------------------------------------------------------
            %% DESCRIPTION
            % Render one frame and return its ADC codes as read, with the detector offset.
            % --------------------------------------------------------------------------------------------------
            %% INPUT
            % self          Configured sensor.
            % objRequest    One pose, with strictly increasing timestamp ID.
            % --------------------------------------------------------------------------------------------------
            %% OUTPUT
            % ui16Raw       ADC codes at the bit depth of the detector.
            % --------------------------------------------------------------------------------------------------
            %% CHANGELOG
            % 15-12-2026  Pietro Califano, Codex (GPT-6)  Separate the raw codes from the navigation image.
            % 16-12-2026  Pietro Califano, Codex (gpt-6.3-astra)  Set exposure and acquire the ADC plane.
            % 18-12-2026  Pietro Califano, Claude (Opus 5.5)  Compare the frame noise flag with the configured one.
            % 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Compare the length unit with a tolerance.
            % 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Return the raw codes only.
            % --------------------------------------------------------------------------------------------------
            %% DEPENDENCIES
            % SubmitSpectraFrame, CSensorFrameFacade.
            % --------------------------------------------------------------------------------------------------

            %% Function code

            arguments (Input)
                self (1,1) CSensorCamera
                objRequest (1,1) SImageRequest
            end
            arguments (Output)
                ui16Raw (:,:) uint16
            end

            % The frame ID must increase, fit in an int32 and keep the renderer sample index below 2^32.
            AssertNoHostedEffects(objRequest.objImageErrorSettings);
            dFrame = double(objRequest.ui32TimestampID);
            assert(dFrame > self.dLastFrame && dFrame <= double(intmax('int32')) && ...
                (dFrame + 1) * double(self.objRenderer.getNumSampleRaysPerPixel()) <= 2^32, ...
                'CSensorCamera:FrameID', 'Duplicate, decreasing or overflowing exposure ID.');

            % The renderer stores the mesh unit in single precision.
            assert(abs(objRequest.dLengthUnit_m - self.dWorldUnit_m) <= 1e-6*self.dWorldUnit_m, ...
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

            % The binding returns the uint16 codes as doubles.
            ui16Raw = uint16(objFrame.getDigitalCodes());
        end

        function ui8Image = convertRawToUint8(self, ui16Raw)
            %% SIGNATURE
            % ui8Image = self.convertRawToUint8(ui16Raw)
            % --------------------------------------------------------------------------------------------------
            %% DESCRIPTION
            % Convert raw codes of this camera to the 8-bit image without the detector offset.
            % --------------------------------------------------------------------------------------------------
            %% INPUT
            % self          Configured sensor.
            % ui16Raw       Raw codes from acquire.
            % --------------------------------------------------------------------------------------------------
            %% OUTPUT
            % ui8Image      8-bit image, zero at the detector offset.
            % --------------------------------------------------------------------------------------------------
            %% CHANGELOG
            % 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Split the conversion from acquire.
            % --------------------------------------------------------------------------------------------------
            %% DEPENDENCIES
            % ConvertRawToUint8.
            % --------------------------------------------------------------------------------------------------

            %% Function code

            arguments (Input)
                self (1,1) CSensorCamera
                ui16Raw (:,:)
            end
            arguments (Output)
                ui8Image (:,:) uint8
            end

            ui8Image = ConvertRawToUint8(ui16Raw, self.dBitDepth, self.dGain_e_per_DN, self.dOffset_e);
        end
    end
end
