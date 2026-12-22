classdef testLoadCameraProfile < matlab.unittest.TestCase
    %% DESCRIPTION
    % Load fixture camera profiles written to a temporary folder and the tracked catalogue template.
    % Expected values are the numbers the fixture or the template gives.
    % --------------------------------------------------------------------------------------------------
    %% CHANGELOG
    % 21-12-2026  Pietro Califano, Claude (Opus 5.5)  Test plain numbers, CSV curves, flat fields, keys.
    % 21-12-2026  Pietro Califano, Claude (Opus 5.5)  Use the generic camera and calibration names.
    % 21-12-2026  Pietro Califano, Claude (Opus 5.5)  Load the template; skip without the real catalogue.
    % 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Test measured flats named in the catalogue.
    % 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Test the detector and curve ranges.
    % 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Test a repeated id and null noise; drop the SImageRequest limits.
    % --------------------------------------------------------------------------------------------------
    %% DEPENDENCIES
    % LoadCameraProfile, ResolveSimGearsDataRoot, EnumBayerPattern, EnumLightCollectionModel,
    % DataHash, fitswrite.
    % --------------------------------------------------------------------------------------------------

    properties
        charFolder (1,1) string
    end

    methods (TestMethodSetup)
        function makeFolder(self)
            objFolder = self.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
            self.charFolder = objFolder.Folder;
        end
    end

    methods (Test)
        function plainNumbersNeedNoCalibration(self)
            % Plain numbers are constant over wavelength_nm. No CSV or calibration folder is used.
            self.applyFixture(matlab.unittest.fixtures.EnvironmentVariableFixture( ...
                "COSMICA_CAMERA_CAL_DIR", fullfile(self.charFolder, "no_such_folder")));
            [objCamera, ~] = LoadCameraProfile("plain", self.writeProfile(PlainProfile_()));
            objMeta = objCamera.objSensorMetadata;

            self.verifyEqual(objMeta.dQuantumEfficiencyWavelengthNm, [440, 1000]);
            self.verifyEqual(objMeta.dWavebandQuantumEfficiency, ...
                [0.18, 0.17, 0.12; 0.18, 0.17, 0.12]);
            self.verifyEqual(objMeta.charWavebandNames, ["red", "green", "blue"]);
            self.verifyEqual(objMeta.dOpticsWavelengthNm, [440, 1000]);
            self.verifyEqual(objMeta.dOpticsTransmittanceSamples, [0.44, 0.44]);
            self.verifyEmpty(objMeta.dOpticsTransmittance);
            self.verifyFalse(objMeta.bResponseIncludesOptics);

            % The other values are copied as given. 7 mm over a 2 um pitch is 3500 pixels.
            self.verifyEqual(objMeta.dExposureLimits_s, [1e-6, 0.020]);
            self.verifyEqual(objMeta.dFNumber, 2.8);
            self.verifyEqual(objMeta.dPixelPitchMicrometers, [2, 2]);
            self.verifyEqual(objMeta.dDetectorBitDepth, 12);
            self.verifyEqual(objMeta.dDarkCurrentElectronsPerSec, 0);
            self.verifyEqual(objMeta.enumBayerPattern, EnumBayerPattern.RGGB);
            self.verifyEqual(objMeta.enumLightCollectionModel, ...
                EnumLightCollectionModel.IDEAL_COSINE_FOURTH);
            self.verifyEqual(objMeta.charSourceReference, "synthetic test profile");
            self.verifyEqual(objCamera.ImageSize, [6, 8]);
            self.verifyEqual(objCamera.FocalLength, [3500, 3500]);
            self.verifyEqual(objCamera.PrincipalPoint, [4.5, 3.5]);
        end

        function csvReplacesValue(self)
            % A CSV file next to the profile replaces the plain numbers of one curve.
            writelines(["400,0.1,0.2,0.3"; "550,0.4,0.5,0.6"; "700,0.2,0.3,0.1"], ...
                fullfile(self.charFolder, "qe_test.csv"));
            writelines(["420,0.9"; "680,0.8"], fullfile(self.charFolder, "optics_test.csv"));

            cellQe = SetKey_(PlainProfile_(), "quantum_efficiency", "qe_test.csv");
            [objCamera, ~] = LoadCameraProfile("plain", self.writeProfile(cellQe));
            objMeta = objCamera.objSensorMetadata;
            self.verifyEqual(objMeta.dQuantumEfficiencyWavelengthNm, [400, 550, 700]);
            self.verifyEqual(objMeta.dWavebandQuantumEfficiency, ...
                [0.1, 0.2, 0.3; 0.4, 0.5, 0.6; 0.2, 0.3, 0.1]);
            self.verifyEqual(objMeta.dOpticsTransmittanceSamples, [0.44, 0.44]);

            cellOptics = SetKey_(PlainProfile_(), "optics_transmittance", "optics_test.csv");
            [objCamera, ~] = LoadCameraProfile("plain", self.writeProfile(cellOptics));
            objMeta = objCamera.objSensorMetadata;
            self.verifyEqual(objMeta.dOpticsWavelengthNm, [420, 680]);
            self.verifyEqual(objMeta.dOpticsTransmittanceSamples, [0.9, 0.8]);
            self.verifyEqual(objMeta.dWavebandQuantumEfficiency, ...
                [0.18, 0.17, 0.12; 0.18, 0.17, 0.12]);

            % With both curves from files, wavelength_nm has no use and is rejected.
            cellBoth = SetKey_(cellQe, "optics_transmittance", "optics_test.csv");
            self.verifyError(@() LoadCameraProfile("plain", self.writeProfile(cellBoth)), ...
                'LoadCameraProfile:Wavelength');
            cellFiles = SetKey_(cellBoth, "wavelength_nm", missing);
            [objCamera, ~] = LoadCameraProfile("plain", self.writeProfile(cellFiles));
            self.verifyEqual(objCamera.objSensorMetadata.dOpticsTransmittanceSamples, [0.9, 0.8]);
        end

        function flatFieldNoneIsUniform(self)
            % A flat field of none gives one at every pixel of the 6-by-8 detector.
            [~, dSensitivity] = LoadCameraProfile("plain", self.writeProfile(PlainProfile_()));
            self.verifyEqual(dSensitivity, ones(6, 8));
        end

        function invalidChoiceFails(self)
            % Text outside the enum members fails for every fixed choice.
            cellCases = {"flat_field", "dark"; "model", "fisheye"; "collection", "none"; ...
                "bayer", "XYZW"; "quantum_efficiency", "lab"; "optics_transmittance", "none"};
            for dIndex = 1:height(cellCases)
                cellLines = SetKey_(PlainProfile_(), cellCases{dIndex, 1}, cellCases{dIndex, 2});
                self.verifyError(@() LoadCameraProfile("plain", self.writeProfile(cellLines)), ...
                    'LoadCameraProfile:InvalidChoice', cellCases{dIndex, 1});
            end
        end

        function missingOrUnknownKeyFails(self)
            % A missing physical value and an unknown key both fail; nothing takes a default.
            for charKey = ["exposure_limits_s", "f_number", "flat_field", "span_e", "pitch_um"]
                cellLines = SetKey_(PlainProfile_(), charKey, missing);
                self.verifyError(@() LoadCameraProfile("plain", self.writeProfile(cellLines)), ...
                    'LoadCameraProfile:MissingKey', charKey);
            end
            cellLines = [PlainProfile_(); "    gain_e_per_DN: 1"];
            self.verifyError(@() LoadCameraProfile("plain", self.writeProfile(cellLines)), ...
                'LoadCameraProfile:UnknownKey');
            self.verifyError(@() LoadCameraProfile("other", self.writeProfile(PlainProfile_())), ...
                'LoadCameraProfile:UnknownCamera');
        end

        function nullNoiseIsUnknown(self)
            % A null noise value leaves the metadata empty. The other noise value is read as given.
            cellLines = SetKey_(PlainProfile_(), "dark_rate_e_per_s", "3.0");
            cellLines = SetKey_(cellLines, "dark_sigma_DN", "null");
            [objCamera, ~] = LoadCameraProfile("plain", self.writeProfile(cellLines));
            self.verifyEmpty(objCamera.objSensorMetadata.dReadNoiseSigmaElectrons);
            self.verifyEqual(objCamera.objSensorMetadata.dDarkCurrentElectronsPerSec, 3);

            cellLines = SetKey_(PlainProfile_(), "dark_rate_e_per_s", "null");
            [objCamera, ~] = LoadCameraProfile("plain", self.writeProfile(cellLines));
            self.verifyEmpty(objCamera.objSensorMetadata.dDarkCurrentElectronsPerSec);
            self.verifyNotEmpty(objCamera.objSensorMetadata.dReadNoiseSigmaElectrons);
        end

        function repeatedCameraFails(self)
            % Two entries with one id fail, also when they are equal.
            self.verifyError(@() LoadCameraProfile("plain", ...
                self.writeProfile([PlainProfile_(); PlainProfile_()])), ...
                'LoadCameraProfile:RepeatedCamera');
        end

        function valueOutsideRangeFails(self)
            % A 12-bit code ends at 4095, so 4000 above an offset of 96 cannot be reached.
            cellLines = SetKey_(PlainProfile_(), "offset_DN", "96");
            self.verifyError(@() LoadCameraProfile("plain", self.writeProfile(cellLines)), ...
                'LoadCameraProfile:Saturation');
            [objCamera, ~] = LoadCameraProfile("plain", ...
                self.writeProfile(SetKey_(PlainProfile_(), "offset_DN", "95")));
            self.verifyEqual(objCamera.objSensorMetadata.dFullWellElectrons, 4000);
            cellCases = {"offset_DN", "-1", 'MATLAB:LoadCameraProfile:expectedNonnegative'; ...
                "bits", "7", 'MATLAB:LoadCameraProfile:notGreaterEqual'};
            for dIndex = 1:height(cellCases)
                cellLines = SetKey_(PlainProfile_(), cellCases{dIndex, 1}, cellCases{dIndex, 2});
                self.verifyError(@() LoadCameraProfile("plain", self.writeProfile(cellLines)), ...
                    cellCases{dIndex, 3}, cellCases{dIndex, 1});
            end

            % Curves are fractions. Percent fails from plain numbers and from a CSV file.
            writelines(["400,10,20,30"; "700,20,30,10"], fullfile(self.charFolder, "percent.csv"));
            for charCurve = ["[18, 17, 12]", "percent.csv"]
                cellLines = SetKey_(PlainProfile_(), "quantum_efficiency", charCurve);
                self.verifyError(@() LoadCameraProfile("plain", self.writeProfile(cellLines)), ...
                    'LoadCameraProfile:Curve', charCurve);
            end
        end

        function measuredNeedsPairAndFolder(self)
            % measured on one curve only fails. measured anywhere needs the calibration folder.
            self.applyFixture(matlab.unittest.fixtures.EnvironmentVariableFixture( ...
                "COSMICA_CAMERA_CAL_DIR", fullfile(self.charFolder, "no_such_folder")));
            cellLines = SetKey_(PlainProfile_(), "quantum_efficiency", "measured");
            self.verifyError(@() LoadCameraProfile("plain", self.writeProfile(cellLines)), ...
                'LoadCameraProfile:MeasuredOptics');
            % A measured flat field needs calibration_files, and a plain profile must not give it.
            cellLines = SetKey_(PlainProfile_(), "flat_field", "measured");
            self.verifyError(@() LoadCameraProfile("plain", self.writeProfile(cellLines)), ...
                'LoadCameraProfile:CalibrationFiles');
            cellFiles = ["    calibration_files:"; "      flats_sha256: ['a', 'b', 'c', 'd']"];
            self.verifyError(@() LoadCameraProfile("plain", ...
                self.writeProfile([PlainProfile_(); cellFiles])), ...
                'LoadCameraProfile:CalibrationFiles');
            self.verifyError(@() LoadCameraProfile("plain", ...
                self.writeProfile([cellLines; cellFiles])), 'LoadCameraProfile:Calibration');
        end

        function measuredFlatsFillTheirBayerSites(self)
            % Four constant flats 1, 2, 3, 4 for G1, R, B, G2 give [1 2; 3 4] in every GRBG tile.
            self.applyFixture(matlab.unittest.fixtures.EnvironmentVariableFixture( ...
                "COSMICA_CAMERA_CAL_DIR", self.charFolder));
            charHashes = strings(1, 4);
            for dSite = 1:4
                charFlat = char(fullfile(self.charFolder, "flat" + dSite + ".fits"));
                fitswrite(dSite * ones(3, 4), charFlat);
                charHashes(dSite) = DataHash(charFlat, 'file', 'SHA-256');
            end
            cellLines = SetKey_(PlainProfile_(), "flat_field", "measured");
            cellLines = SetKey_(cellLines, "collection", "paraxial");
            cellLines = SetKey_(cellLines, "bayer", "GRBG");
            cellLines = [cellLines; "    calibration_files:"; ...
                "      flats_sha256: ['" + strjoin(charHashes, "', '") + "']"];
            [~, dSensitivity] = LoadCameraProfile("plain", self.writeProfile(cellLines));
            self.verifyEqual(dSensitivity, repmat([1, 2; 3, 4], 3, 4));

            % A file that no longer matches its SHA-256 fails.
            delete(charFlat);
            fitswrite(5 * ones(3, 4), charFlat);
            self.verifyError(@() LoadCameraProfile("plain", self.writeProfile(cellLines)), ...
                'LoadCameraProfile:Calibration');
        end

        function templateExampleLoads(self)
            % The template example uses plain numbers only. Values below are read off the template.
            charTemplate = fullfile(ResolveSimGearsDataRoot(), "cameras", "cameras_template.yml");
            [objCamera, dSensitivity] = LoadCameraProfile("example", charTemplate);
            objMeta = objCamera.objSensorMetadata;

            % 50 mm over a 5 um pitch is 10000 pixels.
            self.verifyEqual(objCamera.ImageSize, [768, 1024]);
            self.verifyEqual(objCamera.FocalLength, [10000, 10000]);
            self.verifyEqual(objCamera.PrincipalPoint, [512.5, 384.5]);
            self.verifyEqual(dSensitivity, ones(768, 1024));
            self.verifyEqual(objMeta.dPixelPitchMicrometers, [5, 5]);
            self.verifyEqual(objMeta.dFNumber, 4);
            self.verifyEqual(objMeta.dExposureLimits_s, [1e-4, 0.1]);
            self.verifyEqual(objMeta.dQuantumEfficiencyWavelengthNm, [400, 700]);
            self.verifyEqual(objMeta.dWavebandQuantumEfficiency, [0.5, 0.6, 0.4; 0.5, 0.6, 0.4]);
            self.verifyEqual(objMeta.dOpticsWavelengthNm, [400, 700]);
            self.verifyEqual(objMeta.dOpticsTransmittanceSamples, [0.9, 0.9]);
            self.verifyFalse(objMeta.bResponseIncludesOptics);
            self.verifyEqual(objMeta.enumBayerPattern, EnumBayerPattern.RGGB);
            self.verifyEqual(objMeta.enumLightCollectionModel, ...
                EnumLightCollectionModel.IDEAL_COSINE_FOURTH);
            self.verifyEqual(objMeta.charSourceReference, ...
                "Generic example values, not a real camera");

            % 40950 e- over 4095 codes is 10 e-/DN: full well 39000 e-, offset 1000 e-.
            % The 1 DN short-dark spread less the 1/12 DN^2 quantization variance gives
            % 10 * sqrt(11/12) e- read noise.
            self.verifyEqual(objMeta.dDetectorBitDepth, 12);
            self.verifyEqual(objMeta.dGainElectronsPerDN, 10, 'AbsTol', 1e-12);
            self.verifyEqual(objMeta.dFullWellElectrons, 39000);
            self.verifyEqual(objMeta.dOffsetElectrons, 1000, 'AbsTol', 1e-9);
            self.verifyEqual(objMeta.dReadNoiseSigmaElectrons, 9.574271077563381, 'AbsTol', 1e-12);
            self.verifyEqual(objMeta.dDarkCurrentElectronsPerSec, 1);
        end

        function missingCatalogueNamesTemplate(self)
            % Without data/cameras/cameras.yml the default load fails and names the template.
            self.applyFixture(matlab.unittest.fixtures.EnvironmentVariableFixture( ...
                "SIMGEARS_DATA_ROOT", self.charFolder));
            self.verifyError(@() LoadCameraProfile("wfov"), 'LoadCameraProfile:MissingCatalogue');
            try
                LoadCameraProfile("wfov");
            catch objError
                self.verifySubstring(objError.message, "cameras_template.yml");
            end
        end
    end

    methods (Access = private)
        function charFile = writeProfile(self, cellLines)
            %% SIGNATURE
            % charFile = self.writeProfile(cellLines)
            % --------------------------------------------------------------------------------------
            %% DESCRIPTION
            % Write the profile lines to profile.yml in the temporary folder.
            % --------------------------------------------------------------------------------------
            %% INPUT
            % cellLines   Profile text, one line per element.
            % --------------------------------------------------------------------------------------
            %% OUTPUT
            % charFile    Path of the written profile.
            % --------------------------------------------------------------------------------------
            %% CHANGELOG
            % 21-12-2026  Pietro Califano, Claude (Opus 5.5)  Write fixture profiles.
            % --------------------------------------------------------------------------------------
            %% DEPENDENCIES
            % writelines.
            % --------------------------------------------------------------------------------------

            %% Function code
            arguments (Input)
                self (1,1) testLoadCameraProfile
                cellLines (:,1) string
            end
            arguments (Output)
                charFile (1,1) string
            end

            charFile = fullfile(self.charFolder, "profile.yml");
            writelines(cellLines, charFile);
        end
    end
end

function cellLines = PlainProfile_()
%% SIGNATURE
% cellLines = PlainProfile_()
% --------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Complete plain-number profile: every key given, no CSV file, flat field none.
% --------------------------------------------------------------------------------------------------
%% INPUT
% None.
% --------------------------------------------------------------------------------------------------
%% OUTPUT
% cellLines   YAML text, one line per element.
% --------------------------------------------------------------------------------------------------
%% CHANGELOG
% 21-12-2026  Pietro Califano, Claude (Opus 5.5)  Define the plain-number fixture.
% --------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% None.
% --------------------------------------------------------------------------------------------------

%% Function code
arguments (Output)
    cellLines (:,1) string
end

cellLines = [
    "plain:"
    "  geometry:"
    "    model: pinhole"
    "    size_wh_px: [8, 6]"
    "    principal_xy_px: [4.5, 3.5]"
    "    pitch_um: 2.0"
    "    focal_mm: 7.0"
    "  radiometry:"
    "    f_number: 2.8"
    "    exposure_limits_s: [1.0e-6, 0.020]"
    "    wavelength_nm: [440, 1000]"
    "    quantum_efficiency: [0.18, 0.17, 0.12]"
    "    optics_transmittance: 0.44"
    "    flat_field: none"
    "    collection: ideal_cosine_fourth"
    "    source: synthetic test profile"
    "    detector:"
    "      bayer: RGGB"
    "      bits: 12"
    "      span_e: 4095"
    "      saturation_DN: 4000"
    "      offset_DN: 10"
    "      dark_sigma_DN: 0.5"
    "      dark_rate_e_per_s: 0"];
end

function cellLines = SetKey_(cellLines, charKey, charValue)
%% SIGNATURE
% cellLines = SetKey_(cellLines, charKey, charValue)
% --------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Replace the value of one key, keeping its indent. A missing value removes the line.
% --------------------------------------------------------------------------------------------------
%% INPUT
% cellLines   YAML text, one line per element.
% charKey     Key to change. It must appear exactly once.
% charValue   New value text, or missing to remove the key.
% --------------------------------------------------------------------------------------------------
%% OUTPUT
% cellLines   Changed YAML text.
% --------------------------------------------------------------------------------------------------
%% CHANGELOG
% 21-12-2026  Pietro Califano, Claude (Opus 5.5)  Edit one fixture key.
% --------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% None.
% --------------------------------------------------------------------------------------------------

%% Function code
arguments (Input)
    cellLines (:,1) string
    charKey (1,1) string
    charValue (1,1) string
end
arguments (Output)
    cellLines (:,1) string
end

bLine = startsWith(strip(cellLines), charKey + ":");
assert(nnz(bLine) == 1, 'testLoadCameraProfile:Fixture', 'Key %s must appear once.', charKey);
if ismissing(charValue)
    cellLines(bLine) = [];
else
    cellLines(bLine) = extractBefore(cellLines(bLine), charKey) + charKey + ": " + charValue;
end
end
