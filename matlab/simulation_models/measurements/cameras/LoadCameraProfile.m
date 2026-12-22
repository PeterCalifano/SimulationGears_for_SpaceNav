function [objCamera, dSensitivity] = LoadCameraProfile(charId, charProfileFile)
%% SIGNATURE
% [objCamera, dSensitivity] = LoadCameraProfile(charId)
% [objCamera, dSensitivity] = LoadCameraProfile(charId, charProfileFile)
% --------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Resolve the simulator camera once. MATLAB uses one-based pixel centres and [height,width].
% The default catalogue is cameras/cameras.yml under ResolveSimGearsDataRoot. It is kept untracked;
% the tracked cameras_template.yml in the same folder documents the layout.
% Each spectral curve is plain numbers, a CSV file next to the profile, or measured. Plain numbers
% are constant over wavelength_nm. measured reads the calibration folder COSMICA_CAMERA_CAL_DIR,
% which only entries that use measured data need. The entry identifies each file by its SHA-256 in
% calibration_files.
% The measured response includes the optics, so quantum_efficiency and optics_transmittance are both
% measured or neither. With flat_field measured and the ideal cosine-fourth collection, the smooth
% shading is removed and the pixel structure kept, because the renderer applies the falloff.
% Fixed text choices convert to enums; other text fails. Every key is required, except radiometry
% (geometry only), wavelength_nm (plain numbers only) and calibration_files (measured data only).
% The source text of each entry gives the origin of its values. EMVA 1288 Linear 4.0 section 2 gives
% the quantization variance included in the observed short-dark spread.
% --------------------------------------------------------------------------------------------------
%% INPUT
% charId           Camera name in the simulator profile catalogue.
% charProfileFile  Camera catalogue. Default: cameras/cameras.yml under ResolveSimGearsDataRoot.
% --------------------------------------------------------------------------------------------------
%% OUTPUT
% objCamera      Physical camera with optional immutable sensor metadata.
% dSensitivity   Relative response per photosite. Empty for geometry alone.
% --------------------------------------------------------------------------------------------------
%% CHANGELOG
% 16-12-2026  Pietro Califano, Codex (gpt-6.3-astra)  Resolve camera profiles and measured arrays.
% 21-12-2026  Pietro Califano, Claude (Opus 5.5)  Convert the Bayer tile and the light-collection model to enums.
% 21-12-2026  Pietro Califano, Claude (Opus 5.5)  Read curves as numbers, CSV or measured; add exposure limits.
% 21-12-2026  Pietro Califano, Claude (Opus 5.5)  Read the default catalogue from the data root.
% 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Take the calibration file identity from the catalogue.
% 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Check the saturation above the offset and the curve range.
% 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Reject a camera id given twice; read a null noise value.
% --------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% yaml.loadFile, yaml.isNull, ResolveSimGearsDataRoot, CCameraIntrinsics, SCameraSensorMetadata,
% EnumBayerPattern, EnumLightCollectionModel, EnumCameraGeometryModel, EnumCameraCalibrationSource,
% DataHash, fitsread, imgaussfilt, readmatrix, validateattributes.
% --------------------------------------------------------------------------------------------------

%% Function code
arguments (Input)
    charId (1,1) string
    charProfileFile (1,1) string = ""
end
arguments (Output)
    objCamera (1,1) CCameraIntrinsics
    dSensitivity (:,:) double
end

% The real catalogue is untracked. Name the template when it is missing.
if strlength(charProfileFile) == 0
    charProfileFile = fullfile(ResolveSimGearsDataRoot(), "cameras", "cameras.yml");
end
assert(isfile(charProfileFile), 'LoadCameraProfile:MissingCatalogue', ['No camera catalogue ', ...
    '%s. Copy data/cameras/cameras_template.yml of SimulationGears to it and add the ', ...
    'cameras (see the README.md next to the template).'], charProfileFile);

% Read one entry. Geometry is required and radiometry is optional.
strProfiles = yaml.loadFile(charProfileFile, "ConvertToArray", true);
assert(isfield(strProfiles, char(charId)), 'LoadCameraProfile:UnknownCamera', ...
    'No camera %s in %s. Camera ids must be valid MATLAB names.', charId, charProfileFile);

% The YAML reader keeps the last of two entries with one id. Count the ids in the text instead.
assert(nnz(startsWith(readlines(charProfileFile), charId + ":")) <= 1, ...
    'LoadCameraProfile:RepeatedCamera', 'Camera %s is given more than once in %s.', charId, charProfileFile);
strCamera = strProfiles.(charId);
AssertKeys_(strCamera, "geometry", "radiometry", charId);

% Build the pinhole camera from the focal length and the pixel pitch.
strGeometry = strCamera.geometry;
charKey = charId + ".geometry";
AssertKeys_(strGeometry, ["model", "size_wh_px", "principal_xy_px", "pitch_um", "focal_mm"], ...
    strings(1, 0), charKey);
ParseChoice_(strGeometry.model, EnumCameraGeometryModel.PINHOLE, charKey + ".model");
AssertNumber_(strGeometry.size_wh_px, {'numel', 2, 'integer', 'positive'}, charKey + ".size_wh_px");
AssertNumber_(strGeometry.principal_xy_px, {'numel', 2, 'real', 'finite'}, ...
    charKey + ".principal_xy_px");
AssertNumber_(strGeometry.pitch_um, {'scalar', 'positive', 'finite'}, charKey + ".pitch_um");
AssertNumber_(strGeometry.focal_mm, {'scalar', 'positive', 'finite'}, charKey + ".focal_mm");
dPitch_um = repmat(strGeometry.pitch_um, 1, 2);
dFocal_px = strGeometry.focal_mm * 1000 ./ dPitch_um;
objCamera = CCameraIntrinsics(dFocal_px, reshape(strGeometry.principal_xy_px, 1, 2), ...
    flip(reshape(strGeometry.size_wh_px, 1, 2)), uint32(1));
if ~isfield(strCamera, 'radiometry')
    objCamera.objSensorMetadata = SCameraSensorMetadata(dPixelPitchMicrometers=dPitch_um);
    dSensitivity = [];
    return
end

% Check the radiometry keys. wavelength_nm goes with plain-number curves only.
strRadio = strCamera.radiometry;
charKey = charId + ".radiometry";
AssertKeys_(strRadio, ["f_number", "exposure_limits_s", "quantum_efficiency", ...
    "optics_transmittance", "flat_field", "collection", "source", "detector"], ...
    ["wavelength_nm", "calibration_files"], charKey);
bPlainCurve = isnumeric(strRadio.quantum_efficiency) || isnumeric(strRadio.optics_transmittance);
assert(isfield(strRadio, 'wavelength_nm') == bPlainCurve, 'LoadCameraProfile:Wavelength', ...
    '%s: give wavelength_nm exactly when a curve uses plain numbers.', charKey);
AssertNumber_(strRadio.f_number, {'scalar', 'positive', 'finite'}, charKey + ".f_number");
AssertNumber_(strRadio.exposure_limits_s, {'numel', 2, 'positive', 'finite', 'nondecreasing'}, ...
    charKey + ".exposure_limits_s");
charSource = strRadio.source;
bSourceText = isStringScalar(charSource) || (ischar(charSource) && isrow(charSource));
assert(bSourceText && strlength(charSource) > 0, 'LoadCameraProfile:Source', ...
    '%s.source must be provenance text.', charKey);
enumFlatField = ParseChoice_(strRadio.flat_field, ...
    [EnumCameraCalibrationSource.NONE, EnumCameraCalibrationSource.MEASURED], ...
    charKey + ".flat_field");
enumCollection = ParseChoice_(strRadio.collection, ...
    [EnumLightCollectionModel.IDEAL_COSINE_FOURTH, EnumLightCollectionModel.PARAXIAL], ...
    charKey + ".collection");

% Check the detector. The short-dark spread includes the quantization variance of 1/12 DN^2.
strDetector = strRadio.detector;
charKey = charId + ".radiometry.detector";
AssertKeys_(strDetector, ["bayer", "bits", "span_e", "saturation_DN", "offset_DN", ...
    "dark_sigma_DN", "dark_rate_e_per_s"], strings(1, 0), charKey);
enumBayer = ParseChoice_(strDetector.bayer, [EnumBayerPattern.GRBG, EnumBayerPattern.RGGB, ...
    EnumBayerPattern.GBRG, EnumBayerPattern.BGGR], charKey + ".bayer");
AssertNumber_(strDetector.bits, {'scalar', 'integer', '>=', 8, '<=', 16}, charKey + ".bits");
AssertNumber_(strDetector.span_e, {'scalar', 'positive', 'finite'}, charKey + ".span_e");
AssertNumber_(strDetector.offset_DN, {'scalar', 'nonnegative', 'finite'}, ...
    charKey + ".offset_DN");
AssertNumber_(strDetector.saturation_DN, {'scalar', 'positive', 'finite'}, ...
    charKey + ".saturation_DN");
assert(strDetector.saturation_DN + strDetector.offset_DN <= 2^strDetector.bits - 1, ...
    'LoadCameraProfile:Saturation', ['%s: saturation_DN is the level above offset_DN. Their sum ', ...
    'must not exceed the highest code.'], charKey);
dGain_e_per_DN = strDetector.span_e / (2^strDetector.bits - 1);

% A null noise value is unknown and stays empty in the metadata.
dReadNoise_e = zeros(1, 0);
if ~yaml.isNull(strDetector.dark_sigma_DN)
    AssertNumber_(strDetector.dark_sigma_DN, {'scalar', 'finite', '>=', sqrt(1/12)}, ...
        charKey + ".dark_sigma_DN");
    dReadNoise_e = sqrt(strDetector.dark_sigma_DN^2 - 1/12) * dGain_e_per_DN;
end
dDarkCurrent_e_per_s = zeros(1, 0);
if ~yaml.isNull(strDetector.dark_rate_e_per_s)
    AssertNumber_(strDetector.dark_rate_e_per_s, {'scalar', 'nonnegative', 'finite'}, ...
        charKey + ".dark_rate_e_per_s");
    dDarkCurrent_e_per_s = strDetector.dark_rate_e_per_s;
end

% Read the curves: plain numbers over wavelength_nm, a CSV file next to the profile, or measured.
charKey = charId + ".radiometry";
dWavelength_nm = zeros(0, 1);
if bPlainCurve
    AssertNumber_(strRadio.wavelength_nm, {'numel', 2, 'positive', 'finite', 'increasing'}, ...
        charKey + ".wavelength_nm");
    dWavelength_nm = reshape(strRadio.wavelength_nm, 2, 1);
end
charFolder = fileparts(charProfileFile);
[dResponse, bMeasuredResponse] = ReadCurve_(strRadio.quantum_efficiency, 3, dWavelength_nm, ...
    charFolder, charKey + ".quantum_efficiency");
[dOptics, bMeasuredOptics] = ReadCurve_(strRadio.optics_transmittance, 1, dWavelength_nm, ...
    charFolder, charKey + ".optics_transmittance");
assert(bMeasuredResponse == bMeasuredOptics, 'LoadCameraProfile:MeasuredOptics', ['%s: the ', ...
    'measured response includes the optics. Set quantum_efficiency and optics_transmittance ', ...
    'both to measured.'], charKey);

% Only entries that use measured data name calibration files and need the calibration folder.
bMeasuredFlat = enumFlatField == EnumCameraCalibrationSource.MEASURED;
bUsesMeasured = bMeasuredResponse || bMeasuredFlat;
assert(isfield(strRadio, 'calibration_files') == bUsesMeasured, ...
    'LoadCameraProfile:CalibrationFiles', ...
    '%s: give calibration_files exactly when an item is measured.', charKey);
if bUsesMeasured
    charFileKeys = strings(1, 0);
    if bMeasuredFlat
        charFileKeys = "flats_sha256";
    end
    if bMeasuredResponse
        charFileKeys = [charFileKeys, "response_sha256", "response_cells"];
    end
    AssertKeys_(strRadio.calibration_files, charFileKeys, strings(1, 0), ...
        charKey + ".calibration_files");
end
charRoot = getenv('COSMICA_CAMERA_CAL_DIR');
assert(~bUsesMeasured || isfolder(charRoot), 'LoadCameraProfile:Calibration', ...
    '%s uses measured data. Set COSMICA_CAMERA_CAL_DIR to the calibration folder.', charId);
if bMeasuredResponse
    dResponse = MeasuredResponse_(charRoot, strRadio.calibration_files.response_sha256, ...
        strRadio.calibration_files.response_cells, dPitch_um(1), strRadio.f_number, dGain_e_per_DN);
end

objCamera.objSensorMetadata = SCameraSensorMetadata( ...
    dPixelPitchMicrometers=dPitch_um, ...
    dFNumber=strRadio.f_number, ...
    dExposureLimits_s=reshape(strRadio.exposure_limits_s, 1, 2), ...
    dDetectorBitDepth=strDetector.bits, ...
    dFullWellElectrons=round(strDetector.saturation_DN * dGain_e_per_DN), ...
    dGainElectronsPerDN=dGain_e_per_DN, ...
    dOffsetElectrons=strDetector.offset_DN * dGain_e_per_DN, ...
    dReadNoiseSigmaElectrons=dReadNoise_e, ...
    dDarkCurrentElectronsPerSec=dDarkCurrent_e_per_s, ...
    dOpticsWavelengthNm=dOptics(:,1)', ...
    dOpticsTransmittanceSamples=dOptics(:,2)', ...
    dQuantumEfficiencyWavelengthNm=dResponse(:,1)', ...
    dWavebandQuantumEfficiency=dResponse(:,2:4), ...
    charWavebandNames=["red","green","blue"], ...
    enumBayerPattern=enumBayer, ...
    bResponseIncludesOptics=bMeasuredResponse, ...
    enumLightCollectionModel=enumCollection, ...
    charSourceReference=string(charSource));

% A flat field of none is uniform. measured reads the four measured flats in GRBG order.
if ~bMeasuredFlat
    dSensitivity = ones(objCamera.ImageSize);
else
    assert(enumBayer == EnumBayerPattern.GRBG, 'LoadCameraProfile:Parity', ...
        'The measured G1, R, B, G2 flats require GRBG parity.');
    dSensitivity = ReadMeasuredFlat_(charRoot, string(strRadio.calibration_files.flats_sha256), ...
        objCamera.ImageSize, enumCollection == EnumLightCollectionModel.IDEAL_COSINE_FOURTH);
end
end

function AssertKeys_(strSection, charRequired, charOptional, charSection)
%% SIGNATURE
% AssertKeys_(strSection, charRequired, charOptional, charSection)
% --------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Fail on a missing required key or on a key the profile layout does not define.
% --------------------------------------------------------------------------------------------------
%% INPUT
% strSection     Parsed YAML map.
% charRequired   Keys that must be present.
% charOptional   Keys that may be present.
% charSection    Section name for the error message.
% --------------------------------------------------------------------------------------------------
%% OUTPUT
% None.
% --------------------------------------------------------------------------------------------------
%% CHANGELOG
% 21-12-2026  Pietro Califano, Claude (Opus 5.5)  Check the profile keys.
% --------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% None.
% --------------------------------------------------------------------------------------------------

%% Function code
arguments (Input)
    strSection
    charRequired (1,:) string
    charOptional (1,:) string
    charSection (1,1) string
end

assert(isstruct(strSection) && isscalar(strSection), 'LoadCameraProfile:MissingKey', ...
    '%s must be a map of keys.', charSection);
charKeys = string(fieldnames(strSection))';
charMissing = setdiff(charRequired, charKeys);
charUnknown = setdiff(charKeys, [charRequired, charOptional]);
assert(isempty(charMissing), 'LoadCameraProfile:MissingKey', '%s misses: %s.', ...
    charSection, strjoin(charMissing, ', '));
assert(isempty(charUnknown), 'LoadCameraProfile:UnknownKey', '%s has unknown keys: %s.', ...
    charSection, strjoin(charUnknown, ', '));
end

function AssertNumber_(value, cellAttributes, charKey)
%% SIGNATURE
% AssertNumber_(value, cellAttributes, charKey)
% --------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Fail unless a profile value is numeric with the given validateattributes attributes.
% --------------------------------------------------------------------------------------------------
%% INPUT
% value            Parsed YAML value.
% cellAttributes   validateattributes attributes, for example {'scalar', 'positive'}.
% charKey          Key name for the error message.
% --------------------------------------------------------------------------------------------------
%% OUTPUT
% None.
% --------------------------------------------------------------------------------------------------
%% CHANGELOG
% 21-12-2026  Pietro Califano, Claude (Opus 5.5)  Check numeric profile values.
% --------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% validateattributes.
% --------------------------------------------------------------------------------------------------

%% Function code
arguments (Input)
    value
    cellAttributes (1,:) cell
    charKey (1,1) string
end

validateattributes(value, {'numeric'}, cellAttributes, 'LoadCameraProfile', char(charKey));
end

function enumChoice = ParseChoice_(value, enumAllowed, charKey)
%% SIGNATURE
% enumChoice = ParseChoice_(value, enumAllowed, charKey)
% --------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Convert profile text to one of the allowed enum members, ignoring case. Any other value fails.
% --------------------------------------------------------------------------------------------------
%% INPUT
% value         Parsed YAML value.
% enumAllowed   Enum members the key accepts.
% charKey       Key name for the error message.
% --------------------------------------------------------------------------------------------------
%% OUTPUT
% enumChoice    Matching enum member.
% --------------------------------------------------------------------------------------------------
%% CHANGELOG
% 21-12-2026  Pietro Califano, Claude (Opus 5.5)  Convert profile text to enums.
% --------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% None.
% --------------------------------------------------------------------------------------------------

%% Function code
arguments (Input)
    value
    enumAllowed (1,:)
    charKey (1,1) string
end
arguments (Output)
    enumChoice (1,1)
end

charNames = string(enumAllowed);
bMatch = false(size(charNames));
if isStringScalar(value) || (ischar(value) && isrow(value))
    bMatch = strcmpi(value, charNames);
end
assert(any(bMatch), 'LoadCameraProfile:InvalidChoice', '%s must be one of: %s.', ...
    charKey, strjoin(lower(charNames), ', '));
enumChoice = enumAllowed(bMatch);
end

function [dCurve, bMeasured] = ReadCurve_(value, dNumValues, dWavelength_nm, charFolder, charKey)
%% SIGNATURE
% [dCurve, bMeasured] = ReadCurve_(value, dNumValues, dWavelength_nm, charFolder, charKey)
% --------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Read one spectral curve. Plain numbers are constant at both wavelength nodes. A CSV file holds
% the wavelength in nm, then the values. measured returns no rows; the caller reads the response.
% --------------------------------------------------------------------------------------------------
%% INPUT
% value            Parsed YAML value: numbers, a CSV file name or measured.
% dNumValues       Values per wavelength: 3 for R, G, B quantum efficiency, 1 for transmittance.
% dWavelength_nm   First and last wavelength for plain numbers, as a column.
% charFolder       Folder of the profile file, where CSV files sit.
% charKey          Key name for the error messages.
% --------------------------------------------------------------------------------------------------
%% OUTPUT
% dCurve      Wavelength in nm, then the values, one row per wavelength.
% bMeasured   True when the curve comes from the measured calibration.
% --------------------------------------------------------------------------------------------------
%% CHANGELOG
% 21-12-2026  Pietro Califano, Claude (Opus 5.5)  Read curves as numbers, CSV files or measured.
% --------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% readmatrix, EnumCameraCalibrationSource.
% --------------------------------------------------------------------------------------------------

%% Function code
arguments (Input)
    value
    dNumValues (1,1) double {mustBeInteger, mustBePositive}
    dWavelength_nm (:,1) double
    charFolder (1,1) string
    charKey (1,1) string
end
arguments (Output)
    dCurve (:,:) double
    bMeasured (1,1) logical
end

bText = isStringScalar(value) || (ischar(value) && isrow(value));
bMeasured = false;
if isnumeric(value)
    AssertNumber_(value, {'numel', dNumValues, 'real', 'finite'}, charKey);
    dCurve = [dWavelength_nm, repmat(reshape(value, 1, dNumValues), 2, 1)];
elseif bText && endsWith(value, ".csv")
    charFile = fullfile(charFolder, value);
    assert(isfile(charFile), 'LoadCameraProfile:Curve', '%s: no file %s.', charKey, charFile);
    dCurve = readmatrix(charFile);
    assert(size(dCurve, 1) >= 2 && size(dCurve, 2) == dNumValues + 1, 'LoadCameraProfile:Curve', ...
        '%s: %s needs at least two rows of wavelength and %d values.', ...
        charKey, charFile, dNumValues);
else
    % Any other text must name the measured calibration.
    bMeasured = bText && strcmpi(value, string(EnumCameraCalibrationSource.MEASURED));
    assert(bMeasured, 'LoadCameraProfile:InvalidChoice', ...
        '%s must be numbers, a CSV file name or measured.', charKey);
    dCurve = zeros(0, dNumValues + 1);
end
assert(all(dCurve(:, 2:end) >= 0 & dCurve(:, 2:end) <= 1, 'all'), 'LoadCameraProfile:Curve', ...
    '%s: give values from 0 to 1, not percent.', charKey);
end

function dSensitivity = ReadMeasuredFlat_(charRoot, charHashes, dSizeHW_px, bRemoveFieldShading)
%% SIGNATURE
% dSensitivity = ReadMeasuredFlat_(charRoot, charHashes, dSizeHW_px, bRemoveFieldShading)
% --------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Interleave the four measured flats, one per channel, in GRBG order. With bRemoveFieldShading, keep
% only the normalized pixel structure after removing the smooth shading.
% --------------------------------------------------------------------------------------------------
%% INPUT
% charRoot              Calibration directory.
% charHashes            SHA-256 of the G1, R, B and G2 flats, in this order.
% dSizeHW_px            Native detector dimensions.
% bRemoveFieldShading   Remove the field response before transfer.
% --------------------------------------------------------------------------------------------------
%% OUTPUT
% dSensitivity   Relative response of each undisturbed photosite.
% --------------------------------------------------------------------------------------------------
%% CHANGELOG
% 16-12-2026  Pietro Califano, Codex (gpt-6.3-astra)  Set measured arrays at camera setup.
% 21-12-2026  Pietro Califano, Claude (Opus 5.5)  Name the shading switch after what it does.
% 21-12-2026  Pietro Califano, Claude (Opus 5.5)  Find the masters by SHA-256.
% 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Take the SHA-256 of each flat from the catalogue.
% --------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% FindCalibrationFiles_, fitsread, imgaussfilt.
% --------------------------------------------------------------------------------------------------

%% Function code
arguments (Input)
    charRoot (1,:) char {mustBeFolder}
    charHashes (1,4) string
    dSizeHW_px (1,2) double {mustBeInteger, mustBePositive}
    bRemoveFieldShading (1,1) logical
end
arguments (Output)
    dSensitivity (:,:) double
end

charFiles = FindCalibrationFiles_(charRoot, charHashes, ...
    ["flat G1", "flat R", "flat B", "flat G2"]);
dSensitivity = nan(dSizeHW_px);
for dSite = 1:4
    % Work in the channel grid. A five-site sigma spans ten pitches on the sensor.
    dPlane = double(fitsread(charFiles(dSite)));
    assert(isequal(2 * size(dPlane), dSizeHW_px) && all(isfinite(dPlane) & dPlane > 0, 'all'), ...
        'LoadCameraProfile:Plane', 'Invalid channel dimensions or response.');
    if bRemoveFieldShading
        dField = imgaussfilt(dPlane, 5, ...
            'FilterSize', 31, 'Padding', 'symmetric', 'FilterDomain', 'spatial');
        dPlane = dPlane ./ dField;
        dPlane = dPlane / mean(dPlane, 'all');
    end

    % Keep the original CFA parity and orientation.
    dRow = 1 + floor((dSite-1)/2);
    dColumn = 1 + mod(dSite-1, 2);
    dSensitivity(dRow:2:end, dColumn:2:end) = dPlane;
end
end

function dResponse = MeasuredResponse_(charRoot, charHash, charCells, dPitch_um, dFNumber, ...
    dGain_e_per_DN)
%% SIGNATURE
% dResponse = MeasuredResponse_(charRoot, charHash, charCells, dPitch_um, dFNumber, dGain_e_per_DN)
% --------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Convert the measured radiance response using photon energy and paraxial throughput. This
% includes the optics.
% --------------------------------------------------------------------------------------------------
%% INPUT
% charRoot         Calibration directory.
% charHash         SHA-256 of the spreadsheet with the measured response.
% charCells        Cell range on its first sheet: wavelength in nm, G1, R, B, G2.
% dPitch_um        Pixel pitch in micrometres.
% dFNumber         Lens f-number.
% dGain_e_per_DN   Assumed gain in electrons per DN.
% --------------------------------------------------------------------------------------------------
%% OUTPUT
% dResponse        Wavelength in nm and equivalent R, G, B quantum efficiencies.
% --------------------------------------------------------------------------------------------------
%% CHANGELOG
% 16-12-2026  Pietro Califano, Codex (gpt-6.3-astra)  Read the original measurement.
% 21-12-2026  Pietro Califano, Claude (Opus 5.5)  Find the spreadsheet by SHA-256.
% 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Take the SHA-256 and the cell range from the catalogue.
% --------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% FindCalibrationFiles_, readmatrix.
% --------------------------------------------------------------------------------------------------

%% Function code
arguments (Input)
    charRoot (1,:) char {mustBeFolder}
    charHash (1,1) string
    charCells (1,1) string
    dPitch_um (1,1) double {mustBePositive}
    dFNumber (1,1) double {mustBePositive}
    dGain_e_per_DN (1,1) double {mustBePositive}
end
arguments (Output)
    dResponse (:,4) double
end

charFile = FindCalibrationFiles_(charRoot, charHash, "spectral response");
dData = readmatrix(charFile, 'FileType', 'spreadsheet', 'Sheet', 1, 'Range', charCells);
dWave_nm = dData(:,1);
dEnergy_J = (6.62607015e-34 * 299792458) ./ (dWave_nm * 1e-9);
dScale = dEnergy_J * dGain_e_per_DN * 4 * dFNumber^2 / (pi * (dPitch_um*1e-6)^2);
dRGB = [dData(:,3), (dData(:,2) + dData(:,5))/2, dData(:,4)];
dResponse = [dWave_nm, round(max(0, dRGB .* dScale), 10, 'significant')];
end

function charFiles = FindCalibrationFiles_(charRoot, charHashes, charItems)
%% SIGNATURE
% charFiles = FindCalibrationFiles_(charRoot, charHashes, charItems)
% --------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Find each calibration file by its SHA-256 among the files of the folder. File names are not used.
% Fail when no file or more than one file has a requested hash.
% --------------------------------------------------------------------------------------------------
%% INPUT
% charRoot     Calibration directory. Subfolders are not searched.
% charHashes   SHA-256 of each wanted file, lower-case hexadecimal.
% charItems    Name of each wanted item for the error message.
% --------------------------------------------------------------------------------------------------
%% OUTPUT
% charFiles    Path of each wanted file, in the order of charHashes.
% --------------------------------------------------------------------------------------------------
%% CHANGELOG
% 21-12-2026  Pietro Califano, Claude (Opus 5.5)  Find calibration files by content.
% --------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% DataHash.
% --------------------------------------------------------------------------------------------------

%% Function code
arguments (Input)
    charRoot (1,:) char {mustBeFolder}
    charHashes (1,:) string
    charItems (1,:) string
end
arguments (Output)
    charFiles (1,:) string
end

% Hash every file of the folder once.
strFiles = dir(charRoot);
strFiles = strFiles(~[strFiles.isdir]);
charPaths = string({strFiles.folder}) + filesep + string({strFiles.name});
charFolderHashes = strings(size(charPaths));
for dFile = 1:numel(charPaths)
    charFolderHashes(dFile) = DataHash(char(charPaths(dFile)), 'file', 'SHA-256');
end

% Each wanted hash must match exactly one file.
charFiles = strings(size(charHashes));
for dItem = 1:numel(charHashes)
    bMatch = charFolderHashes == charHashes(dItem);
    assert(nnz(bMatch) == 1, 'LoadCameraProfile:Calibration', ...
        'Calibration %s: %d files in %s have SHA-256 %s; expected exactly one.', ...
        charItems(dItem), nnz(bMatch), charRoot, charHashes(dItem));
    charFiles(dItem) = charPaths(bMatch);
end
end
