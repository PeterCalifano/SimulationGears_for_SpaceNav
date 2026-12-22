function ui8Image = CodesToUint8WithoutBias(dCodes, ui8Bits, dSizeHW_px, dGain_e_per_DN, dOffset_e)
%% SIGNATURE
% ui8Image = CodesToUint8WithoutBias(dCodes, ui8Bits, dSizeHW_px, dGain_e_per_DN, dOffset_e)
% -------------------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Convert detector codes to an 8-bit image without the camera's fixed offset (bias). Each code is
% converted to electrons with the detector gain, minus the offset. The electrons are then converted to
% bytes with offset zero and a gain 2^(bits-8) times the detector gain, so one byte holds the same charge
% as in the top-eight-bit reduction. Both steps use the Spectra-RT conversion functions.
% EMVA 1288 Linear 4.0, section 2 (linear signal model with offset).
% -------------------------------------------------------------------------------------------------------------
%% INPUT
% dCodes          [HxW double] Integer detector codes, one per pixel.
% ui8Bits         [1x1 uint8] Detector bit depth, 8 to 16.
% dSizeHW_px      [1x2 double] Expected image size.
% dGain_e_per_DN  [1x1 double] Detector gain in electrons per code.
% dOffset_e       [1x1 double] Detector offset (bias) in electrons.
% -------------------------------------------------------------------------------------------------------------
%% OUTPUT
% ui8Image        [HxW uint8] 8-bit image without the bias.
% -------------------------------------------------------------------------------------------------------------
%% CHANGELOG
% 16-12-2026  Pietro Califano, Codex (gpt-6.3-astra)  Use frame calibration for the bias-free navigation image.
% 16-12-2026  Pietro Califano, Claude (Opus 5.5)  Remove the sensor bias before the 8-bit reduction.
% 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Accept every bit depth from 8 to 16.
% -------------------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% spectra_rt.ConvertDigitalCodesToElectrons, spectra_rt.ConvertElectronsToDigitalCodes.
% -------------------------------------------------------------------------------------------------------------

%% Function code

arguments (Input)
    dCodes (:,:) double {mustBeReal}
    ui8Bits (1,1) uint8
    dSizeHW_px (1,2) double {mustBeInteger, mustBePositive}
    dGain_e_per_DN (1,1) double {mustBeFinite, mustBePositive}
    dOffset_e (1,1) double {mustBeFinite, mustBeNonnegative}
end
arguments (Output)
    ui8Image (:,:) uint8
end

% Validate every site before converting the detector plane.
assert(ui8Bits >= 8 && ui8Bits <= 16, 'CodesToUint8WithoutBias:Depth', 'Expected 8 to 16 bits.');
assert(isequal(size(dCodes), dSizeHW_px), 'CodesToUint8WithoutBias:Shape', 'Expected one code per pixel.');
dMaxCode_DN = 2^double(ui8Bits) - 1;
assert(all(isfinite(dCodes(:))) && all(dCodes(:) == fix(dCodes(:))) && ...
    all(dCodes(:) >= 0) && all(dCodes(:) <= dMaxCode_DN), ...
    'CodesToUint8WithoutBias:InvalidDN', 'Invalid integer detector code.');

% Subtract the offset in electrons, then convert to bytes with zero offset and 2^(bits-8) times the gain.
dSignal_e = spectra_rt.ConvertDigitalCodesToElectrons(dCodes, dGain_e_per_DN, dOffset_e, dMaxCode_DN);
dByteGain_e_per_DN = dGain_e_per_DN * 2^(double(ui8Bits) - 8);
dBytes = spectra_rt.ConvertElectronsToDigitalCodes(dSignal_e, dByteGain_e_per_DN, 0, 255);
ui8Image = uint8(dBytes);
end
