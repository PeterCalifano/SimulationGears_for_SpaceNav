function ui8Image = ConvertRawToUint8(ui16Raw, dBitDepth, dGain_e_per_DN, dOffset_e)
%% SIGNATURE
% ui8Image = ConvertRawToUint8(ui16Raw, dBitDepth, dGain_e_per_DN, dOffset_e)
% -------------------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Convert raw detector codes to an 8-bit image without the camera's fixed offset (bias). Each code is
% converted to electrons with the detector gain, minus the offset. The electrons are then converted to
% bytes with offset zero and a gain 2^(bits-8) times the detector gain, so one byte holds the same charge
% as in the top-eight-bit reduction. Both steps use the Spectra-RT conversion functions.
% EMVA 1288 Linear 4.0, section 2 (linear signal model with offset).
% -------------------------------------------------------------------------------------------------------------
%% INPUT
% ui16Raw         [HxW uint16] Raw detector codes.
% dBitDepth       [1x1 double] Detector bit depth, 8 to 16.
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
% 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Rename from CodesToUint8WithoutBias and take uint16 codes.
% -------------------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% spectra_rt.ConvertDigitalCodesToElectrons, spectra_rt.ConvertElectronsToDigitalCodes.
% -------------------------------------------------------------------------------------------------------------

%% Function code

arguments (Input)
    ui16Raw (:,:) {mustBeA(ui16Raw, 'uint16')}
    dBitDepth (1,1) double {mustBeInteger, mustBeInRange(dBitDepth, 8, 16)}
    dGain_e_per_DN (1,1) double {mustBeFinite, mustBePositive}
    dOffset_e (1,1) double {mustBeFinite, mustBeNonnegative}
end
arguments (Output)
    ui8Image (:,:) uint8
end

% Refuse codes of a detector with more bits.
dMaxCode_DN = 2^dBitDepth - 1;
assert(all(ui16Raw <= dMaxCode_DN, 'all'), 'ConvertRawToUint8:InvalidCode', ...
    'A code exceeds %d, the highest code at %d bits.', dMaxCode_DN, dBitDepth);

% Remove the offset in electrons, then reduce to bytes.
dSignal_e = spectra_rt.ConvertDigitalCodesToElectrons(double(ui16Raw), dGain_e_per_DN, dOffset_e, dMaxCode_DN);
dByteGain_e_per_DN = dGain_e_per_DN * 2^(dBitDepth - 8);
ui8Image = uint8(spectra_rt.ConvertElectronsToDigitalCodes(dSignal_e, dByteGain_e_per_DN, 0, 255));
end
