classdef testCodesToUint8WithoutBias < matlab.unittest.TestCase
    %% DESCRIPTION
    % Bias removal before the 8-bit reduction, through the Spectra-RT conversion functions. Expected values
    % follow the EMVA 1288 Linear 4.0 section 2 model for electron gain and offset.
    % --------------------------------------------------------------------------------------------------
    %% CHANGELOG
    % 16-12-2026  Pietro Califano, Codex (gpt-6.3-astra)  Check known quantized signals with an independent test gain.
    % 16-12-2026  Pietro Califano, Claude (Opus 5.5)  Check bias removal before the 8-bit reduction.
    % 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Check 10-bit and 16-bit codes.
    % --------------------------------------------------------------------------------------------------
    %% DEPENDENCIES
    % CodesToUint8WithoutBias, Spectra-RT package converters.
    % --------------------------------------------------------------------------------------------------

    properties (Constant)
        % Synthetic two-electron gain with a fractional pedestal.
        dGain_e_per_DN = 2
        dOffset_e = 333.8
    end

    methods (TestClassSetup)
        function requireConverters(self)
            self.assumeTrue(~isempty(which('spectra_rt.ConvertDigitalCodesToElectrons')) && ...
                ~isempty(which('spectra_rt.ConvertElectronsToDigitalCodes')), ...
                'Spectra-RT conversion functions are not on the path.');
        end
    end

    methods (Test)
        function biasCodesGiveZero(self)
            % Codes at or below the bias carry no signal and must give byte 0.
            dCodes = [166, 167; 160, 0];
            ui8Image = CodesToUint8WithoutBias(dCodes, uint8(12), [2, 2], self.dGain_e_per_DN, self.dOffset_e);
            self.verifyEqual(ui8Image, zeros(2, 2, 'uint8'));
        end

        function bytesMatchSignal(self)
            % Every code gives a byte within half a byte step plus half a code step of its signal.
            dCodes = 0:4095;
            ui8Image = CodesToUint8WithoutBias(dCodes, uint8(12), [1, 4096], self.dGain_e_per_DN, self.dOffset_e);
            dByteGain_e_per_DN = 16 * self.dGain_e_per_DN;
            dSignal_e = max(dCodes * self.dGain_e_per_DN - self.dOffset_e, 0);
            dError_e = abs(double(ui8Image) * dByteGain_e_per_DN - dSignal_e);
            self.verifyLessThanOrEqual(max(dError_e), dByteGain_e_per_DN / 2 + self.dGain_e_per_DN / 2 + 1e-3);
            self.verifyGreaterThanOrEqual(diff(double(ui8Image)), 0);
        end

        function biasRemovedFromBytes(self)
            % The top-eight-bit reduction keeps the bias near byte 10; this function gives bytes lower by that amount.
            dCodes = [1000, 2000, 3000];
            ui8Image = CodesToUint8WithoutBias(dCodes, uint8(12), [1, 3], self.dGain_e_per_DN, self.dOffset_e);
            self.verifyEqual(ui8Image, uint8([52, 115, 177]));
        end

        function otherBitDepths(self)
            % The bias is 166.9 codes. One byte is 4 codes at 10 bits and 256 codes at 16 bits.
            ui8Image = CodesToUint8WithoutBias([500, 1000], uint8(10), [1, 2], self.dGain_e_per_DN, self.dOffset_e);
            self.verifyEqual(ui8Image, uint8([83, 208]));
            ui8Image = CodesToUint8WithoutBias([40000, 65535], uint8(16), [1, 2], self.dGain_e_per_DN, self.dOffset_e);
            self.verifyEqual(ui8Image, uint8([156, 255]));
        end

        function invalidCodes(self)
            % Out-of-range, non-integer and non-finite codes, a wrong depth and a wrong shape fail before conversion.
            for dValue = [-1, 4096, 8.5, Inf, NaN]
                self.verifyError(@() CodesToUint8WithoutBias(dValue, uint8(12), [1, 1], ...
                    self.dGain_e_per_DN, self.dOffset_e), 'CodesToUint8WithoutBias:InvalidDN');
            end
            for ui8Bits = uint8([7, 17])
                self.verifyError(@() CodesToUint8WithoutBias(123, ui8Bits, [1, 1], ...
                    self.dGain_e_per_DN, self.dOffset_e), 'CodesToUint8WithoutBias:Depth');
            end
            self.verifyError(@() CodesToUint8WithoutBias([1, 2], uint8(12), [2, 1], ...
                self.dGain_e_per_DN, self.dOffset_e), 'CodesToUint8WithoutBias:Shape');
        end
    end
end
