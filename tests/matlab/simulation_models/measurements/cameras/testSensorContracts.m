classdef testSensorContracts < matlab.unittest.TestCase
    %% DESCRIPTION
    % Camera ownership and provider checks without native dependencies.
    % --------------------------------------------------------------------------------------------------
    %% CHANGELOG
    % 15-12-2026  Pietro Califano, Codex (GPT-6)  Check invalid and ambiguous camera inputs before rendering.
    % 16-12-2026  Pietro Califano, Codex (gpt-6.3-astra)  Reject providers without physical bindings before rendering.
    % 21-12-2026  Pietro Califano, Claude (Opus 5.5)  Pass the Bayer tile as an enum.
    % --------------------------------------------------------------------------------------------------
    %% DEPENDENCIES
    % CSensorCamera, AssertNoHostedEffects, CNativeDetectorRendererFixture.
    % --------------------------------------------------------------------------------------------------

    methods (Test)
        function hostedAliases(self)
            % Reject every hosted control independently, including deterministic and dormant stages.
            cellFields = {'dMeanGenericWN', 'dSigmaDigitNumRelGenericWN', 'dSigmaGenericWNRel', ...
                'dSigmaGenericWN', 'dSigmaGenericBlur', 'dDeadPixelPerc', 'dDeadBucketFraction', ...
                'dGammaValue', 'dBloomingProbability', 'dBloomPoissonMean', 'dPartialBloomFraction', ...
                'dBrightSpotsProbability', 'dBrightSpotsPoissonRate', 'bAddShotNoise'};
            for dIndex = 1:numel(cellFields)
                objSettings = SImageErrorsPipelineSettings();
                objSettings.(cellFields{dIndex}) = 1;
                self.verifyError(@() AssertNoHostedEffects(objSettings), 'AssertNoHostedEffects:Conflict');
            end
        end

        function rejectAmbiguousCalibration(self)
            % Spectra indexes CFA responses as RGB. A combined measurement includes its filter.
            self.verifyError(@() SCameraSensorMetadata(enumBayerPattern=EnumBayerPattern.GRBG, ...
                charWavebandNames=["blue","green","red"], ...
                dWavebandQuantumEfficiency=[0.1,0.2,0.3]), 'SCameraSensorMetadata:InvalidBayer');
            self.verifyError(@() SCameraSensorMetadata(bResponseIncludesOptics=true, ...
                dOpticsWavelengthNm=[400,700], dOpticsTransmittanceSamples=[0.5,0.5]), ...
                'SCameraSensorMetadata:DuplicateOpticalResponse');
        end

        function invalidProvider(self)
            % A partial detector API may never silently downgrade to a preview.
            objProvider = CNativeDetectorRendererFixture();
            self.verifyError(@() CSensorCamera(objProvider, CCameraIntrinsics(), ...
                ones(2), 0.002, [0.001, 0.003], uint64(1), 1), ...
                'CSensorCamera:Provider');
            self.verifyEqual(objProvider.ui32RenderCount, uint32(0));
        end
    end
end
