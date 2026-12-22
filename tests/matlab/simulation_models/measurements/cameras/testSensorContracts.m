classdef testSensorContracts < matlab.unittest.TestCase
    %% DESCRIPTION
    % Camera ownership and provider checks without native dependencies.
    % --------------------------------------------------------------------------------------------------
    %% CHANGELOG
    % 15-12-2026  Pietro Califano, Codex (GPT-6)  Check invalid and ambiguous camera inputs before rendering.
    % 16-12-2026  Pietro Califano, Codex (gpt-6.3-astra)  Reject providers without physical bindings before rendering.
    % 21-12-2026  Pietro Califano, Claude (Opus 5.5)  Pass the Bayer tile as an enum.
    % 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Check missing and unsupported camera values.
    % --------------------------------------------------------------------------------------------------
    %% DEPENDENCIES
    % CSensorCamera, AssertNoHostedEffects, CNativeDetectorRendererFixture, MakeSyntheticBayerCamera.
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
            self.verifyError(@() CSensorCamera(objProvider, MakeSyntheticBayerCamera(), ...
                ones(128), 0.0002, uint64(1), 1), ...
                'CSensorCamera:Provider');
            self.verifyEqual(objProvider.ui32RenderCount, uint32(0));
        end

        function missingValueIsNamed(self)
            % A detector value without a default fails before the renderer is used. The error names it.
            for charName = ["dGainElectronsPerDN", "dFullWellElectrons", "dDetectorBitDepth", ...
                    "dOffsetElectrons", "dFNumber", "dPixelPitchMicrometers", "dExposureLimits_s"]
                objCamera = MakeSyntheticBayerCamera({charName, []});
                self.verifyError(@() BindCamera_(objCamera), 'CSensorCamera:MissingValue', charName);
                try
                    BindCamera_(objCamera);
                catch objError
                    self.verifySubstring(objError.message, charName);
                end
            end
        end

        function unsupportedValueFails(self)
            % The initial exposure is 0.2 ms and the image centre is (64.5, 64.5).
            cellCases = { ...
                MakeSyntheticBayerCamera({}, dPrincipal_px=[56.5, 64.5]), 'CSensorCamera:PrincipalPoint'; ...
                MakeSyntheticBayerCamera({}, dPrincipal_px=[64.5, 65]), 'CSensorCamera:PrincipalPoint'; ...
                MakeSyntheticBayerCamera({'dDetectorBitDepth', 7}), 'CSensorCamera:Digitization'; ...
                MakeSyntheticBayerCamera({'dOffsetElectrons', -5}), 'CSensorCamera:Digitization'; ...
                MakeSyntheticBayerCamera({'dExposureLimits_s', [0.0005, 5]}), 'CSensorCamera:Exposure'};
            for dIndex = 1:height(cellCases)
                self.verifyError(@() BindCamera_(cellCases{dIndex, 1}), cellCases{dIndex, 2});
            end
        end
    end
end

function BindCamera_(objCamera)
%% SIGNATURE
% BindCamera_(objCamera)
% --------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Construct a CSensorCamera with a 0.2 ms exposure on a renderer without the Spectra-RT bindings.
% --------------------------------------------------------------------------------------------------
%% INPUT
% objCamera   128x128 camera to check.
% --------------------------------------------------------------------------------------------------
%% OUTPUT
% None. The constructor always throws; the error ID tells which check failed.
% --------------------------------------------------------------------------------------------------
%% CHANGELOG
% 22-12-2026  Pietro Califano, Claude (Opus 5.6)  First version.
% --------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% CSensorCamera, CNativeDetectorRendererFixture.
% --------------------------------------------------------------------------------------------------

%% Function code
arguments (Input)
    objCamera (1,1) CCameraIntrinsics
end

CSensorCamera(CNativeDetectorRendererFixture(), objCamera, ones(128), 0.0002, uint64(1), 695700000);
end
