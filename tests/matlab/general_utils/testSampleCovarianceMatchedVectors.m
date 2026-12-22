function tests = testSampleCovarianceMatchedVectors
%% SIGNATURE
% tests = testSampleCovarianceMatchedVectors
% -------------------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Verify deterministic caller-stream covariance sampling for Gaussian and covariance-matched uniform solid-ellipsoid
% distributions.
% -------------------------------------------------------------------------------------------------------------
%% INPUT
% None.
% -------------------------------------------------------------------------------------------------------------
%% OUTPUT
% tests    MATLAB unit-test suite.
% -------------------------------------------------------------------------------------------------------------
%% CHANGELOG
% 23-08-2026  Pietro Califano, Codex     First implementation.
% 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Check the statistics of both distributions; merge the
%                                                 rejection cases.
% -------------------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% EnumCovarianceSamplingDistribution, SampleCovarianceMatchedVectors.
% -------------------------------------------------------------------------------------------------------------

tests = functiontests(localfunctions);
end

function testSamplesHaveTheirDistribution(testCase)
% Both distributions reproduce the covariance. In units of sigma, the squared radius of a uniform solid
% ellipsoid ends at 5. The Gaussian one is chi-squared with 3 degrees of freedom: 17.18 % lie above 5.
dCovariance = [0.16, 0.04, -0.08; 0.04, 0.05, 0.04; -0.08, 0.04, 0.38];
strGlobalRngBefore = rng;
cellCases = {EnumCovarianceSamplingDistribution.GAUSSIAN, 0.1718; ...
             EnumCovarianceSamplingDistribution.UNIFORM_SOLID_ELLIPSOID, 0};

for ui32Case = uint32(1):uint32(2)
    objRandomStream = RandStream('mt19937ar', 'Seed', 13579);
    dSamples = SampleCovarianceMatchedVectors(objRandomStream, dCovariance, uint32(20000), cellCases{ui32Case, 1});

    dSquaredRadii = sum(dSamples .* (dCovariance \ dSamples), 1);
    verifyLessThan(testCase, norm(mean(dSamples, 2)), 0.02);
    verifyLessThan(testCase, norm(cov(dSamples') - dCovariance, 'fro'), 0.05 * norm(dCovariance, 'fro'));
    verifyEqual(testCase, mean(dSquaredRadii > 5 * (1 + 1e-12)), cellCases{ui32Case, 2}, 'AbsTol', 0.01);
end
verifyEqual(testCase, rng, strGlobalRngBefore);
end

function testZeroVarianceAxisStaysZero(testCase)
% A singular covariance is valid. Its axis without variance gets no error.
for enumDistribution = [EnumCovarianceSamplingDistribution.GAUSSIAN, ...
                        EnumCovarianceSamplingDistribution.UNIFORM_SOLID_ELLIPSOID]
    dSamples = SampleCovarianceMatchedVectors(RandStream('mt19937ar', 'Seed', 8642), diag([1, 0, 0.25]), ...
        uint32(50), enumDistribution);
    verifyEqual(testCase, dSamples(2, :), zeros(1, 50));
    verifyGreaterThan(testCase, std(dSamples([1, 3], :), 0, 2), [0.5; 0.25]);
end
end

function testZeroSamplesValidateWithoutAdvancingStream(testCase)
objRandomStream = RandStream('mt19937ar', 'Seed', 8642);
objReferenceStream = RandStream('mt19937ar', 'Seed', 8642);
dSingularCovariance = diag([1.0, 0.0, 0.25]);

dSamples = SampleCovarianceMatchedVectors(objRandomStream, dSingularCovariance, uint32(0), ...
    EnumCovarianceSamplingDistribution.GAUSSIAN);

verifySize(testCase, dSamples, [3, 0]);
verifyEqual(testCase, rand(objRandomStream, 1, 4), ...
                      rand(objReferenceStream, 1, 4));
end

function testEnumKeepsConfigurationToken(testCase)
enumDistribution = EnumCovarianceSamplingDistribution.FromConfigValue('uniform_ellipsoid');

verifyEqual(testCase, enumDistribution, ...
    EnumCovarianceSamplingDistribution.UNIFORM_SOLID_ELLIPSOID);
verifyEqual(testCase, enumDistribution.ToConfigValue(), ...
    'uniform_ellipsoid');
verifyEqual(testCase, ...
    EnumCovarianceSamplingDistribution.FromConfigValue('uniform_solid_ellipsoid'), ...
    enumDistribution);
end

function testRejectsMalformedCovariance(testCase)
% The checks scale with the covariance, so entries of 1e-16 are judged like entries of one.
objRandomStream = RandStream('mt19937ar', 'Seed', 1234);
for dScale = [1, 1e-16]
    verifyError(testCase, @() SampleCovarianceMatchedVectors(objRandomStream, ...
        dScale * [1, 0.5; 0, 1], uint32(0), EnumCovarianceSamplingDistribution.GAUSSIAN), ...
        'SampleCovarianceMatchedVectors:NonSymmetricCovariance');
    verifyError(testCase, @() SampleCovarianceMatchedVectors(objRandomStream, ...
        dScale * diag([1, -0.01]), uint32(0), EnumCovarianceSamplingDistribution.GAUSSIAN), ...
        'SampleCovarianceMatchedVectors:NonPositiveSemidefiniteCovariance');
end
end
