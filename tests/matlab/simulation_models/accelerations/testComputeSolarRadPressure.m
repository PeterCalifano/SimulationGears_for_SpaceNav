function objTests = testComputeSolarRadPressure()
%% SIGNATURE
% objTests = testComputeSolarRadPressure()
% -------------------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Verify the inverse-square solar pressure and the equivalence of metre and kilometre units.
% Use synthetic pressures rather than scenario configuration values.
% -------------------------------------------------------------------------------------------------------------
%% INPUT
% None. Add SimulationGears sources through SetupSimGears before running the suite.
% -------------------------------------------------------------------------------------------------------------
%% OUTPUT
% objTests   MATLAB unit tests for the shared solar-pressure contract.
% -------------------------------------------------------------------------------------------------------------
%% CHANGELOG
% 28-09-2026    Codex    Validate configured solar pressure independently of scenario profiles.
% 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Remove scaling, default-value and validator checks.
% -------------------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% ComputeSolarRadPressure
% -------------------------------------------------------------------------------------------------------------

% Let functiontests inspect the test functions without argument-validation blocks.
objTests = functiontests(localfunctions);
end

function TestInverseSquareFromOneAU_(objTest)
% The reference pressure applies at one astronomical unit (IAU 2012: 149597870700 m).
[dPressure, dReference] = ComputeSolarRadPressure(1 / 1.495978707e11, false, 7.3e-6);
objTest.verifyEqual([dPressure, dReference], [7.3e-6, 7.3e-6], 'RelTol', 1e-14);

dFartherPressure = ComputeSolarRadPressure(1 / (2 * 1.495978707e11), false, 7.3e-6);
objTest.verifyEqual(dFartherPressure, 1.825e-6, 'RelTol', 1e-14);
end

function TestMetreKilometreEquivalence_(objTest)
% One pascal is 1000 kg/(km s^2). Compare a supplied and an omitted reference pressure.
dInvDistance = 1 / (1.91 * 1.495978707e11);
[dPressureSI, dReferenceSI] = ComputeSolarRadPressure(dInvDistance, false, 3.2e-6);
[dPressureKm, dReferenceKm] = ComputeSolarRadPressure(1e3 * dInvDistance, true, 3.2e-3);
objTest.verifyEqual([dPressureKm, dReferenceKm] / 1e3, [dPressureSI, dReferenceSI], 'RelTol', 1e-14);

[dPressureSI, dReferenceSI] = ComputeSolarRadPressure(dInvDistance, false);
[dPressureKm, dReferenceKm] = ComputeSolarRadPressure(1e3 * dInvDistance, true);
objTest.verifyEqual([dPressureKm, dReferenceKm] / 1e3, [dPressureSI, dReferenceSI], 'RelTol', 1e-14);
end
