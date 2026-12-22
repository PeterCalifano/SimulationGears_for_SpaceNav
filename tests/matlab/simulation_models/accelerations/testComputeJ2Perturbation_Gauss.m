classdef testComputeJ2Perturbation_Gauss < matlab.unittest.TestCase
    %% DESCRIPTION
    % Check the J2 acceleration in the RSW frame against the numerical gradient of the J2 potential.
    % -------------------------------------------------------------------------------------------------------------
    %% CHANGELOG
    % 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Correct the expected ratio of the radius scaling test.
    % 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Replace size, trend and bound checks by the
    %                                                 gradient of the potential.
    % -------------------------------------------------------------------------------------------------------------
    %% DEPENDENCIES
    % ComputeJ2Perturbation_Gauss, ComputeFiniteDiffJacobian.
    % -------------------------------------------------------------------------------------------------------------

    methods (Test)
        function testMatchesPotentialGradient(self)
            % Cover an eccentric, an equatorial, a polar and a retrograde orbit.
            dGravParam = 398600.4418;  % [km^3/s^2]
            dBodyRadius = 6378.137;    % [km]
            dJ2coeff = 1.08263e-3;
            dOrbits = [7600, 0.1, 40, 60, 25; ...
                       7000, 0.0, 0, 30, 45; ...
                       7000, 0.02, 90, 30, 100; ...
                       26000, 0.7, 116, 270, 200];  % [km, -, deg, deg, deg]

            for ui32Orbit = uint32(1):uint32(size(dOrbits, 1))
                dSma = dOrbits(ui32Orbit, 1);
                dEcc = dOrbits(ui32Orbit, 2);
                dAngles = deg2rad(dOrbits(ui32Orbit, 3:5));
                dAccJ2_RSW = ComputeJ2Perturbation_Gauss(dSma, dEcc, dAngles(1), dAngles(2), ...
                    dAngles(3), dBodyRadius, dGravParam, dJ2coeff);

                % Take the ascending node along X; the zonal field does not depend on it.
                dArgLat = dAngles(2) + dAngles(3);
                dRadius = dSma * (1.0 - dEcc^2) / (1.0 + dEcc * cos(dAngles(3)));
                dDCM_INfromNode = [1, 0, 0; ...
                                   0, cos(dAngles(1)), -sin(dAngles(1)); ...
                                   0, sin(dAngles(1)), cos(dAngles(1))];
                dDCM_INfromRSW = dDCM_INfromNode * [cos(dArgLat), -sin(dArgLat), 0; ...
                                                   sin(dArgLat), cos(dArgLat), 0; ...
                                                   0, 0, 1];
                dPos_IN = dRadius * dDCM_INfromRSW(:, 1);

                % Differentiate U = -mu J2 R^2 (3 z^2/r^2 - 1) / (2 r^3).
                fcnPotential = @(dPos) -0.5 * dGravParam * dJ2coeff * dBodyRadius^2 / norm(dPos)^3 * ...
                    (3.0 * (dPos(3) / norm(dPos))^2 - 1.0);
                dGradient_IN = ComputeFiniteDiffJacobian(fcnPotential, dPos_IN, 1e-5 * dRadius).';
                self.verifyEqual(dAccJ2_RSW, dDCM_INfromRSW.' * dGradient_IN, ...
                    'AbsTol', 1e-7 * norm(dGradient_IN), sprintf('Orbit %u differs.', ui32Orbit));
            end
        end
    end
end
