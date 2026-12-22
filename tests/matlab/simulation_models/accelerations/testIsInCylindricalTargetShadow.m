classdef testIsInCylindricalTargetShadow < matlab.unittest.TestCase
    %% DESCRIPTION
    % Unit tests for the cylindrical target-shadow predicate used by SRP dynamics.
    % -------------------------------------------------------------------------------------------------------------
    %% CHANGELOG
    % 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Check both sides of the shadow edge for an
    %                                                 oblique Sun direction.
    % -------------------------------------------------------------------------------------------------------------
    %% DEPENDENCIES
    % IsInCylindricalTargetShadow.
    % -------------------------------------------------------------------------------------------------------------

    methods (Test)
        function testShadowEdgeForObliqueSun(self)
            % Place points 0.1 percent inside and outside the cylinder, behind and in front of the target.
            dSunDir_IN = [2.0; -1.0; 2.0] / 3.0;
            dNormalDir_IN = [1.0; 2.0; 0.0] / sqrt(5.0);
            dSunPos_IN = 1e3 * dSunDir_IN;
            dTargetRadius = 0.7;

            fcnShadow = @(dAlongSun, dRadii) IsInCylindricalTargetShadow( ...
                dAlongSun * dSunDir_IN + dRadii * dTargetRadius * dNormalDir_IN, ...
                dSunPos_IN, dTargetRadius);

            self.verifyTrue(fcnShadow(-5.0, 0.999));
            self.verifyFalse(fcnShadow(-5.0, 1.001));
            self.verifyFalse(fcnShadow(5.0, 0.5));
        end

        function testMissingTargetOrSunGivesNoShadow(self)
            self.verifyFalse(IsInCylindricalTargetShadow([-2.0; 0.0; 0.0], [10.0; 0.0; 0.0], 0.0));
            self.verifyFalse(IsInCylindricalTargetShadow([-2.0; 0.0; 0.0], zeros(3, 1), 1.0));
        end
    end
end
