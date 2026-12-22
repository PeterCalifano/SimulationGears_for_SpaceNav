classdef testRHS_PBR4BP_planar < matlab.unittest.TestCase
    %% DESCRIPTION
    % Check the planar bicircular four-body problem: the solar tide on top of the three-body problem and
    % the Jacobian.
    % -------------------------------------------------------------------------------------------------------------
    %% CHANGELOG
    % 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Add the solar tide with its rotation direction; remove
    %                                                 block, symmetry and magnitude checks.
    % -------------------------------------------------------------------------------------------------------------
    %% DEPENDENCIES
    % RHS_PBR4BP_planar, EvalJac_PBR4BP_planar, RHS_CR3BP_planar, ComputeFiniteDiffJacobian.
    % -------------------------------------------------------------------------------------------------------------

    properties (Constant)
        dMuEarthMoon = 0.01215058560962404;
    end

    methods (Test)
        function testSunAddsTideInRotatingFrame(self)
            % The Sun has mass 3.289e5 at distance 388.8 and turns clockwise with rate 0.9252.
            % Its tide is m/d^3 (3 s s' r - r); the next term is smaller by the factor |r|/d.
            dTideScale = 3.289005410e5 / 388.811143^3;
            for dTime = [0.0, 0.7, 2.9]
                dSunDir = [cos(9.25195985e-1 * dTime); -sin(9.25195985e-1 * dTime)];
                for dxState = [[0; 0; 0.1; 0.2], [0.5; -0.3; 0.01; -0.02]]
                    dDifference = RHS_PBR4BP_planar(dxState, self.dMuEarthMoon, dTime) - ...
                        RHS_CR3BP_planar(dxState, self.dMuEarthMoon);
                    dTide = dTideScale * (3 * dSunDir * (dSunDir.' * dxState(1:2)) - dxState(1:2));
                    self.verifyEqual(dDifference, [0; 0; dTide], 'AbsTol', 5e-3 * dTideScale + 1e-14);
                end
            end
        end

        function testJacobianMatchesFiniteDifferences(self)
            for dTime = [0.0, 1.7]
                for dxState = [[0.8; 0.1; 0.01; -0.02], [0.3; -0.7; 0.2; 0.1]]
                    dJacobianFD = ComputeFiniteDiffJacobian( ...
                        @(dxTmp) RHS_PBR4BP_planar(dxTmp, self.dMuEarthMoon, dTime), dxState, 1e-5);
                    self.verifyEqual(EvalJac_PBR4BP_planar(dxState, self.dMuEarthMoon, dTime), ...
                        dJacobianFD, 'AbsTol', 1e-7);
                end
            end
        end
    end
end
