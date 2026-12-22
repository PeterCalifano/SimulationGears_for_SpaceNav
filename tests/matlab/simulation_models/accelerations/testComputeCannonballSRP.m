classdef testComputeCannonballSRP < matlab.unittest.TestCase
    %% DESCRIPTION
    % Check the cannonball SRP acceleration and its position Jacobian for fixed and inverse-square
    % pressure, eclipse, and reuse of the cached Sun distance.
    % -------------------------------------------------------------------------------------------------------------
    %% CHANGELOG
    % 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Merge repeated force and Jacobian cases.
    % -------------------------------------------------------------------------------------------------------------
    %% DEPENDENCIES
    % ComputeCannonballSRP, EvalJac_CannonballSRP, ComputeFiniteDiffJacobian.
    % -------------------------------------------------------------------------------------------------------------

    methods (Test)
        function testForceFollowsSunLineWithoutDistanceScaling(self)
            % The coefficient already holds the current pressure, so distance changes only the direction.
            for dScale = [1.0, 10.0]
                [dAccSRP_IN, dDistSunToSC, bIsSRPActive] = ComputeCannonballSRP( ...
                    dScale * [3.0; 0.0; -4.0], 2.5e-7, false);

                self.verifyEqual(dAccSRP_IN, 2.5e-7 * [0.6; 0.0; -0.8], 'AbsTol', 1e-21);
                self.verifyEqual(dDistSunToSC, 5.0 * dScale, 'RelTol', 1e-15);
                self.verifyTrue(bIsSRPActive);
            end
        end

        function testEclipseRemovesForceAndJacobian(self)
            dPosSunToSC_IN = [2.0; -1.0; 4.0];
            [dAccSRP_IN, dDistSunToSC, bIsSRPActive] = ComputeCannonballSRP(dPosSunToSC_IN, 3.0, true);
            dJacSRP_IN = EvalJac_CannonballSRP( ...
                dPosSunToSC_IN, 3.0, true, true, dDistSunToSC, bIsSRPActive);

            self.verifyFalse(bIsSRPActive);
            self.verifyEqual(dAccSRP_IN, zeros(3, 1));
            self.verifyEqual(dJacSRP_IN, zeros(3, 3));
        end

        function testJacobianMatchesFiniteDifferences(self)
            % The coefficient is constant or follows the inverse-square pressure. Use the Jacobian without
            % a cache and with the distance and activity cached.
            dPosSunToSC_IN = [2.5; -3.0; 5.0];
            dCoeffSRP = 4.0;
            [~, dDistSunToSC, bIsSRPActive] = ComputeCannonballSRP(dPosSunToSC_IN, dCoeffSRP, false);

            for bInverseSquare = [false, true]
                fcnAccel = @(dPos) ComputeCannonballSRP(dPos, ...
                    dCoeffSRP * (norm(dPosSunToSC_IN) / norm(dPos))^(2 * double(bInverseSquare)), false);
                dJacFD = ComputeFiniteDiffJacobian(fcnAccel, dPosSunToSC_IN, 1e-5);
                cellJacobians = { ...
                    EvalJac_CannonballSRP(dPosSunToSC_IN, dCoeffSRP, false, bInverseSquare), ...
                    EvalJac_CannonballSRP(dPosSunToSC_IN, dCoeffSRP, false, bInverseSquare, ...
                                          dDistSunToSC), ...
                    EvalJac_CannonballSRP(dPosSunToSC_IN, dCoeffSRP, false, bInverseSquare, ...
                                          dDistSunToSC, bIsSRPActive)};
                for ui32Case = uint32(1):uint32(3)
                    self.verifyEqual(cellJacobians{ui32Case}, dJacFD, 'AbsTol', 1e-9);
                end
            end
        end

        function testZeroSunDistanceIsRejected(self)
            self.verifyError(@() ComputeCannonballSRP(zeros(3, 1), 1.0, false), ...
                'ComputeCannonballSRP:ZeroDistance');
            self.verifyError(@() EvalJac_CannonballSRP(zeros(3, 1), 1.0, false, false), ...
                'EvalJac_CannonballSRP:ZeroDistance');
        end
    end
end
