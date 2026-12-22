classdef testGravityAccelerationKernels < matlab.unittest.TestCase
    %% DESCRIPTION
    % Check point-mass and third-body accelerations, their position Jacobians, the far-field tidal
    % acceleration and the rejected singular geometries.
    % -------------------------------------------------------------------------------------------------------------
    %% CHANGELOG
    % 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Use reference values instead of copied formulas.
    % -------------------------------------------------------------------------------------------------------------
    %% DEPENDENCIES
    % ComputePointMassGravity, EvalJac_PointMassGravity, ComputeThirdBodyGravity, EvalJac_ThirdBodyGravity,
    % ComputeFiniteDiffJacobian.
    % -------------------------------------------------------------------------------------------------------------

    methods (Test)
        function testReferenceAccelerations(self)
            self.verifyEqual(ComputePointMassGravity([0.0; 0.0; 2.0], 8.0), [0.0; 0.0; -2.0], ...
                'AbsTol', 1e-15);

            % A body with GM = 36 at x = 3 attracts the main body with 4. It attracts the spacecraft
            % with 9 at x = 1 and with 2.25 at x = -1, so the relative values are 5 and -1.75.
            self.verifyEqual(ComputeThirdBodyGravity([1.0; 0.0; 0.0], [3.0; 0.0; 0.0], 36.0), ...
                [5.0; 0.0; 0.0], 'AbsTol', 1e-14);
            self.verifyEqual(ComputeThirdBodyGravity([-1.0; 0.0; 0.0], [3.0; 0.0; 0.0], 36.0), ...
                [-1.75; 0.0; 0.0], 'AbsTol', 1e-14);
        end

        function testJacobiansMatchFiniteDifferences(self)
            dPosition = [7200.0; -450.0; 220.0];
            dBodyGM = 398600.4418;
            dJacobian = EvalJac_PointMassGravity(dPosition, dBodyGM);
            dJacobianFD = ComputeFiniteDiffJacobian( ...
                @(dPos) ComputePointMassGravity(dPos, dBodyGM), dPosition, 0.05);
            self.verifyEqual(dJacobian, dJacobianFD, 'AbsTol', 1e-8 * norm(dJacobian));

            dPosition = [1.0; 0.2; -0.1];
            dBodyPosition = [10.0; -2.0; 1.0];
            dJacobian = EvalJac_ThirdBodyGravity(dPosition, dBodyPosition, 100.0);
            dJacobianFD = ComputeFiniteDiffJacobian( ...
                @(dPos) ComputeThirdBodyGravity(dPos, dBodyPosition, 100.0), dPosition, 1e-5);
            self.verifyEqual(dJacobian, dJacobianFD, 'AbsTol', 1e-8 * norm(dJacobian));
        end

        function testFarBodyKeepsTidalAcceleration(self)
            % Two kilometres from the main body, the direct difference of solar terms would lose the tide.
            dSpacecraftDistance = 2.0;
            dBodyDistance = 149597870.7;
            dBodyGM = 132712440041.9394;
            dExpectedAxial = dBodyGM * dSpacecraftDistance * (2.0 * dBodyDistance - dSpacecraftDistance) / ...
                (dBodyDistance^2 * (dBodyDistance - dSpacecraftDistance)^2);

            dAccel = ComputeThirdBodyGravity([dSpacecraftDistance; 0.0; 0.0], ...
                [dBodyDistance; 0.0; 0.0], dBodyGM);
            self.verifyEqual(dAccel, [dExpectedAxial; 0.0; 0.0], 'RelTol', 1.0e-13);
        end

        function testSingularGeometryIsRejected(self)
            self.verifyError(@() ComputePointMassGravity(zeros(3, 1), 1.0), ...
                'ComputePointMassGravity:ZeroDistance');
            self.verifyError(@() EvalJac_PointMassGravity(zeros(3, 1), 1.0), ...
                'EvalJac_PointMassGravity:ZeroDistance');
            self.verifyError(@() ComputeThirdBodyGravity([1; 0; 0], zeros(3, 1), 1.0), ...
                'ComputeThirdBodyGravity:ZeroMainBodyDistance');
            self.verifyError(@() ComputeThirdBodyGravity([1; 0; 0], [1; 0; 0], 1.0), ...
                'ComputeThirdBodyGravity:ZeroSpacecraftDistance');
            self.verifyError(@() EvalJac_ThirdBodyGravity([1; 0; 0], [1; 0; 0], 1.0), ...
                'EvalJac_ThirdBodyGravity:ZeroSpacecraftDistance');
            self.verifyError(@() EvalJac_ThirdBodyGravity([1; 0; 0], zeros(3, 1), 1.0), ...
                'EvalJac_ThirdBodyGravity:ZeroMainBodyDistance');
        end
    end
end
