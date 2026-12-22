classdef testRHS_CR3BP < matlab.unittest.TestCase
    %% DESCRIPTION
    % Check the circular restricted three-body problem: libration points, the two-body limit in the
    % rotating frame, the Jacobi constant, Jacobians, the planar model and the state transition matrix.
    % -------------------------------------------------------------------------------------------------------------
    %% CHANGELOG
    % 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Add reference libration points and the two-body limit;
    %                                                 merge the Jacobian, planar and transition matrix files.
    % -------------------------------------------------------------------------------------------------------------
    %% DEPENDENCIES
    % RHS_CR3BP, RHS_CR3BP_planar, RHS_CR3BPwSTM, EvalJac_CR3BP, EvalJac_CR3BP_planar,
    % ComputeFiniteDiffJacobian.
    % -------------------------------------------------------------------------------------------------------------

    properties (Constant)
        dMuEarthMoon = 0.01215058560962404;
    end

    methods (Test)
        function testLibrationPointsAreEquilibria(self)
            % Published Earth-Moon points: L1, L2 and L3 on the X axis, and the triangular point L4.
            dMu = self.dMuEarthMoon;
            dPoints = [0.83691513, 1.15568217, -1.00506265, 0.5 - dMu; ...
                       0.0, 0.0, 0.0, sqrt(3.0) / 2.0];
            for dPoint = dPoints
                dRate = RHS_CR3BP([dPoint; zeros(4, 1)], dMu);
                self.verifyEqual(dRate, zeros(6, 1), 'AbsTol', 1e-7);
            end
        end

        function testSmallSecondBodyGivesKeplerOrbit(self)
            % Without the second mass, an inclined circular orbit is known in the rotating frame.
            % The Jacobi constant cannot reveal a wrong Coriolis sign; this case can.
            dRadius = 0.5;
            dRate = dRadius^(-1.5);
            dInclination = deg2rad(35);
            fcnPosition = @(dTime) [cos(dTime), sin(dTime), 0; -sin(dTime), cos(dTime), 0; 0, 0, 1] * ...
                dRadius * [cos(dRate * dTime); cos(dInclination) * sin(dRate * dTime); ...
                           sin(dInclination) * sin(dRate * dTime)];
            dInitialVel = dRadius * [0; dRate * cos(dInclination) - 1; dRate * sin(dInclination)];
            dxFinal = Propagate_(@(~, dxState) RHS_CR3BP(dxState, 1e-14), ...
                                 [fcnPosition(0); dInitialVel], 3.0);
            self.verifyEqual(dxFinal(1:3), fcnPosition(3.0), 'AbsTol', 1e-10);
        end

        function testJacobiConstantIsConserved(self)
            % Follow a spatial trajectory that passes both primaries.
            dMu = self.dMuEarthMoon;
            dxInitial = [0.8; 0.1; 0.05; 0.01; -0.02; 0.005];
            dxFinal = Propagate_(@(~, dxState) RHS_CR3BP(dxState, dMu), dxInitial, 3.0);
            fcnJacobi = @(dxState) dxState(1)^2 + dxState(2)^2 - sum(dxState(4:6).^2) + ...
                2 * (1 - dMu) / norm(dxState(1:3) - [-dMu; 0; 0]) + ...
                2 * dMu / norm(dxState(1:3) - [1 - dMu; 0; 0]);
            self.verifyGreaterThan(norm(dxFinal(1:3) - dxInitial(1:3)), 0.1);
            self.verifyEqual(fcnJacobi(dxFinal), fcnJacobi(dxInitial), 'RelTol', 1e-10);
        end

        function testJacobianMatchesFiniteDifferences(self)
            dxStates = [0.8, 0.3; 0.15, -0.7; 0.05, 0.4; 0.01, 0.2; -0.02, 0.1; 0.005, -0.3];
            for dMu = [self.dMuEarthMoon, 0.3]
                for dxState = dxStates
                    dJacobianFD = ComputeFiniteDiffJacobian(@(dxTmp) RHS_CR3BP(dxTmp, dMu), dxState, 2e-6);
                    self.verifyEqual(EvalJac_CR3BP(dxState, dMu), dJacobianFD, 'AbsTol', 1e-7);
                end
            end
        end

        function testPlanarModelMatchesSpatialModel(self)
            ui32Planar = uint32([1, 2, 4, 5]);
            for dMu = [self.dMuEarthMoon, 0.3]
                dxPlanar = [0.8; 0.15; 0.01; -0.02];
                dxSpatial = zeros(6, 1);
                dxSpatial(ui32Planar) = dxPlanar;
                dRate = RHS_CR3BP(dxSpatial, dMu);
                dJacobian = EvalJac_CR3BP(dxSpatial, dMu);
                self.verifyEqual(RHS_CR3BP_planar(dxPlanar, dMu), dRate(ui32Planar), 'AbsTol', 1e-14);
                self.verifyEqual(EvalJac_CR3BP_planar(dxPlanar, dMu), dJacobian(ui32Planar, ui32Planar), ...
                    'AbsTol', 1e-13);
            end
        end

        function testTransitionMatrixMatchesPropagatedState(self)
            dMu = self.dMuEarthMoon;
            dxInitial = [0.8; 0.1; 0.05; 0.01; -0.02; 0.005];
            dFinal = Propagate_(@(dTime, dSTMstate) RHS_CR3BPwSTM(dTime, dSTMstate, dMu), ...
                                [dxInitial; reshape(eye(6), 36, 1)], 1.0);

            fcnFinalState = @(dxTmp) Propagate_(@(~, dxState) RHS_CR3BP(dxState, dMu), dxTmp, 1.0);
            dTransitionFD = ComputeFiniteDiffJacobian(fcnFinalState, dxInitial, 1e-6);
            self.verifyEqual(dFinal(1:6), fcnFinalState(dxInitial), 'AbsTol', 1e-10);
            self.verifyEqual(reshape(dFinal(7:42), 6, 6), dTransitionFD, ...
                'AbsTol', 1e-6 * norm(dTransitionFD));
        end
    end
end

function dFinal = Propagate_(fcnRate, dInitial, dDuration)
% Propagate from time zero and return the last state.
arguments (Input)
    fcnRate   (1, 1) function_handle
    dInitial  (:, 1) double
    dDuration (1, 1) double
end

arguments (Output)
    dFinal (:, 1) double
end

[~, dHistory] = ode113(fcnRate, [0, dDuration], dInitial, odeset('RelTol', 1e-13, 'AbsTol', 1e-14));
dFinal = dHistory(end, :).';
end
