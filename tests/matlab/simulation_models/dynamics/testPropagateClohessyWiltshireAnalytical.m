classdef testPropagateClohessyWiltshireAnalytical < matlab.unittest.TestCase
    %% DESCRIPTION
    % Check the analytical Clohessy-Wiltshire solution against its differential equations and against the
    % known drift of a radial offset.
    % -------------------------------------------------------------------------------------------------------------
    %% CHANGELOG
    % 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Use a unit-scale rate so that the residual check covers
    %                                                 every matrix entry; remove cases it includes.
    % -------------------------------------------------------------------------------------------------------------
    %% DEPENDENCIES
    % PropagateClohessyWiltshireAnalytical, ComputeFiniteDiffJacobian.
    % -------------------------------------------------------------------------------------------------------------

    methods (Test)
        function testSolutionSatisfiesHillEquations(self)
            % X is radial, Y along-track and Z cross-track. All six columns are checked at once.
            dRate = 0.7;
            dHillMatrix = [zeros(3), eye(3); ...
                           diag([3 * dRate^2, 0, -dRate^2]), [0, 2 * dRate, 0; -2 * dRate, 0, 0; 0, 0, 0]];
            fcnTransition = @(dTime) Transition_(dTime, dRate);
            self.verifyEqual(fcnTransition(0), eye(6), 'AbsTol', 1e-15);
            for dTime = [0.4, 3.0, 11.0]
                dDerivative = ComputeFiniteDiffJacobian( ...
                    @(dTimeTmp) reshape(fcnTransition(dTimeTmp), 36, 1), dTime, 1e-5);
                self.verifyEqual(reshape(dDerivative, 6, 6), dHillMatrix * fcnTransition(dTime), 'AbsTol', 1e-8);
            end
        end

        function testRadialOffsetDriftsAlongTrack(self)
            % A radial offset without relative velocity drifts by -12 pi times the offset in one orbit.
            dRate = 1.1e-3;  % [rad/s]
            dInitial = [2.0; 0.5; 0.1; 0.0; 0.0; 0.0];
            dFinal = PropagateClohessyWiltshireAnalytical(2 * pi / dRate, dRate, dInitial);
            self.verifyEqual(dFinal, dInitial + [0; -24 * pi; 0; 0; 0; 0], 'AbsTol', 1e-10);
        end
    end
end

function dTransition = Transition_(dTime, dRate)
% Return the matrix output of the analytical solution.
arguments (Input)
    dTime (1, 1) double
    dRate (1, 1) double
end

arguments (Output)
    dTransition (6, 6) double
end

[~, dTransition] = PropagateClohessyWiltshireAnalytical(dTime, dRate, zeros(6, 1));
end
