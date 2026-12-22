classdef testRHS_2BPwSTM < matlab.unittest.TestCase
    %% DESCRIPTION
    % Check that the two-body state transition matrix is the derivative of the propagated state.
    % -------------------------------------------------------------------------------------------------------------
    %% CHANGELOG
    % 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Replace block, energy and determinant checks by the
    %                                                 derivative of the propagated state.
    % -------------------------------------------------------------------------------------------------------------
    %% DEPENDENCIES
    % RHS_2BPwSTM, RHS_2BP, ComputeFiniteDiffJacobian.
    % -------------------------------------------------------------------------------------------------------------

    methods (Test)
        function testTransitionMatrixMatchesPropagatedState(self)
            % Propagate for about half a revolution, together with perturbed initial states.
            dGravParam = 398600.4418;  % [km^3/s^2]
            dxInitial = [7500; 200; -100; -0.1; 7.4; 0.05];
            objOptions = odeset('RelTol', 1e-12, 'AbsTol', 1e-12);
            [~, dHistory] = ode113(@(dTime, dSTMstate) RHS_2BPwSTM(dTime, dSTMstate, dGravParam), ...
                [0, 3000], [dxInitial; reshape(eye(6), 36, 1)], objOptions);
            dTransition = reshape(dHistory(end, 7:42), 6, 6);

            % Scale the velocity steps so that both state halves move by similar distances.
            dScale = [ones(3, 1); 1e-3 * ones(3, 1)];
            fcnFinalState = @(dOffset) PropagateTwoBody_(dxInitial + dScale .* dOffset, 3000, dGravParam);
            dTransitionFD = ComputeFiniteDiffJacobian(fcnFinalState, zeros(6, 1), 0.1) ./ dScale.';
            self.verifyEqual(dHistory(end, 1:6).', fcnFinalState(zeros(6, 1)), 'RelTol', 1e-9);
            self.verifyEqual(dTransition ./ dScale .* dScale.', dTransitionFD ./ dScale .* dScale.', ...
                'AbsTol', 1e-5);
        end
    end
end

function dxFinal = PropagateTwoBody_(dxInitial, dDuration, dGravParam)
% Propagate the state with the right-hand side that has no transition matrix.
arguments (Input)
    dxInitial  (6, 1) double
    dDuration  (1, 1) double
    dGravParam (1, 1) double
end

arguments (Output)
    dxFinal (6, 1) double
end

[~, dxHistory] = ode113(@(dTime, dxState) RHS_2BP(dTime, dxState, struct('dGravParam', dGravParam)), ...
    [0, dDuration], dxInitial, odeset('RelTol', 1e-12, 'AbsTol', 1e-12));
dxFinal = dxHistory(end, :).';
end
