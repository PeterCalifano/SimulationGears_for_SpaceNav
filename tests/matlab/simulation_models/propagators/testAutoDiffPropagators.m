classdef testAutoDiffPropagators < matlab.unittest.TestCase
    %% DESCRIPTION
    % Check that the automatic-differentiation propagators give the numerical results for double input.
    % testAutoDiffPropagatorsCasadi covers symbolic input.
    % -------------------------------------------------------------------------------------------------------------
    %% CHANGELOG
    % 28-07-2026  Pietro Califano, Codex     First numerical AutoDiff propagation regressions.
    % 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Compare the adaptive function with the numerical one,
    %                                                 which has its own accuracy tests.
    % -------------------------------------------------------------------------------------------------------------
    %% DEPENDENCIES
    % PropagateRK4StepAutoDiff, PropagateRK8StepAutoDiff, PropagateAdaptiveStepAutoDiff, PropagateRK4Step,
    % PropagateRK8Step, PropagateAdaptiveStep.
    % -------------------------------------------------------------------------------------------------------------

    methods (Test)
        function testStepsMatchNumericalSteps(self)
            strDynParams = struct('dDamping', 0.2, 'dForcing', 0.08);
            cellPairs = {@PropagateRK4StepAutoDiff, @PropagateRK4Step; ...
                         @PropagateRK8StepAutoDiff, @PropagateRK8Step};
            for ui32Scheme = uint32(1):uint32(2)
                for dStep = [0.17, -0.17]
                    cellInputs = {@PendulumRhs_, 0.35, [0.4; -0.15], dStep, strDynParams, struct()};
                    [dxExpected, dExpectedTime] = cellPairs{ui32Scheme, 2}(cellInputs{:});
                    [dxAdvanced, dTime] = cellPairs{ui32Scheme, 1}(cellInputs{:});
                    self.verifyEqual(dxAdvanced, dxExpected, 'AbsTol', 1e-15);
                    self.verifyEqual(dTime, dExpectedTime, 'AbsTol', 1e-15);
                end
            end
        end

        function testAdaptivePropagatorForwardsEverySetting(self)
            % The maximum step limits the first run. The attempt and minimum-step limits stop the others.
            cellInputs = {@PendulumRhs_, [0, 2], [0.4; -0.15], 0.4, ...
                struct('dDamping', 0.2, 'dForcing', 0.08), struct()};
            cellSettings = {'dRelativeTolerance', 1e-7, ...
                            'dAbsoluteTolerance', 1e-9, ...
                            'dMaximumStep', 0.15};
            [dxExpected, dExpectedGrid, strExpected] = PropagateAdaptiveStep(cellInputs{:}, cellSettings{:});
            [dxHistory, dTimeGrid, strStatistics] = PropagateAdaptiveStepAutoDiff(cellInputs{:}, cellSettings{:});
            self.verifyEqual({dxHistory, dTimeGrid, strStatistics}, {dxExpected, dExpectedGrid, strExpected});
            self.verifyEqual(strStatistics.dMaximumAcceptedStep, 0.15, 'AbsTol', 1e-15);
            self.verifyError(@() PropagateAdaptiveStepAutoDiff( ...
                cellInputs{:}, cellSettings{:}, 'ui32MaximumAttempts', uint32(3)), ...
                'PropagateAdaptiveStep:MaximumAttemptsExceeded');
            self.verifyError(@() PropagateAdaptiveStepAutoDiff( ...
                cellInputs{:}, 'dRelativeTolerance', 1e-14, 'dMinimumStep', 0.3), ...
                'PropagateAdaptiveStep:MinimumStepExceeded');
        end
    end
end

function dxRate = PendulumRhs_(dTime, dxState, strDynParams, ~)
% Return the rate of a damped pendulum with a periodic force.
arguments (Input)
    dTime        (1, 1) double
    dxState      (2, 1) double
    strDynParams (1, 1) struct
    ~
end

arguments (Output)
    dxRate (2, 1) double
end

dxRate = [dxState(2); -sin(dxState(1)) - strDynParams.dDamping * dxState(2) + ...
          strDynParams.dForcing * cos(0.7 * dTime)];
end
