classdef testNumericalPropagators < matlab.unittest.TestCase
    %% DESCRIPTION
    % Check the fixed-step and adaptive propagators against exact solutions: order, time grid, evaluation
    % count, error control, both directions, invalid input, the CGeneralPropagator interface and compiled code.
    % -------------------------------------------------------------------------------------------------------------
    %% CHANGELOG
    % 27-07-2026  Pietro Califano, Codex     First behavioral regression suite.
    % 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Use one system with an exact solution, count the real
    %                                                 evaluations, and compile every propagator.
    % -------------------------------------------------------------------------------------------------------------
    %% DEPENDENCIES
    % PropagateFixedStep, PropagateAdaptiveStep, PropagateRK2HeunStep, PropagateRK4Step, PropagateRK8Step,
    % CGeneralPropagator, CodegenPropagatorProbe, MATLAB Coder.
    % -------------------------------------------------------------------------------------------------------------

    properties (TestParameter)
        strScheme = struct( ...
            'RK2Heun', struct('enumScheme', EnumFixedStepScheme.RK2Heun, 'dOrder', 2, 'dStep', 0.05), ...
            'RK4', struct('enumScheme', EnumFixedStepScheme.RK4, 'dOrder', 4, 'dStep', 0.1), ...
            'RK8', struct('enumScheme', EnumFixedStepScheme.RK8, 'dOrder', 8, 'dStep', 0.5))
        charSolver = {'ode45', 'ode78', 'ode113', 'RK4', 'RK8'}
    end

    methods (Test)
        function testConvergenceOrder(self, strScheme)
            % Halving the step must reduce the error by two to the power of the order.
            dError = zeros(4, 2);
            for ui32Level = uint32(1):uint32(2)
                dxHistory = PropagateFixedStep(@ExactRhs_, [0, 1], ExactState_(0), ...
                    strScheme.dStep / double(ui32Level), BuildRates_(), struct('bNegate', false), ...
                    strScheme.enumScheme);
                dError(:, ui32Level) = dxHistory(end, :).' - ExactState_(1);
            end
            self.verifyGreaterThan(log2(abs(dError(:, 1) ./ dError(:, 2))), strScheme.dOrder - 0.6);
        end

        function testGridAndEvaluationCount(self, strScheme)
            % The last step is shorter. Count the calls to compare them with the reported number. The truncation
            % error of these coarse steps scales with the step to the power of the order.
            for dTimeSpan = [[0; 1], [1; 0]]
                strParams = BuildRates_();
                strParams.mapCounter = containers.Map('calls', 0);
                [dxHistory, dTimeGrid, strStatistics] = PropagateFixedStep(@ExactRhs_, dTimeSpan.', ...
                    ExactState_(dTimeSpan(1)), 0.3, strParams, struct('bNegate', false), strScheme.enumScheme);
                dExpectedGrid = dTimeSpan(1) + (dTimeSpan(2) - dTimeSpan(1)) * [0; 0.3; 0.6; 0.9; 1.0];
                self.verifyEqual(dTimeGrid, dExpectedGrid, 'AbsTol', 1e-15);
                self.verifyEqual(dxHistory, ExactState_(dTimeGrid.').', 'AbsTol', 3 * 0.3^strScheme.dOrder);
                self.verifyEqual(double(strStatistics.ui32FunctionEvaluations), strParams.mapCounter('calls'));
                self.verifyEqual( ...
                    [strStatistics.dMinimumAcceptedStep, strStatistics.dMaximumAcceptedStep], [0.1, 0.3], ...
                    'AbsTol', 1e-15);
            end
        end

        function testAdaptiveErrorControl(self)
            % The first step is too large and must be rejected. The error must follow the tolerance.
            for dTimeSpan = [[0; 2], [2; 0]]
                dMaxError = zeros(1, 2);
                for ui32Level = uint32(1):uint32(2)
                    dTolerance = 10^(-4 * double(ui32Level) - 1);
                    strParams = BuildRates_();
                    strParams.mapCounter = containers.Map('calls', 0);
                    [dxHistory, dTimeGrid, strStatistics] = PropagateAdaptiveStep(@ExactRhs_, dTimeSpan.', ...
                        ExactState_(dTimeSpan(1)), 2.0, strParams, struct('bNegate', false), ...
                        'dRelativeTolerance', dTolerance, ...
                        'dAbsoluteTolerance', dTolerance);
                    dMaxError(ui32Level) = max(abs(dxHistory - ExactState_(dTimeGrid.').'), [], 'all');
                    self.verifyLessThan(dMaxError(ui32Level), 30 * dTolerance);
                    self.verifyEqual(dTimeGrid([1, end]), dTimeSpan);
                    self.verifyGreaterThan(sign(dTimeSpan(2) - dTimeSpan(1)) * diff(dTimeGrid), 0);
                    self.verifyGreaterThan(strStatistics.ui32RejectedSteps, 0);
                    self.verifyEqual(double(strStatistics.ui32AcceptedSteps), numel(dTimeGrid) - 1);
                    self.verifyEqual( ...
                        [strStatistics.dMinimumAcceptedStep, strStatistics.dMaximumAcceptedStep], ...
                        [min(abs(diff(dTimeGrid))), max(abs(diff(dTimeGrid)))], 'AbsTol', 1e-14);
                    self.verifyEqual(double(strStatistics.ui32FunctionEvaluations), strParams.mapCounter('calls'));
                end
                self.verifyLessThan(dMaxError(2), 1e-2 * dMaxError(1));
            end
        end

        function testZeroDurationSkipsDynamics(self)
            % The rate function would raise an error if it were called.
            fcnRate = @(varargin) error('testNumericalPropagators:UnexpectedCall', 'No call is expected.');
            for enumScheme = enumeration('EnumFixedStepScheme').'
                [dxHistory, dTimeGrid, strStatistics] = PropagateFixedStep( ...
                    fcnRate, [5, 5], [1; 2], 0.2, struct(), struct(), enumScheme);
                self.verifyEqual([dTimeGrid, dxHistory], [5, 1, 2]);
                self.verifyEqual(strStatistics.ui32FunctionEvaluations, uint32(0));
            end
            [dxHistory, dTimeGrid, strStatistics] = PropagateAdaptiveStep( ...
                fcnRate, [5, 5], [1; 2], 0.2, struct(), struct());
            self.verifyEqual([dTimeGrid, dxHistory], [5, 1, 2]);
            self.verifyEqual(strStatistics.ui32FunctionEvaluations, uint32(0));
        end

        function testInvalidInputIsRejected(self)
            fcnGrowth = @(~, dxState, ~, ~) dxState;
            fcnShort = @(~, dxState, ~, ~) dxState(1);
            fcnAdaptive = @(fcnRate, varargin) PropagateAdaptiveStep( ...
                fcnRate, [0, 2], [1; 2], 2.0, struct(), struct(), varargin{:});
            cellCases = { ...
                'PropagateFixedStep:EmptyInitialState', @() PropagateFixedStep( ...
                    fcnGrowth, [0, 1], zeros(0, 1), 0.1, struct(), struct(), EnumFixedStepScheme.RK4); ...
                'PropagateRK2HeunStep:InvalidDerivative', @() PropagateRK2HeunStep( ...
                    fcnShort, 0, [1; 2], 0.1, struct(), struct()); ...
                'PropagateRK4Step:InvalidDerivative', @() PropagateRK4Step( ...
                    fcnShort, 0, [1; 2], 0.1, struct(), struct()); ...
                'PropagateRK8Step:InvalidDerivative', @() PropagateRK8Step( ...
                    fcnShort, 0, [1; 2], 0.1, struct(), struct()); ...
                'PropagateAdaptiveStep:InvalidDerivative', @() fcnAdaptive(fcnShort); ...
                'PropagateAdaptiveStep:InvalidStepBounds', @() fcnAdaptive( ...
                    fcnGrowth, 'dMinimumStep', 0.2, 'dMaximumStep', 0.1); ...
                'PropagateAdaptiveStep:MinimumStepExceeded', @() fcnAdaptive( ...
                    fcnGrowth, 'dMinimumStep', 0.5, 'dRelativeTolerance', 1e-14); ...
                'PropagateAdaptiveStep:MaximumAttemptsExceeded', @() fcnAdaptive( ...
                    fcnGrowth, 'dMaximumStep', 0.1, 'ui32MaximumAttempts', uint32(5))};
            for ui32Case = uint32(1):uint32(size(cellCases, 1))
                self.verifyError(cellCases{ui32Case, 2}, cellCases{ui32Case, 1});
            end
        end

        function testGeneralPropagatorSolvers(self, charSolver)
            % Extra arguments follow the state, and the output uses the requested times.
            dRequestedGrid = [0, 0.13, 0.31, 0.7, 1.15, 2.0];
            [dxHistory, dTimeGrid] = CGeneralPropagator.propagateState(@ExactRhs_, dRequestedGrid, ...
                ExactState_(0), BuildRates_(), struct('bNegate', false), ...
                'dTimestep', 0.01, ...
                'objOdeOpts', odeset('RelTol', 1e-12, 'AbsTol', 1e-13), ...
                'enumOdeFunctioName', charSolver);
            self.verifyEqual(dTimeGrid, dRequestedGrid.');
            self.verifyEqual(dxHistory, ExactState_(dRequestedGrid).', 'AbsTol', 1e-8);
        end

        function testGeneralPropagatorTwoPointGrid(self)
            % With two times a fixed-step solver returns its own grid. A zero step means one step.
            cellGrids = {[0; 0.3; 0.6; 0.9; 1.0], [0; 1]};
            dTimesteps = [0.3, 0.0];
            for ui32Case = uint32(1):uint32(2)
                [~, dTimeGrid] = CGeneralPropagator.propagateState(@ExactRhs_, [0, 1], ExactState_(0), ...
                    BuildRates_(), struct('bNegate', false), ...
                    'dTimestep', dTimesteps(ui32Case), ...
                    'enumOdeFunctioName', "RK4");
                self.verifyEqual(dTimeGrid, cellGrids{ui32Case}, 'AbsTol', 1e-15);
            end
            self.verifyError(@() CGeneralPropagator.propagateState(@(~, dxState) dxState, 0, 1), ...
                'CGeneralPropagator:InvalidTimegrid');
            self.verifyError(@() CGeneralPropagator.propagateState( ...
                @(~, dxState) dxState, [0, 1], 1, 'dTimestep', -0.1), 'CGeneralPropagator:InvalidTimestep');
        end

        function testCompiledPropagatorsMatchMatlab(self)
            self.assumeTrue(license('test', 'MATLAB_Coder') == 1, 'MATLAB Coder is not available.');
            objFolder = self.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
            codegen('-config', coder.config('mex'), '-d', fullfile(objFolder.Folder, 'build'), ...
                '-o', fullfile(objFolder.Folder, 'PropagatorProbe_mex'), ...
                'CodegenPropagatorProbe', '-args', {[0, 1], [1; 0], 1.0});
            self.applyFixture(matlab.unittest.fixtures.PathFixture(objFolder.Folder));
            self.addTeardown(@() clear('PropagatorProbe_mex'));
            fcnMex = str2func('PropagatorProbe_mex');
            dxFinalStates = CodegenPropagatorProbe([0, 10], [1; 0.5], 1.3);
            self.verifyEqual(fcnMex([0, 10], [1; 0.5], 1.3), dxFinalStates, 'AbsTol', 1e-13);
            dxExact = [cos(13), sin(13) / 1.3; -1.3 * sin(13), cos(13)] * [1; 0.5];
            self.verifyEqual(dxFinalStates(:, 4), dxExact, 'AbsTol', 1e-8);
        end
    end
end

function strParams = BuildRates_()
% Return the coefficients of the exact system.
arguments (Output)
    strParams (1, 1) struct
end

strParams = struct('dQuadratic', 1.0, 'dTimeRate', 1.0, 'dFrequency', 2.0);
end

function dxStates = ExactState_(dTimes)
% Return the solution of ExactRhs_ at the given times, one column per time.
arguments (Input)
    dTimes (1, :) double
end

arguments (Output)
    dxStates (4, :) double
end

dxStates = [1 ./ (4 - dTimes); exp(dTimes.^2 / 2); cos(2 * dTimes); -2 * sin(2 * dTimes)];
end

function dxRate = ExactRhs_(dTime, dxState, strParams, strFlags)
% Combine a nonlinear, a time-varying and a coupled linear equation. Count the calls when requested.
arguments (Input)
    dTime     (1, 1) double
    dxState   (4, 1) double
    strParams (1, 1) struct
    strFlags  (1, 1) struct
end

arguments (Output)
    dxRate (4, 1) double
end

if isfield(strParams, 'mapCounter')
    strParams.mapCounter('calls') = strParams.mapCounter('calls') + 1;
end
dSign = 1 - 2 * double(strFlags.bNegate);
dxRate = dSign * [strParams.dQuadratic * dxState(1)^2; ...
                  strParams.dTimeRate * dTime * dxState(2); ...
                  dxState(4); ...
                  -strParams.dFrequency^2 * dxState(3)];
end
