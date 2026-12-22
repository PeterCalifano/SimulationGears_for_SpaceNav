classdef testNadirSunPointingWithJacobian < matlab.unittest.TestCase
    %% DESCRIPTION
    % Check the nadir and Sun pointing attitude, its derivative with respect to position, the case with
    % the Sun along nadir, and compiled parity.
    % -------------------------------------------------------------------------------------------------------------
    %% CHANGELOG
    % 07-10-2026  Pietro Califano  Validate the shared analytical pointing contract.
    % 10-10-2026  Pietro Califano  Follow the Jacobian interface and clarify validation steps.
    % 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Convert to a unit-test class that needs no build folder.
    % -------------------------------------------------------------------------------------------------------------
    %% DEPENDENCIES
    % EvalNadirSunPointingWithJacobian, ComputeFiniteDiffJacobian, MATLAB Coder.
    % -------------------------------------------------------------------------------------------------------------

    properties (TestParameter)
        % The second Sun lies along the position vector, so the attitude uses a body-independent axis.
        strGeometry = struct( ...
            'sun_reference', struct('dPosition', [1.6; -0.3; 0.4], 'dSun', [1e8; 2e7; -3e7], 'dStep', 1e-6), ...
            'sun_along_nadir', struct('dPosition', [1; 2; 3], 'dSun', 1e8 * [1; 2; 3], 'dStep', 1e-10))
    end

    methods (Test)
        function testAttitudeAndDerivative(self, strGeometry)
            % Z points to the body centre and Y is normal to the Sun direction.
            [dDCM_INfromSCB, dJacobian] = EvalNadirSunPointingWithJacobian( ...
                strGeometry.dPosition, strGeometry.dSun, true);
            self.verifyEqual(dDCM_INfromSCB.' * dDCM_INfromSCB, eye(3), 'AbsTol', 1e-13);
            self.verifyGreaterThan(det(dDCM_INfromSCB), 0);
            self.verifyEqual(dDCM_INfromSCB(:, 3), -strGeometry.dPosition / norm(strGeometry.dPosition), ...
                'AbsTol', 1e-13);
            dSunDir_IN = (strGeometry.dSun - strGeometry.dPosition) / norm(strGeometry.dSun);
            self.verifyEqual(dot(dDCM_INfromSCB(:, 2), dSunDir_IN), 0, 'AbsTol', 1e-7);

            fcnAttitude = @(dPosition) reshape( ...
                EvalNadirSunPointingWithJacobian(dPosition, strGeometry.dSun, false), 9, 1);
            dJacobianFD = ComputeFiniteDiffJacobian(fcnAttitude, strGeometry.dPosition, strGeometry.dStep);
            self.verifyEqual(reshape(dJacobian, 9, 3), dJacobianFD, 'AbsTol', 2e-5 * norm(dJacobianFD));
        end

        function testUndefinedDerivativeIsRejected(self)
            % With the Sun along Z, the X and Y axes are equal candidates. The attitude alone is valid.
            dPosition = [0; 0; 1];
            dSunPosition = [0; 0; 1e8];
            dDCM_INfromSCB = EvalNadirSunPointingWithJacobian(dPosition, dSunPosition, false);
            self.verifyEqual(det(dDCM_INfromSCB), 1, 'AbsTol', 1e-13);
            self.verifyError(@() EvalNadirSunPointingWithJacobian(dPosition, dSunPosition, true), ...
                'EvalNadirSunPointingWithJacobian:UndefinedDerivative');
            self.verifyError(@() EvalNadirSunPointingWithJacobian(zeros(3, 1), dSunPosition, true), ...
                'EvalNadirSunPointingWithJacobian:InvalidGeometry');
        end

        function testCompiledAttitudeMatchesMatlab(self)
            self.assumeTrue(license('test', 'MATLAB_Coder') == 1, 'MATLAB Coder is not available.');
            objFolder = self.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
            codegen('-config', coder.config('mex'), '-d', fullfile(objFolder.Folder, 'build'), ...
                '-o', fullfile(objFolder.Folder, 'NadirSunPointing_mex'), ...
                'EvalNadirSunPointingWithJacobian', ...
                '-args', {zeros(3, 1), zeros(3, 1), coder.Constant(true)});
            self.applyFixture(matlab.unittest.fixtures.PathFixture(objFolder.Folder));
            self.addTeardown(@() clear('NadirSunPointing_mex'));
            fcnMex = str2func('NadirSunPointing_mex');

            dPosition = [1.6; -0.3; 0.4];
            for dSunPosition = [[1e8; 2e7; -3e7], 1e8 * dPosition]
                [dActualDCM, dActualJacobian] = fcnMex(dPosition, dSunPosition, true);
                [dDCM_INfromSCB, dJacobian] = EvalNadirSunPointingWithJacobian(dPosition, dSunPosition, true);
                self.verifyEqual(dActualDCM, dDCM_INfromSCB, 'AbsTol', 1e-13);
                self.verifyEqual(dActualJacobian, dJacobian, 'AbsTol', 1e-12);
            end
        end
    end
end
