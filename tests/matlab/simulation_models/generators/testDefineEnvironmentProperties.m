classdef testDefineEnvironmentProperties < matlab.unittest.TestCase
    %% DESCRIPTION
    % Check the target attitude, angular rate, Sun position and radiation pressure that DefineEnvironmentProperties
    % takes from SPICE kernels or from a dataset, and the panel and polyhedron data of a cube. The kernels are
    % written by the test.
    % -------------------------------------------------------------------------------------------------------------
    %% CHANGELOG
    % 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Check the SPICE source with generated kernels, dataset
    %                                                 sampling with distinct values, and merge the spin axis cases.
    % -------------------------------------------------------------------------------------------------------------
    %% DEPENDENCIES
    % DefineEnvironmentProperties, SReferenceMissionDesign, RotationVectorToDCM; MICE for the kernel case.
    % -------------------------------------------------------------------------------------------------------------

    methods (Test)
        function testKernelSource(testCase)
            % The Moon turns by 0.01 deg/s about the pole at right ascension 30 deg and declination 60 deg. The Sun
            % is 2 AU away. There are no kernels for the position of Mars and the attitude of the Earth.
            testCase.assumeNotEmpty(which('cspice_furnsh'), 'Needs the MICE toolbox on the path.');
            testCase.addTeardown(@cspice_kclear);
            cspice_kclear();
            objFixture = testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
            charConstants = fullfile(objFixture.Folder, 'constants.tpc');
            writelines(["KPL/PCK", "\begindata", "BODY301_POLE_RA = ( 30 0 0 )", "BODY301_POLE_DEC = ( 60 0 0 )", ...
                "BODY301_PM = ( 10 864 0 )", "BODY10_GM = ( 1.3E11 )", "\begintext"], charConstants);
            charPositions = fullfile(objFixture.Folder, 'positions.bsp');
            dSunPosition_km = 2 * 1.495978707e8 * [0.6; 0; 0.8];
            dEarthPosition_km = [0; 4e5; 0];
            dTimes = 4e7 + [0, 20, 70];
            i32Handle = cspice_spkopn(charPositions, 'test', int32(0));
            cspice_spkw09(i32Handle, int32(10), int32(301), 'J2000', dTimes(1), dTimes(3), 'sun', int32(1), ...
                repmat([dSunPosition_km; 0; 0; 0], 1, 2), dTimes([1, 3])');
            cspice_spkw09(i32Handle, int32(399), int32(301), 'J2000', dTimes(1), dTimes(3), 'earth', int32(1), ...
                repmat([dEarthPosition_km; 0; 0; 0], 1, 2), dTimes([1, 3])');
            cspice_spkcls(i32Handle);
            cspice_furnsh({charConstants, charPositions});

            fcnLoad = @() DefineEnvironmentProperties(dTimes, "Moon", "J2000", bUseKilometersScale=false, ...
                cellAdditionalBodiesNames=["Earth", "Mars"], bAdd3rdBodiesAttitude=true);
            testCase.verifyWarning(fcnLoad, 'DefineEnvironmentProperties:ThirdBodyAttitudeUnavailable');
            [strDynParams, strMain, str3rdBody] = testCase.verifyWarning(fcnLoad, ...
                'DefineEnvironmentProperties:ThirdBodyPositionUnavailable');

            % The rate turns the attitude of the first time into the others. Its axis is the pole, body +Z.
            dPole_IN = [cosd(60) * cosd(30); cosd(60) * sind(30); sind(60)];
            dAngVel_IN = deg2rad(0.01) * dPole_IN;
            testCase.verifyEqual(strMain.dTargetAngVel_IN, repmat(dAngVel_IN, 1, 3), 'AbsTol', 1e-15);
            testCase.verifyEqual(strMain.enumTargetAngularVelocityRegime, ...
                EnumTargetAngularVelocityRegime.CONSTANT_INERTIAL);
            testCase.verifyEqual(strMain.dDCM_INfromTB(:, 3, 1), dPole_IN, 'AbsTol', 1e-14);
            for dTimeIdx = 2:3
                testCase.verifyEqual(strMain.dDCM_INfromTB(:, :, dTimeIdx), RotationVectorToDCM(dAngVel_IN * ...
                    (dTimes(dTimeIdx) - dTimes(1))) * strMain.dDCM_INfromTB(:, :, 1), 'AbsTol', 1e-10);
            end

            % Positions in metres. The pressure of 1367 W/m^2 at 1 AU falls to a quarter.
            testCase.verifyEqual(strMain.dSunPosition_IN, repmat(1e3 * dSunPosition_km, 1, 3), 'RelTol', 1e-14);
            testCase.verifyEqual(str3rdBody(1).strOrbitData.dPosition_W, repmat(1e3 * dEarthPosition_km, 1, 3), ...
                'RelTol', 1e-14);
            testCase.verifyEqual(str3rdBody(2).strOrbitData.dPosition_W, zeros(3, 3));
            testCase.verifyEqual(strDynParams.strSRPdata.dP_SRP, 1367 / 299792458 / 4, 'RelTol', 1e-12);
            testCase.verifyEqual(strDynParams.strBody3rdData(1).dGM, 1.3e20, 'RelTol', 1e-14);
        end

        function testDatasetIsSampledAtNearestTime(testCase)
            % The times 1, 12 and 35 take the dataset values of 0, 15 and 40, and a time after the end the last one.
            dTargetAngVel_IN = 1e-4 * [1, 2, 3; 4, 5, 6; 7, 8, 9];
            objDataset = BuildDataset_('dTargetAngVel_IN', dTargetAngVel_IN);
            [~, strMain] = DefineEnvironmentProperties([1, 12, 35], "Itokawa", "J2000", objDataset=objDataset);
            testCase.verifyEqual(strMain.dTargetAngVel_IN, dTargetAngVel_IN);
            testCase.verifyEqual(strMain.enumTargetAngularVelocityRegime, EnumTargetAngularVelocityRegime.TIME_VARYING);
            testCase.verifyEqual(strMain.dSunPosition_IN, objDataset.dSunPosition_W);
            testCase.verifyEqual(strMain.dDCM_INfromTB(:, :, 2), objDataset.dDCM_TBfromW(:, :, 2)');

            [~, strMain] = DefineEnvironmentProperties([35, 100], "Itokawa", "J2000", objDataset=objDataset);
            testCase.verifyEqual(strMain.dTargetAngVel_IN, dTargetAngVel_IN(:, [3, 3]));
            testCase.verifyEqual(strMain.enumTargetAngularVelocityRegime, ...
                EnumTargetAngularVelocityRegime.CONSTANT_INERTIAL);
        end

        function testSpinAxisSource(testCase)
            % A declared axis is normalized. Without one, body +Z is used and marked. Without rates the regime is
            % UNAVAILABLE.
            [~, strMain] = DefineEnvironmentProperties([0, 15], "Itokawa", "J2000", ...
                objDataset=BuildDataset_('dTargetSpinAxis_TB', [0; -3; 0]));
            testCase.verifyEqual(strMain.dTargetSpinAxis_TB, [0; -1; 0]);
            testCase.verifyEqual(strMain.charTargetSpinAxisSource, "SCENARIO_DECLARED");
            [~, strMain] = DefineEnvironmentProperties([0, 15], "Itokawa", "J2000", objDataset=BuildDataset_());
            testCase.verifyEqual(strMain.dTargetSpinAxis_TB, [0; 0; 1]);
            testCase.verifyEqual(strMain.charTargetSpinAxisSource, "DEFAULT_PLUS_Z");
            testCase.verifyEqual(strMain.enumTargetAngularVelocityRegime, EnumTargetAngularVelocityRegime.UNAVAILABLE);
            testCase.verifyError(@() BuildDataset_('dTargetSpinAxis_TB', zeros(3, 1)), ...
                'SReferenceMissionDesign:InvalidTargetSpinAxis');
        end

        function testSkippedRotationChangesNothingElse(testCase)
            objDataset = BuildDataset_('dTargetAngVel_IN', repmat([1; 2; 3] * 1e-4, 1, 3));
            [strDynParams, strMain, str3rdBody] = DefineEnvironmentProperties([0, 15, 40], "Itokawa", "J2000", ...
                objDataset=objDataset, bLoadTargetRotationalState=false);
            [strFullDynParams, strFullMain, strFull3rdBody] = DefineEnvironmentProperties([0, 15, 40], "Itokawa", ...
                "J2000", objDataset=objDataset, bLoadTargetRotationalState=true);
            testCase.verifyEqual(strMain, rmfield(strFullMain, {'dDCM_INfromTB', 'dTargetAngVel_IN', ...
                'enumTargetAngularVelocityRegime', 'dTargetSpinAxis_TB', 'charTargetSpinAxisSource'}));
            testCase.verifyEqual(strDynParams, strFullDynParams);
            testCase.verifyEqual(str3rdBody, strFull3rdBody);
        end

        function testPanelsAndPolyhedronOfCube(testCase)
            % A cube of 2 m has 12 triangles, an area of 24 m^2 and a volume of 8 m^3.
            objFixture = testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
            charObjPath = fullfile(objFixture.Folder, 'cube.obj');
            dVertices = [1, 1, 1; -1, 1, 1; -1, -1, 1; 1, -1, 1; 1, 1, -1; -1, 1, -1; -1, -1, -1; 1, -1, -1];
            writelines([compose("v %g %g %g", dVertices); compose("f %d %d %d", convhull(dVertices))], charObjPath);
            dGravConst = 6.6743e-11;
            cellOptions = {'objDataset', BuildDataset_(), 'bUseKilometersScale', false, ...
                'charPolyhedronGravityObjFilePath', charObjPath, 'charPolyhedronGravityInputUnit', "m", ...
                'charPolyhedronGravityTargetUnit', "m", 'dPolyhedronGravConst', dGravConst};

            strDynParams = DefineEnvironmentProperties([0, 15], "Itokawa", "J2000", cellOptions{:}, ...
                'dPolyhedronDensity', 2000, 'charSCpanelObjFilePath', charObjPath, 'charSCpanelObjInputUnit', "m", ...
                'charSCpanelDataUnit', "m", 'dSCpanelDiffuseCoeff', 0.25, 'dSCpanelSpecularCoeff', 0.15);
            strPanels = strDynParams.strSCdata.strSRPpanelData;
            testCase.verifyEqual(sum(strPanels.dSCquadsArea), 24, 'AbsTol', 1e-14);
            testCase.verifyEqual(strPanels.dDiffSpecQuadsCoeffs, repmat([0.25, 0.15], 12, 1));
            strPolyhedron = strDynParams.strMainData.strPolyhedronGravityData;
            testCase.verifyEqual(strPolyhedron.dGravParam, dGravConst * 2000 * 8, 'RelTol', 1e-14);
            testCase.verifySize(strPolyhedron.ui32EdgeVertexIds, [18, 2]);

            % Without a density, the polyhedron has the GM of the target. Given spacecraft data stay.
            strSCdata = struct('dReflCoeff', 1.5, 'dSCmass', 500, 'dA_SRP', 2);
            strDynParams = DefineEnvironmentProperties([0, 15], "Itokawa", "J2000", cellOptions{:}, ...
                'strDynParams', struct('strSCdata', strSCdata));
            testCase.verifyEqual(strDynParams.strSCdata, strSCdata);
            strPolyhedron = strDynParams.strMainData.strPolyhedronGravityData;
            testCase.verifyEqual(strPolyhedron.dGravParam, strDynParams.strMainData.dGM, 'RelTol', 1e-14);
        end
    end
end

function objDataset = BuildDataset_(varargin)
% Dataset at 0, 15 and 40 s. The attitude and the Sun position differ at each time.
dDCM_TBfromIN = cat(3, RotationVectorToDCM([0.1; 0.2; 0.3]), RotationVectorToDCM([0.4; -0.5; 0.6]), ...
    RotationVectorToDCM([-0.7; 0.8; 0.9]));
dSunPosition_IN = 1.5e11 * [1, 0.9, 0.8; 0, 0.1, 0.2; 0, 0, 0.1];
objDataset = SReferenceMissionDesign(EnumFrameName.IN, [0, 15, 40], zeros(6, 3), dDCM_TBfromIN, zeros(3, 3), ...
    dSunPosition_IN, zeros(3, 3), varargin{:});
end
