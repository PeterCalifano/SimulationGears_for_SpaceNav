classdef testSrpLutCodegen < matlab.unittest.TestCase
    %% DESCRIPTION
    % Compare compiled and interpreted solar-pressure table models: a table passed at run time, a table
    % compiled into the code, the bias model, and orbital dynamics that use both pressure models.
    % -------------------------------------------------------------------------------------------------------------
    %% CHANGELOG
    % 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Merge three scripts that needed manual inputs; remove
    %                                                 timing, report files and searches in generated source.
    % -------------------------------------------------------------------------------------------------------------
    %% DEPENDENCIES
    % CodegenSrpResponseLut, EvaluateSrpResponseLut, EvalJac_SrpResponseLut, EvalRHS_SRPLutWithBias,
    % CodegenOrbitalSrpTypesProbe, BuildSrpLutTestFixture, MATLAB Coder.
    % -------------------------------------------------------------------------------------------------------------

    properties
        charFolder (1, :) char = ''
    end

    methods (TestMethodSetup)
        function PrepareBuildFolder(self)
            self.assumeTrue(license('test', 'MATLAB_Coder') == 1, 'MATLAB Coder is not available.');
            objFolder = self.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
            self.applyFixture(matlab.unittest.fixtures.PathFixture(objFolder.Folder));
            self.charFolder = objFolder.Folder;
        end
    end

    methods (Test)
        function testRuntimeTableMatchesMatlab(self)
            % The same MEX must accept another table of the same size.
            strLut = BuildSrpLutTestFixture(false, true, 30);
            CodegenSrpResponseLut(fullfile(self.charFolder, 'runtime'), strLut, ...
                bIncludeTransverse=true, ...
                bFreezeTable=false, ...
                charKernelName='EvaluateSrpLutRuntime', ...
                ui8OutputCount=uint8(3));
            fcnMex = self.loadMex_('runtime', 'EvaluateSrpLutRuntime');

            for strTable = [strLut, BuildSrpLutTestFixture(true, true, 30)]
                for dQuery = [GenerateSrpLutDirections(uint32(40)), [0; 0; 1], [0; 0; -1]]
                    [cellActual{1:3}] = fcnMex(dQuery, strTable);
                    [cellExpected{1:3}] = EvaluateSrpResponseLut(dQuery, strTable, true);
                    self.verifyEqual(cellActual, cellExpected, 'AbsTol', 1e-12);
                end
            end
        end

        function testFrozenJacobianMatchesMatlab(self)
            % The table is a compile-time constant and the MEX returns all seven outputs.
            strLut = BuildSrpLutTestFixture(false, true, 30);
            CodegenSrpResponseLut(fullfile(self.charFolder, 'frozen'), strLut, ...
                bIncludeTransverse=true, ...
                bFreezeTable=true, ...
                charEntryPoint='EvalJac_SrpResponseLut', ...
                charKernelName='EvalJacSrpLutFrozen', ...
                ui8OutputCount=uint8(7));
            fcnMex = self.loadMex_('frozen', 'EvalJacSrpLutFrozen');

            for dQuery = 2.7 * [GenerateSrpLutDirections(uint32(40)), [0; 0; 1], [1e-10; 0; -1]]
                [cellActual{1:7}] = fcnMex(dQuery);
                [cellExpected{1:7}] = EvalJac_SrpResponseLut(dQuery, strLut, true);
                self.verifyEqual(cellActual, cellExpected, 'AbsTol', 1e-12);
            end
        end

        function testBiasAndOrbitalModelsMatchMatlab(self)
            % One MEX holds the bias model and the orbital right-hand side with both pressure models.
            strLut = BuildSrpLutTestFixture(false, true, 30);
            dState_IN = [1300; 370; 280; 0.01; 0.03; -0.01];
            dSunPos_IN = [1.5e11; 2e10; 3e10];
            strSrpData = struct('dReferencePressure', 4e-6, 'dMass', 12, 'dBiasAcceleration', 1e-8, ...
                                'bUseKilometersScale', false, ...
                                'strPointing', struct('dDCM_INfromSCB', eye(3), ...
                                                      'dJacDCMWrtPos_INfromSCB', zeros(3, 3, 3)));
            objDataType = coder.typeof(strSrpData);
            objDataType.Fields.strPointing = coder.cstructname(objDataType.Fields.strPointing, 'SSrpPointing');
            objDataType = coder.cstructname(objDataType, 'SSrpData');
            objConfig = coder.config('mex');
            objConfig.TargetLang = 'C++';
            objConfig.EnableDynamicMemoryAllocation = false;
            objConfig.EnableVariableSizing = false;
            cellConstants = {coder.Constant(strLut), coder.Constant(true)};
            codegen('-config', objConfig, '-d', fullfile(self.charFolder, 'build'), ...
                '-o', fullfile(self.charFolder, 'SrpLutModels'), ...
                'EvalRHS_SRPLutWithBias', '-args', [{zeros(3, 1), objDataType}, cellConstants], ...
                'CodegenOrbitalSrpTypesProbe', ...
                '-args', [{dState_IN, dSunPos_IN, false, objDataType}, cellConstants]);
            fcnMex = self.loadMex_('', 'SrpLutModels');

            % Use a lit plate, a plate with the Sun behind it and a Sun at the origin, in m and km.
            for dLength = [1, 1000]
                strCase = strSrpData;
                strCase.bUseKilometersScale = dLength > 1;
                strCase.dReferencePressure = strSrpData.dReferencePressure * dLength;
                for dSunDisplacement = 1.5e11 / dLength * [[1; 0.3; 0.2], [-1; 0.3; 0.2], zeros(3, 1)]
                    [cellActual{1:4}] = fcnMex( ...
                        'EvalRHS_SRPLutWithBias', dSunDisplacement, strCase, strLut, true);
                    [cellExpected{1:4}] = EvalRHS_SRPLutWithBias(dSunDisplacement, strCase, strLut, true);
                    self.verifyEqual(cellActual, cellExpected, 'RelTol', 1e-10, 'AbsTol', 1e-22);
                end
            end

            for bIsInEclipse = [false, true]
                [cellActual{1:4}] = fcnMex('CodegenOrbitalSrpTypesProbe', ...
                    dState_IN, dSunPos_IN, bIsInEclipse, strSrpData, strLut, true);
                [cellExpected{1:4}] = CodegenOrbitalSrpTypesProbe( ...
                    dState_IN, dSunPos_IN, bIsInEclipse, strSrpData, strLut, true);
                self.verifyEqual(cellActual, cellExpected, 'RelTol', 1e-12, 'AbsTol', 1e-20);
            end
        end

        function testInvalidBuildRequestsAreRejected(self)
            % Reject too many outputs, a missing transverse table and a folder with files.
            strLut = BuildSrpLutTestFixture(false, false, 30);
            charTarget = fullfile(self.charFolder, 'rejected');
            self.verifyError(@() CodegenSrpResponseLut(charTarget, strLut, ...
                charEntryPoint='EvalJac_SrpResponseLut', ui8OutputCount=uint8(8)), ...
                'CodegenSrpResponseLut:InvalidOutputs');
            self.verifyError(@() CodegenSrpResponseLut(charTarget, strLut, bIncludeTransverse=true), ...
                'CodegenSrpResponseLut:MissingTransverse');
            self.verifyFalse(isfolder(charTarget));
            mkdir(charTarget);
            writelines("used", fullfile(charTarget, 'file.txt'));
            self.verifyError(@() CodegenSrpResponseLut(charTarget, strLut), ...
                'CodegenSrpResponseLut:ExistingOutput');
        end
    end

    methods (Access = private)
        function fcnMex = loadMex_(self, charSubfolder, charName)
            % Put the MEX on the path and unload it before the folder is deleted.
            self.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(self.charFolder, charSubfolder)));
            self.addTeardown(@() clear(charName));
            fcnMex = str2func(charName);
        end
    end
end
