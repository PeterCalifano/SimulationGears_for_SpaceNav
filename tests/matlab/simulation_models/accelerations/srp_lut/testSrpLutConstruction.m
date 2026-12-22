classdef testSrpLutConstruction < matlab.unittest.TestCase
    %% DESCRIPTION
    % Check the construction of a solar-pressure response table from panels: force and torque with
    % self-shadowing, reuse of earlier results, the disk cache, table capacity and compiled parity.
    % -------------------------------------------------------------------------------------------------------------
    %% CHANGELOG
    % 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Convert to a unit-test class.
    % -------------------------------------------------------------------------------------------------------------
    %% DEPENDENCIES
    % BuildSrpResponseLut, PackSrpResponseLut, EvaluateSrpResponseLut, MATLAB Coder.
    % -------------------------------------------------------------------------------------------------------------

    methods (Test)
        function testShadowedPlateForceAndTorque(self)
            % The upper triangle hides the lower one. It reflects 20 percent, so the force is 0.5 * 1.2.
            strPanel = BuildStackedPanels_();
            strPanel.dDiffSpecQuadsCoeffs(1, 2) = 0.6;
            strTable = BuildTable_(strPanel, struct());
            [dForce, ~, ~, dTorque] = EvaluateSrpResponseLut([0; 0; 1], strTable.strResponseLut, true);
            self.verifyEqual(dForce, [0; 0; -0.6], 'AbsTol', 1e-7);
            self.verifyEqual(dTorque, [-0.2; 0.2; 0], 'AbsTol', 1e-7);
        end

        function testVisibilityIsReusedForSameGeometry(self)
            % New optics and new pressure centres need a new table, but not a new shadow computation.
            strPanel = BuildStackedPanels_();
            [~, strPreparation] = BuildTable_(strPanel, struct());
            [~, strPreparation] = BuildTable_(strPanel, strPreparation);
            self.verifyEqual(strPreparation.ui32LutBuildCount, uint32(1));

            strPanel.dDiffSpecQuadsCoeffs(:, 2) = 0.1;
            [~, strPreparation] = BuildTable_(strPanel, strPreparation);
            strPanel.dQuadsPressCentre_SCB(1, :) = strPanel.dQuadsPressCentre_SCB(1, :) + 1;
            [strMoved, strPreparation] = BuildTable_(strPanel, strPreparation);
            self.verifyEqual(strPreparation.ui32LutBuildCount, uint32(3));
            self.verifyEqual(strPreparation.ui32VisibilityBuildCount, uint32(1));

            % The force is 0.5 * 1.1 and acts at [4/3; 1/3; 1].
            [dForce, ~, ~, dTorque] = EvaluateSrpResponseLut([0; 0; 1], strMoved.strResponseLut, true);
            self.verifyEqual(dForce, [0; 0; -0.55], 'AbsTol', 1e-7);
            self.verifyEqual(dTorque, [-0.55 / 3; 0.55 * 4 / 3; 0], 'AbsTol', 1e-7);
        end

        function testDiskCacheKeepsLaterBuildsCorrect(self)
            % A table read from disk has no visibility. A later change of optics must compute it.
            objFolder = self.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
            cellCache = {'bUseDiskCache', true, 'charCacheDirectory', objFolder.Folder};
            strPanel = BuildStackedPanels_();
            strBuilt = BuildTable_(strPanel, struct(), cellCache{:});
            [strLoaded, strPreparation] = BuildTable_(strPanel, struct(), cellCache{:});
            self.verifyEqual(strPreparation.ui32LutBuildCount, uint32(0));
            self.verifyEqual(strLoaded.strResponseLut, strBuilt.strResponseLut);

            strPanel.dDiffSpecQuadsCoeffs(:, 2) = 0.1;
            [strChanged, strPreparation] = BuildTable_(strPanel, strPreparation);
            self.verifyEqual(strPreparation.ui32VisibilityBuildCount, uint32(1));
            self.verifyEqual(EvaluateSrpResponseLut([0; 0; 1], strChanged.strResponseLut, true), ...
                [0; 0; -0.55], 'AbsTol', 1e-7);
        end

        function testLargestTableSize(self)
            % Half-degree spacing uses the full capacity of 721 by 361 nodes.
            strFine = struct('dAzimuth', -180:0.5:180, 'dElevation', -90:0.5:90, ...
                             'dEffectiveCr', ones(361, 721), 'dReferenceArea_m2', 0.5, ...
                             'dTransverseForcePerPressure', zeros(3, 361, 721), ...
                             'dTorquePerPressure', repmat([1; 2; 3], 1, 361, 721));
            strLut = PackSrpResponseLut(strFine, ...
                ui32Capacity=uint32([721, 361]), ...
                bIncludeTransverse=true, ...
                bIncludeTorque=true);
            [dForce, ~, ~, dTorque] = EvaluateSrpResponseLut([1; 2; 3], strLut, true);
            self.verifyEqual(dForce, -0.5 * [1; 2; 3] / sqrt(14), 'AbsTol', 1e-12);
            self.verifyEqual(dTorque, [1; 2; 3], 'AbsTol', 1e-12);
            self.verifyError(@() PackSrpResponseLut(strFine, ui32Capacity=uint32([722, 361])), ...
                'PackSrpResponseLut:CapacityExceeded');
        end

        function testCompiledConstructionMatchesMatlab(self)
            self.assumeTrue(license('test', 'MATLAB_Coder') == 1, 'MATLAB Coder is not available.');
            objFolder = self.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
            self.applyFixture(matlab.unittest.fixtures.PathFixture(objFolder.Folder));
            self.addTeardown(@() clear('mex')); %#ok<CLMEX>
            strPanel = BuildStackedPanels_();
            strExpected = BuildTable_(strPanel, struct());
            [strCompiled, strPreparation] = BuildSrpResponseLut(strPanel, 0.5, 45, ...
                bUseCodegen=true, ...
                bIncludeTransverse=true, ...
                bIncludeTorque=true, ...
                ui32ShadowLevel=uint32(0), ...
                charCacheDirectory=objFolder.Folder);
            self.verifyEqual(strPreparation.ui32MexBuildCount, uint32(1));
            self.verifyEqual(strCompiled.dForcePerPressure, strExpected.dForcePerPressure, 'AbsTol', 1e-12);
            self.verifyEqual(strCompiled.dTorquePerPressure, strExpected.dTorquePerPressure, 'AbsTol', 1e-12);
        end
    end
end

function strPanel = BuildStackedPanels_()
% Build two equal triangles at z = 0 and z = 1 with normals along +Z.
arguments (Output)
    strPanel (1, 1) struct
end

strPanel = struct('dVerticesPos', [0, 0, 0; 1, 0, 0; 0, 1, 0; 0, 0, 1; 1, 0, 1; 0, 1, 1], ...
                  'ui32FaceVertexIds', uint32([1, 2, 3; 4, 5, 6]), ...
                  'dSCquadsArea', [0.5; 0.5], ...
                  'dQuadsNormals_SCB', [0, 0; 0, 0; 1, 1], ...
                  'dQuadsPressCentre_SCB', [1/3, 1/3; 1/3, 1/3; 0, 1], ...
                  'dDiffSpecQuadsCoeffs', [0, 0.2; 0, 0.2], ...
                  'charSourceObjFilePath', '');
end

function [strTable, strPreparation] = BuildTable_(strPanel, strPreparation, varargin)
% Build a 45 deg table with force and torque in MATLAB code.
arguments (Input)
    strPanel       (1, 1) struct
    strPreparation (1, 1) struct
end

arguments (Input, Repeating)
    varargin
end

arguments (Output)
    strTable       (1, 1) struct
    strPreparation (1, 1) struct
end

[strTable, strPreparation] = BuildSrpResponseLut(strPanel, 0.5, 45, ...
    'bUseCodegen', false, ...
    'bIncludeTransverse', true, ...
    'bIncludeTorque', true, ...
    'ui32ShadowLevel', uint32(0), ...
    'strPreparation', strPreparation, ...
    varargin{:});
end
