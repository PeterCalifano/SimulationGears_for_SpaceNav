classdef testCBaseDatastructSerialization < matlab.unittest.TestCase
    %% DESCRIPTION
    % Write a CBaseDatastruct with scalars, vectors, a matrix, a tensor, cells, strings and nested structs to
    % YAML, JSON and MAT files and read it back. Check the values that cannot be written and wrong input.
    % -------------------------------------------------------------------------------------------------------------
    %% CHANGELOG
    % 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Replace testCBaseDatastructExport and
    %                                                 testCBaseDatastructImport by round trips of set values.
    % 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Write a text with a percent sign, a backslash and a slash.
    %                                                 Load a complete and an incomplete struct in strict mode.
    % -------------------------------------------------------------------------------------------------------------
    %% DEPENDENCIES
    % CBaseDatastruct, CBaseDatastructTestHelper, CNonBaseSerializationProbe, yaml.
    % -------------------------------------------------------------------------------------------------------------

    properties
        charFolder (1,1) string
    end

    methods (TestMethodSetup)
        function makeFolder(self)
            objFixture = self.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
            self.charFolder = objFixture.Folder;
        end
    end

    methods (Test)
        function testYamlRoundTrip(self)
            % Every field comes back from the text and from the file. An empty flag lets the extension select
            % the file.
            objSample = CreateSample_();
            objRead = CBaseDatastructTestHelper().fromYaml(objSample.toYaml(false, false), false, false);
            self.verifyFieldsMatch(objRead, objSample, string(properties(objSample))');

            charPath = fullfile(self.charFolder, "sample");
            objSample.saveDataToFile(charPath, "yaml");

            objRead = CBaseDatastructTestHelper().fromYaml(charPath + ".yml", [], false);
            self.verifyFieldsMatch(objRead, objSample, string(properties(objSample))');
            objRead = CBaseDatastruct.fromYamlStatic("CBaseDatastructTestHelper", charPath + ".yml", true, false);
            self.verifyFieldsMatch(objRead, objSample, string(properties(objSample))');
        end

        function testJsonRoundTrip(self)
            % JSON has no cell or tensor type. All other fields come back from the text and from the file.
            objSample = CreateSample_();
            charFields = ["dSimpleScalar", "dSimpleVector", "dSimpleMatrix", "charStringList", ...
                "strStructArray", "strNestedStruct"];
            objRead = CBaseDatastructTestHelper().fromJson(objSample.toJson(), false, false);
            self.verifyFieldsMatch(objRead, objSample, charFields);

            charPath = fullfile(self.charFolder, "sample");
            objSample.saveDataToFile(charPath, "json");
            objRead = CBaseDatastructTestHelper().fromJson(charPath + ".json", true, false);
            self.verifyFieldsMatch(objRead, objSample, charFields);
        end

        function testStructFileRoundTrip(self)
            % The class comes from the argument, or from the name of the only field of the file.
            objSample = CreateSample_();
            charPath = fullfile(self.charFolder, "sample");
            objSample.saveDataToFile(charPath, "struct");
            strFile = load(charPath + ".mat");

            objRead = CBaseDatastruct.fromStructStatic(strFile.objCBaseDatastructTestHelper, ...
                "CBaseDatastructTestHelper", true, false);
            self.verifyFieldsMatch(objRead, objSample, string(properties(objSample))');
            objRead = CBaseDatastruct.fromStructStatic(strFile, "", true, false);
            self.verifyFieldsMatch(objRead, objSample, string(properties(objSample))');
            self.verifyError(@() CBaseDatastruct.fromStructStatic(struct('dSimpleScalar', 1), "", true, false), ...
                'fromStructStatic:MissingTargetClass');
        end

        function testStrictLoadNeedsEveryOwnField(self)
            % The struct of an object holds all that a strict load needs. Without one field, the load fails when
            % the target has no value for it.
            objSample = CreateSample_();
            strSample = objSample.toStruct();
            objTarget = CBaseDatastructTestHelper();
            objTarget.dSimpleMatrix = [];

            objRead = objTarget.fromStruct(strSample, true, true);
            self.verifyFieldsMatch(objRead, objSample, string(properties(objSample))');
            self.verifyError(@() objTarget.fromStruct(rmfield(strSample, 'dSimpleMatrix'), true, true), ...
                'fromStruct:MissingField');
        end

        function testWrongInputFails(self)
            % An unknown field, a broken JSON text and a root object of another class are rejected.
            objTarget = CBaseDatastructTestHelper();
            self.verifyError(@() objTarget.fromStruct(struct('dSimpleScalr', 1), true, false), ...
                'fromStruct:UnknownFields');
            self.verifyError(@() objTarget.fromJson('{"dSimpleScalar": ', false, true), 'fromJson:ParseError');
            self.verifyError(@() objTarget.fromJson('[1, 2]', false, true), 'fromJson:ParseError');
            self.verifyError(@() CBaseDatastruct.toStructStatic(CNonBaseSerializationProbe()), ...
                'CBaseDatastruct:InvalidRootType');
        end

        function testOnlySerializableValuesAreWritten(self)
            % Other objects, tables, maps and empty values are left out. Nested data structures and enums stay.
            strInput = struct('dValue', 2, ...
                'dEmpty', [], ...
                'objProbe', CNonBaseSerializationProbe(), ...
                'tablePayload', table([1; 2], [3; 4]), ...
                'timetablePayload', timetable(seconds([1; 2]), [5; 6]), ...
                'objMap', containers.Map({'one'}, {1}), ...
                'objNested', CreateSample_(), ...
                'enumFrameName', EnumFrameName.IN);

            strOutput = CBaseDatastruct.toStructStatic(strInput);

            self.verifyEqual(sort(fieldnames(strOutput)), {'dValue'; 'enumFrameName'; 'objNested'});
            self.verifyEqual(string(strOutput.enumFrameName), "IN");
            self.verifyEqual(strOutput.objNested.dSimpleMatrix, strInput.objNested.dSimpleMatrix);

            % The YAML text holds the same fields under the given name
            strYaml = yaml.load(CBaseDatastruct.toYamlStatic(strInput, true, false, "payload"));
            self.verifyEqual(sort(fieldnames(strYaml.payload)), sort(fieldnames(strOutput)));
        end
    end

    methods (Access = private)
        function verifyFieldsMatch(self, objActual, objExpected, charFields)
            % Compare the values of the named fields. The files do not keep the direction of vectors.
            for charField = charFields
                self.verifyEqual(StackVectors_(objActual.(charField)), StackVectors_(objExpected.(charField)), ...
                    'AbsTol', 1e-14, charField);
            end
        end
    end
end

function objSample = CreateSample_()
% Set every property of the helper to values that differ in each element.
objSample = CBaseDatastructTestHelper();
objSample.bDefaultConstructed = false;
objSample.dSimpleScalar = 4.25;
objSample.dSimpleVector = [1.5, -2, 3e-7];
objSample.dSimpleMatrix = reshape(1:12, 4, 3) / 7;
objSample.cellNestedCellVectors = {[0.1; 0.2; 0.3], reshape(1:24, 4, 6) / 3, reshape(1:40, 2, 4, 5)};
objSample.dTensor3D = reshape(1:24, 2, 3, 4) / 9;
objSample.charStringList = ["50% of a\b/c", "beta: gamma"];
objSample.strStructArray = struct('field1', 4.5, 'field2', "text");
objSample.strNestedStruct = struct('strField', struct('b_value', 84, 'sub2', "ciao"), 'a_value', 42);
end

function varValue = StackVectors_(varValue)
% Make every vector a column and every text a string, also inside cells and structs.
if ischar(varValue)
    varValue = string(varValue);
elseif iscell(varValue)
    varValue = cellfun(@StackVectors_, varValue(:), 'UniformOutput', false);
elseif isstruct(varValue)
    varValue = orderfields(structfun(@StackVectors_, varValue, 'UniformOutput', false));
elseif isvector(varValue)
    varValue = varValue(:);
end
end
