classdef testEnumLengthUnits < matlab.unittest.TestCase
    %% DESCRIPTION
    % Check the conversion of length unit names to and from EnumLengthUnits.
    % -------------------------------------------------------------------------------------------------------------
    %% CHANGELOG
    % 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Merge the conversion cases.
    % -------------------------------------------------------------------------------------------------------------

    methods (Test)
        function testNamesAndValuesConvertBothWays(testCase)
            for charUnit = ["m", "km"]
                enumUnit = EnumLengthUnits.fromAny(charUnit);
                testCase.verifyClass(enumUnit, 'EnumLengthUnits');
                testCase.verifyEqual(EnumLengthUnits.fromAny(char(charUnit)), enumUnit);
                testCase.verifyEqual(EnumLengthUnits.fromAny(enumUnit), enumUnit);
                testCase.verifyEqual(EnumLengthUnits.toString(enumUnit), charUnit);
                testCase.verifyEqual(EnumLengthUnits.toString(charUnit), charUnit);
            end
        end

        function testUnknownNameIsRejected(testCase)
            testCase.verifyError(@() EnumLengthUnits.fromAny("meter"), "EnumLengthUnits:UnsupportedUnit");
        end
    end
end
