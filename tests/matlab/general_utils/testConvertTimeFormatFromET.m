classdef testConvertTimeFormatFromET < matlab.unittest.TestCase
    %% DESCRIPTION
    % Check ConvertTimeFormatFromET(dEt, "TYVAK_GPS") against GPS seconds since 1980-01-06 00:00:00 UTC.
    % The ET inputs are cspice_str2et values of the UTC strings in the comments (naif0012.tls). The expected
    % GPS seconds are hand-derived: (UTC - 1980-01-06) + (GPS - UTC), with GPS - UTC = 17 s during 2016 and
    % 18 s from 2017. With MICE on the path the SPICE branch runs and needs a leap-second kernel, named by the
    % environment variable SPICE_LSK_PATH. Without MICE the branch for generated code runs; it ignores the
    % change of the TDB - TT periodic term (below 1.8 ms).
    % -------------------------------------------------------------------------------------------------------------

    %% CHANGELOG
    % 19-12-2026  Pietro Califano, Claude  Check the TYVAK_GPS conversion against hand-derived GPS seconds.
    % -------------------------------------------------------------------------------------------------------------
    %% DEPENDENCIES
    % ConvertTimeFormatFromET, MICE (optional), MATLAB unit-test framework.
    % -------------------------------------------------------------------------------------------------------------

    properties (Constant)
        % 1980 JAN 06 00:00:00, 2028 FEB 01 03:59:05 and 2016 DEC 31 12:00:00 UTC
        dEpochsET = [-630763148.8159368, 886262414.18477607, 536457668.18391532];
        dExpectedTyvakGPS = [0.0, 1517025563.0, 1167220817.0];
    end

    properties
        dAbsTol (1,1) double
    end

    methods (TestClassSetup)
        function selectBranch(self)
            % Load the leap-second kernel when the SPICE branch runs
            if isempty(which('mice'))
                self.dAbsTol = 2e-3;
                return
            end

            charLsk = getenv('SPICE_LSK_PATH');
            self.assumeNotEmpty(charLsk, 'Set SPICE_LSK_PATH to a leap-second kernel to test the SPICE branch.');
            cspice_furnsh(charLsk);
            self.addTeardown(@cspice_unload, charLsk);
            self.dAbsTol = 1e-6;
        end
    end

    methods (Test)
        function testScalarEpochs(self)
            for idE = 1:numel(self.dEpochsET)
                dTyvakGPS = ConvertTimeFormatFromET(self.dEpochsET(idE), 'TYVAK_GPS');
                self.verifyEqual(dTyvakGPS, self.dExpectedTyvakGPS(idE), 'AbsTol', self.dAbsTol);
            end
        end

        function testOutputKeepsInputShape(self)
            % Column vector
            dTyvakGPS = ConvertTimeFormatFromET(self.dEpochsET', 'TYVAK_GPS');
            self.verifyEqual(dTyvakGPS, self.dExpectedTyvakGPS', 'AbsTol', self.dAbsTol);

            % 2x2 matrix
            dEpochsET = reshape([self.dEpochsET, self.dEpochsET(2)], 2, 2);
            dExpected = reshape([self.dExpectedTyvakGPS, self.dExpectedTyvakGPS(2)], 2, 2);
            dTyvakGPS = ConvertTimeFormatFromET(dEpochsET, 'TYVAK_GPS');
            self.verifyEqual(dTyvakGPS, dExpected, 'AbsTol', self.dAbsTol);
        end
    end
end
