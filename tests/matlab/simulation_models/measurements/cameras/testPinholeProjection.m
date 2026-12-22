classdef testPinholeProjection < matlab.unittest.TestCase
    %% DESCRIPTION
    % Check the pinhole projections of one point and of arrays, with the attitude as a matrix and as a
    % quaternion, against pixels worked out by hand.
    % The camera is at [10; 20; 30]. Its x, y and z axes point along +Y, +Z and +X of the inertial frame.
    % -------------------------------------------------------------------------------------------------------------
    %% CHANGELOG
    % 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Merge testPinholeProjectHP and testPinholeProjectArrayHP;
    %                                                 check the quaternion convention.
    % 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Project more points than a 16-bit count holds.
    % -------------------------------------------------------------------------------------------------------------
    %% DEPENDENCIES
    % pinholeProjectHP, pinholeProjectArrayHP, pinholeProjectArrayHP_DCM.
    % -------------------------------------------------------------------------------------------------------------

    properties (Constant)
        dKcam = [800, 0, 320; 0, 400, 240; 0, 0, 1]
        dDCM_CAMfromIN = [0, 1, 0; 0, 0, 1; 1, 0, 0]
        dCameraPos_IN = [10; 20; 30]
        % Points at [1; 2; 10], [2; 4; 20] and [-4; 5; 20] in the camera frame. The first two are on one ray.
        dPoints_IN = [20, 30, 30; 21, 22, 16; 32, 34, 35]
        dPixels = [400, 400, 160; 320, 320, 340]
    end

    methods (Test)
        function matrixAttitude(self)
            dArrayPixels = pinholeProjectArrayHP_DCM(self.dKcam, self.dDCM_CAMfromIN, ...
                self.dCameraPos_IN, self.dPoints_IN);
            self.verifyEqual(dArrayPixels, self.dPixels, 'AbsTol', 1e-10);
            for dIndex = 1:3
                dPixel = pinholeProjectHP(self.dKcam, self.dDCM_CAMfromIN, ...
                    self.dCameraPos_IN, self.dPoints_IN(:, dIndex));
                self.verifyEqual(dPixel, self.dPixels(:, dIndex), 'AbsTol', 1e-10);
            end
        end

        function quaternionAttitude(self)
            % The attitude is a 120 deg turn about [1; 1; 1]. The quaternion has the scalar last. Its sign
            % has no effect.
            dQuat = [0.5; 0.5; 0.5; -0.5];
            for dSign = [1, -1]
                [dArrayPixels, dDCM] = pinholeProjectArrayHP(self.dKcam, dSign * dQuat, ...
                    self.dCameraPos_IN, self.dPoints_IN);
                self.verifyEqual(dDCM, self.dDCM_CAMfromIN, 'AbsTol', 1e-15);
                self.verifyEqual(dArrayPixels, self.dPixels, 'AbsTol', 1e-10);
            end
        end

        function largeArray(self)
            % 70002 points are more than a 16-bit count holds
            dPixels_uv = pinholeProjectArrayHP(self.dKcam, [0.5; 0.5; 0.5; -0.5], self.dCameraPos_IN, ...
                repmat(self.dPoints_IN, 1, 23334));
            self.verifyEqual(dPixels_uv, repmat(self.dPixels, 1, 23334), 'AbsTol', 1e-10);
        end

        function pointBehindCamera(self)
            % The mirrored point has the same pixel. Only the third homogeneous component tells it apart.
            dMirrored_IN = 2 * self.dCameraPos_IN - self.dPoints_IN(:, 1);
            [dPixel, dHomogeneous] = pinholeProjectHP(self.dKcam, self.dDCM_CAMfromIN, ...
                self.dCameraPos_IN, dMirrored_IN);
            self.verifyEqual(dPixel, self.dPixels(:, 1), 'AbsTol', 1e-10);
            self.verifyEqual(dHomogeneous(3), -10, 'AbsTol', 1e-12);
        end
    end
end
