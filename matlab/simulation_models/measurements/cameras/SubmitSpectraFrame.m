function strLabels = SubmitSpectraFrame(objRequest, objRenderer, bLabels, dSunRadius_m)
%% SIGNATURE
% strLabels = SubmitSpectraFrame(objRequest, objRenderer, bLabels, dSunRadius_m)
% --------------------------------------------------------------------------------------------------
%% DESCRIPTION
% Render one frame with Spectra-RT. Express the Sun and the camera in the target-body frame, set the
% light and the camera pose, then trace the frame. A positive solar radius selects the spherical Sun of
% the physical camera. A zero radius selects the point light of the preview images.
% --------------------------------------------------------------------------------------------------
%% INPUT
% objRequest     Camera, Sun and target poses, frame IDs and epoch. Positions use the mesh length unit.
% objRenderer    Spectra-RT renderer with a built scene.
% bLabels        Render the surface labels with the frame.
% dSunRadius_m   Solar radius in metres. Zero selects the point light.
% --------------------------------------------------------------------------------------------------
%% OUTPUT
% strLabels      Surface labels of the frame. Struct without fields when bLabels is false.
% --------------------------------------------------------------------------------------------------
%% CHANGELOG
% 15-12-2026  Pietro Califano, Codex (GPT-6)  Share pose, epoch and label submission between preview and sensor.
% 16-12-2026  Pietro Califano, Codex (gpt-6.3-astra)  Set the light and camera pose through bindings.
% 18-12-2026  Pietro Califano, Claude (Opus 5.5)  Render preview and physical frames with one call.
% --------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% SImageRequest and Spectra-RT.
% --------------------------------------------------------------------------------------------------

%% Function code

arguments (Input)
    objRequest (1,1) SImageRequest
    objRenderer (1,1)
    bLabels (1,1) logical
    dSunRadius_m (1,1) double {mustBeFinite, mustBeNonnegative}
end
arguments (Output)
    strLabels (1,1) struct
end

% Express the Sun and the camera in the target-body frame.
strLabels = struct();
dDCM_TBfromW = objRequest.dDCM_WfromTB';
dCameraPosition_TB = dDCM_TBfromW * ...
    (objRequest.dCameraPosition_W - objRequest.dTargetPosition_W);
dSunPosition_TB = dDCM_TBfromW * ...
    (objRequest.dSunPosition_W - objRequest.dTargetPosition_W);

% The sphere radius uses the mesh length unit. The configured solar spectrum sets the radiance.
if dSunRadius_m > 0
    objRenderer.setSphereLight(dSunPosition_TB, dSunRadius_m / objRequest.dLengthUnit_m, 1, uint32(0));
else
    objRenderer.setLightPosition(dSunPosition_TB);
end
objRenderer.setCameraPose(dCameraPosition_TB, dDCM_TBfromW * objRequest.dDCM_WfromCAM);

% Existing renderer filenames use timestamp IDs, not the tracker's frame IDs.
if bLabels
    if objRequest.i32FrameID < 0
        error('RenderCameraFrame:InvalidLabelFrame', ...
            'Dense labels require a nonnegative acquisition frame ID.');
    end

    strCaptureInfo = struct('scene_revision', uint64(0), ...
        'camera_revision', uint64(objRequest.ui32TimestampID), ...
        'acquisition_id', sprintf('%u', objRequest.ui32TimestampID), ...
        'frame_id', sprintf('%d', objRequest.i32FrameID), ...
        'epoch_s', objRequest.dTimestamp, ...
        'epoch_reference', 'simulation time', ...
        'world_frame', 'TARGET_BODY', ...
        'camera_frame', 'CAMERA', ...
        'world_unit_m', objRequest.dLengthUnit_m);

    strLabels = objRenderer.renderFrameWithLabels(strCaptureInfo, objRequest.ui32TimestampID);
else
    objRenderer.renderFrame(false, objRequest.ui32TimestampID);
end
end
