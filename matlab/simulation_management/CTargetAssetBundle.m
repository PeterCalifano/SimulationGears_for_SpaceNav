classdef CTargetAssetBundle
%% DESCRIPTION
% Resolved target geometry and appearance selected from one scenario manifest.
% The bundle stores asset identity and paths; CShapeModel owns loaded geometry.
% -------------------------------------------------------------------------------------------------------------
%% CHANGELOG
% 21-09-2026  Pietro Califano, Codex gpt-5.6  First shared truth-render asset bundle.
% 16-11-2026  Pietro Califano, Claude Opus 5.5  Write a SPECTRA_RT surface-query scene.
% -------------------------------------------------------------------------------------------------------------
%% DEPENDENCIES
% EnumLengthUnits, EnumSurfaceMapMapping, yaml.dumpFile, ComputeFileSha256.
% -------------------------------------------------------------------------------------------------------------

properties (SetAccess = immutable)
    charScenarioName (1,1) string
    charShapeAssetId (1,1) string
    charShapePath (1,1) string
    charShapeFormat (1,1) string
    enumShapeInputUnits (1,1) EnumLengthUnits
    charBodyFixedFrame (1,1) string
    charShapeSha256 (1,1) string
    bLoadMaterials (1,1) logical
    charMaterialPath (1,1) string
    charAppearanceProfileId (1,1) string
    charAlbedoMapPaths (1,:) string
    charNormalMapPaths (1,:) string
    enumAlbedoMapping (1,1) EnumSurfaceMapMapping
    enumNormalMapping (1,1) EnumSurfaceMapMapping
    charAlbedoColorSpace (1,1) string
    charNormalMapEncoding (1,1) string
end

methods
    function self = CTargetAssetBundle(options)
        %% SIGNATURE
        % self = CTargetAssetBundle(options)
        % -----------------------------------------------------------------------------------------------------
        %% DESCRIPTION
        % Construct one validated target-asset selection.
        % -----------------------------------------------------------------------------------------------------
        %% INPUT
        % options.*   Resolved geometry and appearance metadata.
        % -----------------------------------------------------------------------------------------------------
        %% OUTPUT
        % self        (1,1) CTargetAssetBundle.
        % -----------------------------------------------------------------------------------------------------
        %% CHANGELOG
        % 21-09-2026  Pietro Califano, Codex gpt-5.6  First implementation.
        % -----------------------------------------------------------------------------------------------------
        %% DEPENDENCIES
        % EnumLengthUnits, EnumSurfaceMapMapping.
        % -----------------------------------------------------------------------------------------------------
        arguments
            options.charScenarioName (1,1) string
            options.charShapeAssetId (1,1) string
            options.charShapePath (1,1) string
            options.charShapeFormat (1,1) string
            options.enumShapeInputUnits (1,1) EnumLengthUnits
            options.charBodyFixedFrame (1,1) string
            options.charShapeSha256 (1,1) string = ""
            options.bLoadMaterials (1,1) logical = false
            options.charMaterialPath (1,1) string = ""
            options.charAppearanceProfileId (1,1) string = ""
            options.charAlbedoMapPaths (1,:) string = strings(1, 0)
            options.charNormalMapPaths (1,:) string = strings(1, 0)
            options.enumAlbedoMapping (1,1) EnumSurfaceMapMapping = EnumSurfaceMapMapping.NONE
            options.enumNormalMapping (1,1) EnumSurfaceMapMapping = EnumSurfaceMapMapping.NONE
            options.charAlbedoColorSpace (1,1) string = ""
            options.charNormalMapEncoding (1,1) string = ""
        end

        self.charScenarioName = options.charScenarioName;
        self.charShapeAssetId = options.charShapeAssetId;
        self.charShapePath = options.charShapePath;
        self.charShapeFormat = lower(options.charShapeFormat);
        self.enumShapeInputUnits = options.enumShapeInputUnits;
        self.charBodyFixedFrame = options.charBodyFixedFrame;
        self.charShapeSha256 = lower(options.charShapeSha256);
        self.bLoadMaterials = options.bLoadMaterials;
        self.charMaterialPath = options.charMaterialPath;
        self.charAppearanceProfileId = options.charAppearanceProfileId;
        self.charAlbedoMapPaths = options.charAlbedoMapPaths;
        self.charNormalMapPaths = options.charNormalMapPaths;
        self.enumAlbedoMapping = options.enumAlbedoMapping;
        self.enumNormalMapping = options.enumNormalMapping;
        self.charAlbedoColorSpace = options.charAlbedoColorSpace;
        self.charNormalMapEncoding = options.charNormalMapEncoding;
    end

    function writeSpectraQueryScene(self, charScenePath)
        %% SIGNATURE
        % self.writeSpectraQueryScene(charScenePath)
        % -----------------------------------------------------------------------------------------------------
        %% DESCRIPTION
        % Write a one-asset SPECTRA_RT prepared scene for surface queries. Surface-anchor creation requires
        % recorded source provenance, a geometry identity and a body instance; loadMeshModelWithUnits gives
        % none of these. The geometry revision is the manifest SHA-256, or the mesh file hash when the manifest
        % has none. The instance sits at the body-frame origin, so world and body frames coincide. Geometry is
        % prepared in metres. Materials and appearance maps are not loaded.
        % -----------------------------------------------------------------------------------------------------
        %% INPUT
        % charScenePath   (1,1) string  Destination YAML path.
        % -----------------------------------------------------------------------------------------------------
        %% OUTPUT
        % None. The scene file is written to charScenePath.
        % -----------------------------------------------------------------------------------------------------
        %% CHANGELOG
        % 16-11-2026  Pietro Califano, Claude Opus 5.5  First implementation.
        % -----------------------------------------------------------------------------------------------------
        %% DEPENDENCIES
        % yaml.dumpFile, ComputeFileSha256.
        % -----------------------------------------------------------------------------------------------------
        arguments
            self (1,1) CTargetAssetBundle
            charScenePath (1,1) string
        end

        % The query scene needs an OBJ shape and the body-fixed frame name.
        assert(self.charShapeFormat == "obj", 'CTargetAssetBundle:QuerySceneFormat', ...
            'SPECTRA_RT query scenes need an OBJ shape, not "%s".', self.charShapeFormat);
        assert(strlength(self.charBodyFixedFrame) > 0, 'CTargetAssetBundle:QuerySceneFrame', ...
            'SPECTRA_RT query scenes need the body-fixed frame name.');

        % Use the manifest SHA-256 as the geometry revision; hash the mesh file when the manifest has none.
        charGeometryRevision = self.charShapeSha256;
        if strlength(charGeometryRevision) == 0
            charGeometryRevision = string(ComputeFileSha256(char(self.charShapePath)));
        end

        % Describe one target asset in metres with its provenance, and place one instance at the origin.
        strIdentity = struct('asset_id', char(self.charShapeAssetId), ...
                             'geometry_revision', char(charGeometryRevision));
        strPreparation = struct('input_unit', char(string(self.enumShapeInputUnits)), 'output_unit', 'm', ...
            'frame', char(self.charBodyFixedFrame), 'record_provenance', true, 'identity', strIdentity);
        strAsset = struct('key', 'target', 'mesh_model_path', char(self.charShapePath), ...
            'preparation', strPreparation);
        strInstance = struct('key', 'target', 'asset_key', 'target', 'body_instance_id', uint64(1), ...
            'position_w', [0, 0, 0], 'quaternion_wxyz', [1, 0, 0, 0]);
        yaml.dumpFile(char(charScenePath), struct('assets', {{strAsset}}, 'instances', {{strInstance}}));
    end
end
end
