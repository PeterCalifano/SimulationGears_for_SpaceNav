classdef (Abstract) CBaseDatastruct % < matlab.mixin.Copyable
    %% DESCRIPTION
    % Base class for datastructs with import/export methods to struct, YAML, JSON and MAT files.
    % Object-to-struct exports omit Transient properties, including runtime geometry caches.
    % -------------------------------------------------------------------------------------------------------------
    %% CHANGELOG
    % 01-02-2025    Pietro Califano     First placeholder implementation
    % 13-02-2025    Pietro Califano     First implementation of save method to struct
    % 17-02-2025    Pietro Califano     Behaviour change: default is now to save object in mat file directly
    % 01-05-2025    Pietro Califano     Complete prototype implementation of methods to dump to different
    %                                   formats and recursively convert object to struct
    % 02-06-2025    Pietro Califano     Upgrade to remove empty fields when dumping to struct, json, yaml;
    %                                   fix yml dump pipeline, add warning suppression
    % 25-08-2025    Pietro Califano     [MAJOR] Implement prototype methods "from" struct and yaml.
    % 27-08-2025    Pietro Califano     Minor improvement to avoid unnecessary warning.
    % 28-09-2025    Pietro Califano     Extend functionalities to fully support static usage of the class
    % 04-10-2025    Pietro Califano     [MAJOR] Extend functionalities to support input objects and struct
    %                                   arrays for struct, json and yaml export
    % 22-12-2025    Pietro Califano     Add method to automatically hash data contents (charDataHash property) 
    % 05-01-2026    Pietro Califano     [MAJOR] Implement new methods to handle yaml files (statically),
    %                                   move assignField_ method to instance methods
    % 07-01-2026    Pietro Califano     Minor fixes before pull request
    % 29-06-2026    Pietro Califano     Harden export of non-datastruct runtime objects.
    % 07-10-2026    Pietro Califano, Codex (GPT-6)  Exclude transient runtime caches from object exports.
    % 22-12-2026  Pietro Califano, Claude (Opus 5.6)  Write JSON files without format conversion; remove
    %                                                 setDataMember, which returned no object. Load an
    %                                                 object from its own struct in strict mode.
    % -------------------------------------------------------------------------------------------------------------
    %% METHODS
    % [-]
    % -------------------------------------------------------------------------------------------------------------
    %% PROPERTIES
    % See output of properties()
    % -------------------------------------------------------------------------------------------------------------
    %% DEPENDENCIES
    % [-]
    % -------------------------------------------------------------------------------------------------------------

    properties (SetAccess = public, GetAccess = public)
        bDefaultConstructed (1,1) logical = true;
        charDataHash;
        charInstanceName;
    end

    methods (Access = public)
        % CONSTRUCTOR
        function self = CBaseDatastruct()
            arguments  
            end
        end
            
        % GETTERS
        % TODO complete implementation
        function dataValue = getDataMember(self, charMemberNames)
            arguments
                self
                charMemberNames
            end

            dataValue = cell(length(charMemberNames), 1);
            for idx = 1:length(charMemberNames)

                % TODO: check if field exists
                dataValue{idx} = self.(charMemberNames{idx});
            end
        end
        % TBD: is the method below really useful if attributes are getaccess public? I don't think so
        % function [argout] = queryDataAtID(self, ui32TimeID, charField)
        %     % TODO: method to query a field at a given time ID in time grid
        % 
        % end

        % METHODS
        % Dump "to" methods
        function strData = toStruct(self, bFlattenArrays)
            arguments
                self {mustBeA(self, "CBaseDatastruct")}
                bFlattenArrays (1,1) logical = false;
            end
            % Dump to data struct
            strData = CBaseDatastruct.toStructStatic(self, bFlattenArrays);
        end
       
        function [charYamlString] = toYaml(self, bSaveAsWrapped, bFlattenArrays)
            arguments
                self           {CBaseDatastruct.validateObjectOrStruct_(self), mustBeA(self, "CBaseDatastruct")}
                bSaveAsWrapped (1,1) {mustBeNumericOrLogical, mustBeScalarOrEmpty} = false
                bFlattenArrays (1,1) logical = false;
            end
            % Check yaml package is available
            if isempty( which('yaml.dumpFile') )
                error('YAML toolbox not found. Please install Martin Koch''s yaml and add it to your MATLAB path.');
            end

            % Determine name of saved object
            charClassName = class(self);
            charClassName = strcat("obj", charClassName);

            % Call static method implementation
            [charYamlString] = CBaseDatastruct.toYamlStatic(self, bSaveAsWrapped, bFlattenArrays, charClassName);

        end

        function [charJsonString] = toJson(self, bFlattenArrays)
            arguments
                self {mustBeA(self, "CBaseDatastruct")}
                bFlattenArrays (1,1) logical = false;
            end
            % Recursively convert to strOut first
            strData = self.toStruct(bFlattenArrays);

            % Parse to JSON
            charJsonString = jsonencode(strData, "PrettyPrint", true);
        
        end
        
        % Factory (instance) methods 
        function self = fromStruct(self, strInput, bStrictUnknown, bStrictMissing)
            %FROMSTRUCT Populate *this* instance from a struct produced by toStruct()/YAML/JSON
            % 1) If a wrapper like struct('obj<ClassName>', <payload>) is provided, unwrap.
            % 2) Validate provided fields vs class properties (public, non-hidden).
            % 3) For each provided field:
            %    - If target property is a CBaseDatastruct (or array/cell thereof), recurse.
            %    - Else, try safe casting to the existing property class (if any default set).
            % 4) For strict mode: error on unexpected fields or missing properties without defaults. The
            %    bookkeeping properties of CBaseDatastruct are not required. toStruct() leaves out empty
            %    values, so an object with an empty property of its own fails here.
            % 5) Return the populated instance.
            arguments
                self     (1,1) {mustBeA(self, "CBaseDatastruct")}
                strInput (1,1) struct
                bStrictUnknown  (1,1) logical = true
                bStrictMissing  (1,1) logical = false
            end

            % Unwrap wrapper if present: struct('obj<Class>', payload)
            strData = CBaseDatastruct.unwrapWrapper_(strInput, class(self));

            % Discover this class public properties
            objMeta = metaclass(self);
            cellPropNamesAll = {objMeta.PropertyList.Name};
            % Keep only public, non-dependent, non-constant properties
            bKeep = arrayfun(@(p) strcmp(p.GetAccess,'public') && ~p.Constant && ~p.Dependent, objMeta.PropertyList);

            cellPropNames = cellPropNamesAll(bKeep);
            % Build a set for fast membership tests
            strProvided = strData; %#ok<NASGU>
            cellProvidedNames = fieldnames(strData);

            % Strictness checks: unknown fields
            if bStrictUnknown
                cellUnknown = setdiff(cellProvidedNames, cellPropNames);
                if ~isempty(cellUnknown)
                    error('fromStruct:UnknownFields', 'Unknown fields for class %s: %s', class(self), strjoin(cellUnknown', ', '));
                end
            end

            % Assign known fields
            for idF = 1:numel(cellProvidedNames)
                charFld = cellProvidedNames{idF};
                
                if ismember(charFld, cellPropNames)
                    self = self.assignField_(charFld, strData.(charFld), bStrictUnknown);
                else
                    % Ignore silently (or warn) if non-strict
                    % warning('fromStruct:IgnoringField','Ignoring unknown field %s for class %s.', charFld, class(self));
                end
            end

            % Strictness checks: missing fields (heuristic)
            if bStrictMissing
                % Consider a property missing if it has no value and no default.
                % We detect defaults from the current instance state (post-assignment).
                cellRequiredPropNames = setdiff(cellPropNames, properties('CBaseDatastruct'), 'stable');
                for idp = 1:numel(cellRequiredPropNames)
                    charP = cellRequiredPropNames{idp};
                    if ~isprop(self, charP) 
                        continue; 
                    end 
                    % Heuristic: treat as missing if isempty and the input struct had no field for it
                    if ~isfield(strData, charP) && isempty(self.(charP))
                        error('fromStruct:MissingField','Missing required field %s for class %s.', charP, class(self));
                    end
                end
            end

            % Set as not default constructed (loaded from data)
            if isprop(self, 'bDefaultConstructed')
                self.bDefaultConstructed = false;
            end
        end

        function self = fromYaml(self, charInputYaml, bIsFile, bStrict)
            % FROMYAML Populate *this* from YAML (string or file), leveraging yaml toolbox.
            % Known limitations: 
            % 1) Cells containing vectors/matrices/arrays with rows/cols matching in size are converted to
            % single vectors/matrixs/arrays. This is because the parser cannot distinguish whether they
            % were dumped from a vector/matrix/array and loaded by yaml as cells of cells or not.
            % 2) Derived classes must have public properties to let base assign values, else must
            % reimplement assignField_ protected method.

            arguments
                self            (1,1) {mustBeA(self, "CBaseDatastruct")}
                charInputYaml   {mustBeText}
                bIsFile         logical = []   % Auto-detect if empty
                bStrict         (1,1) logical = false
            end

            % Check yaml package is available
            if isempty( which('yaml.load') ) && isempty( which('yaml.ReadYaml') )
                error('No YAML toolbox found. Please install Martin Koch''s yaml and add it to your MATLAB path.');
            end

            % Auto-detect file vs string if not specified
            if isempty(bIsFile)
                [~, ~, charExt] = fileparts(charInputYaml);

                if strcmpi(charExt, '.yml') || strcmpi(charExt, '.yaml')
                    bIsFile = true && isfile(string(charInputYaml));

                    if not(bIsFile)
                        error('Correct file extention, but MATLAB cannot find file. Please specify full path or add to path.')
                    end

                elseif isfile(string(charInputYaml))
                    error('Invalid extension %s.', charExt);
                end
            end

            if isempty(bIsFile)
                error('Automatic deduction of bIsFile failed. Cannot determine if input variable is a path or YAML string. Please specify.');
            end

            if bIsFile
                mustBeFile(string(charInputYaml));

                % Prefer yaml.loadFile if available, else fallback
                if ~isempty(which('yaml.loadFile'))
                    strParsed = yaml.loadFile(string(charInputYaml));
                else
                    % Fallback: read text, then parse
                    charText = fileread(string(charInputYaml));
                    if ~isempty(which('yaml.load'))
                        strParsed = yaml.load(charText);
                    else
                        strParsed = yaml.ReadYaml(charText); %#ok<NASGU>
                        error('fromYaml:Compat',['yaml.ReadYaml fallback not wired to struct output here. ' ...
                            'Please ensure yaml.load is available.']);
                    end
                end
            else
                % YAML content as text
                if ~isempty(which('yaml.load'))
                    strParsed = yaml.load(string(charInputYaml));
                else
                    error('fromYaml:NoLoader','yaml.load not found. Use yaml.loadFile or provide a file path.');
                end
            end

            if ~isstruct(strParsed)
                error('fromYaml:ParseError','YAML parse did not yield a struct.');
            end

            % Convert parsed to ensure no numeric vector/matrix field is a cell
            strParsed = CBaseDatastruct.ConvertCellsToMatrices_(strParsed);

            % Call method to build data from yaml-parsed struct
            self = self.fromStruct(strParsed, true, bStrict);
        end

        function self = fromJson(self, charInputJson, bIsFile, bStrict)
            %FROMJSON Populate *this* from JSON (string or file)
            arguments
                self (1,1) {mustBeA(self, "CBaseDatastruct")}
                charInputJson {mustBeText}
                bIsFile {mustBeScalarOrEmpty} = []   % Auto-detect if empty
                bStrict (1,1) logical = false
            end
            % ACHTUNG: implementation not fully tested!
            if isempty(bIsFile)
                bIsFile = isfile(string(charInputJson));
            end

            if bIsFile
                mustBeFile(string(charInputJson));
                charText = fileread(string(charInputJson));
            else
                charText = char(charInputJson);
            end

            try
                strParsed = jsondecode(charText);
            catch ME
                error('fromJson:ParseError','JSON decode failed: %s', ME.message);
            end

            if ~isstruct(strParsed)
                error('fromJson:ParseError','JSON parse did not yield a struct.');
            end

            % Call method to build data from yaml-parsed struct
            self = self.fromStruct(strParsed, bStrict);
        end

        function [self] = saveDataToFile(self, charFilename, charFormat, kwargs)
            arguments
                self            (1,:) {mustBeA(self, "CBaseDatastruct")}
                charFilename    (1,:) string {mustBeA(charFilename, ["string", "char"])} = fullfile('.', lower(string(class(self))));
                charFormat      (1,:) string {mustBeA(charFormat, ["string", "char"]), mustBeMember(charFormat, ["json", "yaml", "mat", "struct", "yml"])} = "mat"
            end
            arguments
                kwargs.bSaveAsWrapped       (1,1) logical = false;
                kwargs.bFlattenBeforeSave   (1,1) logical = false;
                kwargs.bJsonPrettyPrint     (1,1) logical = true;
            end

            % Call static implementation
            charClassName = class(self);
            CBaseDatastruct.saveDataToFileStatic(self, ...
                                            charFilename, ...
                                            charFormat, ...
                                            charClassName, ...
                                            "bFlattenBeforeSave", kwargs.bFlattenBeforeSave, ...
                                            "bSaveAsWrapped",  kwargs.bSaveAsWrapped, ...
                                            "bJsonPrettyPrint", kwargs.bJsonPrettyPrint);
        end

        function [self, charDataHash] = generateDataHash(self)
            arguments
                self (1,1) {mustBeA(self, "CBaseDatastruct")}
            end
            % Update the charDataHash property with the current data hash
            charDataHash = CBaseDatastruct.GenerateHashFromDatastruct(self);
            self.charDataHash = charDataHash;
        end
    end

    methods (Access = protected)
        % function self_copy = copyElement(self)
        % 
        %     % Shallow copy via superclass (alloc new instance + assign props)
        %     self_copy = copyElement@matlab.mixin.Copyable(self);
        % 
        %     if class(self) == "CBaseDatastruct"
        %         return
        %     end
        % 
        %     % Deep-copy for nested Copyables
        %     props = properties(self);
        % 
        %     for id = 1:numel(props)
        %         objProp = props{id};
        % 
        %         objValue_ = self.(objProp);
        % 
        %         % Skip empty
        %         if isempty(objValue_)
        %             continue; 
        %         end
        % 
        %         % If property is a Copyable handle, copy it
        %         if isa(objValue_, 'matlab.mixin.Copyable')
        %             self_copy.(objProp) = copy(objValue_);
        % 
        %             % If it is an array/cell of Copyables
        %         elseif iscell(objValue_)
        %             self_copy.(objProp) = deepCopyCell(objValue_);
        % 
        %         elseif isobject(objValue_) && all(arrayfun(@(x) isa(x,'matlab.mixin.Copyable'), objValue_(:)))
        %             self_copy.(objProp) = arrayfun(@(x) copy(x), objValue_);
        % 
        %             % Otherwise leave as-is (value types, non-copyable handles, etc.)
        %         end
        %     end
        % 
        %     function new_cell = deepCopyCell(old_cell)
        %         new_cell = old_cell;
        %         for k = 1:numel(old_cell)
        %             vk = old_cell{k};
        %             if isa(vk, 'matlab.mixin.Copyable')
        %                 new_cell{k} = copy(vk);
        %             elseif iscell(vk)
        %                 new_cell{k} = deepCopyCell(vk);
        %             else
        %                 new_cell{k} = vk;
        %             end
        %         end
        %     end
        % end
    end

    %% Static methods
    methods (Static, Access = public)
        function charDataHash = GenerateHashFromDatastruct(objDatastruct)
            arguments
                objDatastruct {mustBeA(objDatastruct, "CBaseDatastruct")}
            end

            % Generate a hash from the datastruct content
            strStruct = CBaseDatastruct.toStructStatic(objDatastruct, false);

            try
                % Try to use datahash package
                charDataHash = DataHash(strStruct);
            catch ME
                warning('GenerateHashFromDatastruct:HashError', 'Error generating hash from datastruct: %s', ME.getReport());
                charDataHash = '';
            end

        end
        function strOutputData = FlattenArrayInStruct(strInputData)
            arguments
                strInputData (1,1) struct
            end
            % FlattenArrayInStruct
            % Flatten arrays in a struct recursively.
            % - Non-vectors -> flattened in column-major order, returned as row.
            % - Column vectors -> returned as row.
            % - Row vectors -> unchanged.
            % - Scalars -> unchanged shape (1x1).
            % - Applies to numeric, logical, char, string, datetime, duration, categorical.
            % - Recurse into structs and cells. Leaves tables/timetables unchanged.

            % Flatten all fields
            strOutputData = strInputData; % Initialize struct fields

            % TODO handle recursion
            strOutputData = CBaseDatastruct.FlattenValue_(strOutputData);

        end

        %%% Static methods implementations
        function strParsedNoCell = ConvertCellsToMatrices_(strParsed)
            arguments
                strParsed (1,1) {CBaseDatastruct.validateObjectOrStruct_(strParsed)}
            end

            % Initialize output
            strParsedNoCell = strParsed;

            % Process struct
            cellFieldnames = fieldnames(strParsed);

            for idF = 1:length(cellFieldnames)
                charFieldName = cellFieldnames{idF};

                varFieldVal = strParsed.(charFieldName);

                if isstruct(varFieldVal)
                    % Recursive call for struct
                    strParsedNoCell.(charFieldName) = CBaseDatastruct.ConvertCellsToMatrices_(varFieldVal);

                elseif iscell(varFieldVal)
                    % Handle cell field recursively
                    % try
                        % Attempt to convert to numeric value first
                        % if all(cellfun(@(x) isnumeric(x) || islogical(x), varFieldVal(:)))
                        %     % Flatten nested 1xN cells of numeric/logical into matrix if dimensions align
                        %     % Example: {{1,2,3},{4,5,6}} → [1 2 3; 4 5 6]
                        %     varTmpMat = cellfun(@(x) double(x), varFieldVal);
                        % 
                        %     if isvector(varTmpMat)
                        %         % Assign and continue
                        %         strParsedNoCell.(charFieldName) = varTmpMat;
                        %         continue;
                        %     end
                        % 
                        % elseif all(cellfun(@(x) iscell(x), varFieldVal))
                        %     % Check aligning dimensions, if matching, build matrix
                        %     cellTmpInternalProcessed = CBaseDatastruct.handleCellElement_(varFieldVal);
                        % 
                        % end

                    % Recurse into each cell element, then try to collapse
                    strParsedNoCell.(charFieldName) = CBaseDatastruct.handleCellElement_(varFieldVal);
                    
                    % catch
                    %     % If conversion fails, keep original
                    %     strParsedNoCell.(charFieldName) = varFieldVal;
                    % end
                else
                    % Primitive: assign directly
                    strParsedNoCell.(charFieldName) = varFieldVal;
                end
            end % Endfor on fields
        end

        function strOutputData = toStructStatic(objDatastruct, bFlattenArrays)
            %% SIGNATURE
            % strOutputData = CBaseDatastruct.toStructStatic(objDatastruct, bFlattenArrays)
            % -------------------------------------------------------------------------------------------------------------
            %% DESCRIPTION
            % Recursively export objects or structs, removing empty fields and sorting keys.
            % Exclude Transient object properties before flattening or recursive conversion.
            % Struct inputs retain their fields because they have no property metadata.
            % -------------------------------------------------------------------------------------------------------------
            %% INPUT
            % objDatastruct   Column array of objects or structs to export.
            % bFlattenArrays  Apply the existing array-flattening policy; default false.
            % -------------------------------------------------------------------------------------------------------------
            %% OUTPUT
            % strOutputData   Row struct array; empty when the input is empty.
            % -------------------------------------------------------------------------------------------------------------
            %% CHANGELOG
            % 07-10-2026  Pietro Califano, Codex (GPT-6)  Exclude transient runtime properties.
            % -------------------------------------------------------------------------------------------------------------
            %% DEPENDENCIES
            % FlattenArrayInStruct, CleanAndSortStructFields, convertValue_.
            % -------------------------------------------------------------------------------------------------------------
            arguments (Input)
                objDatastruct (:, 1) {CBaseDatastruct.validateObjectOrStruct_(objDatastruct)}
                bFlattenArrays (1, 1) logical = false;
            end

            arguments (Output)
                strOutputData (1, :) struct
            end

            % Restore the caller's warning state after MATLAB's shallow object cast.
            strWarningState = warning('off', 'MATLAB:structOnObject');
            objCleanupHandle = onCleanup(@() warning(strWarningState.state, ...
                                                    'MATLAB:structOnObject')); %#ok<NASGU>

            % Normalize to struct array elementwise
            dInstanceCount = numel(objDatastruct);
            strOutputData = struct.empty(1, 0);

            if dInstanceCount == 0
                warning('toStructStatic called with an empty array.');
                return
            end

            % Loop over structured array entries
            for dInstanceId = 1:dInstanceCount

                % Do shallow conversion to struct first
                if isstruct(objDatastruct)
                    strTmp_ = objDatastruct(dInstanceId);
                else
                    strTmp_ = struct(objDatastruct(dInstanceId));

                    % MATLAB's struct cast includes private and transient properties.
                    objMetadata = metaclass(objDatastruct(dInstanceId));
                    bTransient = [objMetadata.PropertyList.Transient];
                    cellTransient = {objMetadata.PropertyList(bTransient).Name};
                    cellTransient = intersect(cellTransient, fieldnames(strTmp_));
                    if ~isempty(cellTransient)
                        strTmp_ = rmfield(strTmp_, cellTransient);
                    end
                end

                % Perform flattening of array fields if required
                if bFlattenArrays
                    strTmp_ = CBaseDatastruct.FlattenArrayInStruct(strTmp_);
                end

                % Recursively convert any nested object/cell/struct
                cellFieldNames = fieldnames(strTmp_);

                for dFieldId = 1:numel(cellFieldNames)
                    charFieldName = cellFieldNames{dFieldId};
                    strTmp_.(charFieldName) = ...
                        CBaseDatastruct.convertValue_(strTmp_.(charFieldName));
                end

                % Remove bDefaultConstructedField if existing
                if isfield(strTmp_, "bDefaultConstructed")
                    strTmp_ = rmfield(strTmp_, "bDefaultConstructed");
                end

                % Remove empty fields and order struct, assign to out
                strTmp_ = CBaseDatastruct.CleanAndSortStructFields(strTmp_);

                if isempty(strOutputData)
                    % Keep one row so JSON/YAML arrays have predictable ordering.
                    strOutputData = repmat(strTmp_, 1, dInstanceCount);
                else
                    strOutputData(dInstanceId) = strTmp_;
                end
            end
        end

        function varOutVal = formatDataForYml(varInVal)
            %FORMATDATAFORYML Convert MATLAB data to a YAML-friendly orientation.
            %
            % Rules:
            % - Non-struct and non-numeric/logical values (e.g., char, string, objects): passthrough
            % - struct (including struct arrays): recurse on fields, preserving the struct array shape
            % - cell: recurse on elements with ndims > 2, otherwise passthrough
            % - numeric/logical scalar: passthrough
            % - numeric/logical vectors and 2D matrices (ndims <= 2): passthrough, no transposition
            % - 3D tensor MxNxP: permute to PxMxN
            % - otherwise: error (ndims > 3)

            arguments
                varInVal % Any size, keep input
            end

            % If is cell, index each entry then recurse
            if iscell(varInVal)
                varOutVal = varInVal;
                for idE = 1:numel(varInVal)
                    ui32NumDims = ndims(varInVal{idE});
                    if ui32NumDims > 2 % Only process tensors with > 2 dimensions
                        varOutVal{idE} = CBaseDatastruct.formatDataForYml(varInVal{idE});
                    end
                end
                return
            end

            % Struct: go through fields
            if isstruct(varInVal)
                varOutVal = varInVal; % Preserve size of struct array
                
                for idElem = 1:numel(varInVal)

                    strTmp = varInVal(idElem);
                    charFieldNames = fieldnames(strTmp);
                    
                    for idField = 1:numel(charFieldNames)
                        charFieldName = charFieldNames{idField};
                        % Recursive call
                        strTmp.(charFieldName) = CBaseDatastruct.formatDataForYml(strTmp.(charFieldName));
                    end
                    
                    varOutVal(idElem) = strTmp;
                end
                
                return;
            end

            % Passthrough for non array things (cell, char/string, objects, etc.)
            if ~(isnumeric(varInVal) || islogical(varInVal))
                varOutVal = varInVal;
                return;
            end

            % Scalar numeric/logical and arrays handling
            if isscalar(varInVal) || isvector(varInVal) || ismatrix(varInVal)
                varOutVal = varInVal;
                return;
            end

            % Determine if matrix or 3D tensor
            ui32NumDims = ndims(varInVal);

            if ui32NumDims == 3
                % Tensor MxNxP -> PxMxN
                varOutVal = permute(varInVal, [3, 1, 2]);
                return;
            end

            error("formatDataForYml:UnsupportedNDims", ...
                "Unsupported array with ndims=%d. Only scalars, vectors, 2D matrices, and 3D tensors are supported.", ui32NumDims);
        end

        function [charYamlString] = toYamlStatic(objDatastruct, bSaveAsWrapped, bFlattenArrays, charDataName)
            arguments
                objDatastruct  {CBaseDatastruct.validateObjectOrStruct_(objDatastruct)}
                bSaveAsWrapped (1,1) {mustBeNumericOrLogical, mustBeScalarOrEmpty} = false
                bFlattenArrays (1,1) logical = false;
                charDataName   {mustBeText} = "varDatastruct";
            end
            % Check yaml package is available
            if isempty( which('yaml.dumpFile') )
                error('YAML toolbox not found. Please install Martin Koch''s yaml and add it to your MATLAB path.');
            end

            if bSaveAsWrapped
                % Recursively convert to strOut first
                strTmp.(charDataName) = CBaseDatastruct.toStructStatic(objDatastruct, bFlattenArrays);
            else
                strTmp = CBaseDatastruct.toStructStatic(objDatastruct, bFlattenArrays);
            end

            % Ensure to get the snakeyaml jar
            CBaseDatastruct.loadSnakeYaml();
            
            % Preprocess matrices and tensors to ensure proper formatting
            strTmp = CBaseDatastruct.formatDataForYml(strTmp);

            % Emit a YAML string
            charYamlString = yaml.dump(strTmp, "auto");
        end

        function [charSnakeYamlFilePath] = loadSnakeYaml()

            charYamlLibPath = which("yaml.dump");
            assert(not(isempty(charYamlLibPath)), 'ERROR: yaml package not found. Please install it from community packages.');
            charYamlLibPath = fileparts(charYamlLibPath);
            mustBeFolder(charYamlLibPath);

            charSnakeYamlFilePath = fullfile(charYamlLibPath, 'snakeyaml', 'snakeyaml-1.30.jar');

            if ~ismember(charSnakeYamlFilePath, javaclasspath('-dynamic'))
                javaaddpath(charSnakeYamlFilePath);
            end

            import org.yaml.snakeyaml.*;
        end

        function [charJsonString] = toJsonStatic(objDatastruct, bFlattenArrays, bPrettyPrint)
            arguments
                objDatastruct {CBaseDatastruct.validateObjectOrStruct_(objDatastruct)}
                bFlattenArrays (1,1) logical = false;
                bPrettyPrint   (1,1) logical = true;
            end

            % Recursively convert to strOut first
            strData = CBaseDatastruct.toStructStatic(objDatastruct, bFlattenArrays);

            % Parse to JSON
            charJsonString = jsonencode(strData, "PrettyPrint", bPrettyPrint);
        end

        %%% Struct handling functionalities
        function strOutputStruct = CleanAndSortStructFields(strInputStruct)
            %CLEANSORTSTRUCTFIELDS Recursively remove empty fields from a struct and sort fields
            %   strOutputStruct = CLEANSORTSTRUCTFIELDS(strInputStruct) takes a struct strInputStruct
            %   (possibly nested) and returns strOutputStruct where any field whose value is empty is removed.
            %   All nested structs are cleaned recursively, and their fields are sorted alphabetically.

            arguments
                strInputStruct (1,:) {CBaseDatastruct.validateObjectOrStruct_(strInputStruct)}   % Input struct to clean and sort
            end

            % Initialize output as a copy of the input
            strOutputStruct = strInputStruct;

            % Retrieve all field names (cell array of char)
            cellFieldNames = fieldnames(strInputStruct);

            % Loop through each field using a index
            for dIdx = 1:numel(cellFieldNames)
                charFieldName = cellFieldNames{dIdx};
                bEmpty = false(1, numel(strInputStruct));  % Track empties for this field

                % Generalized struct array handling
                for idS = 1:numel(strInputStruct)
                    varTmpFieldValue   = strInputStruct(idS).(charFieldName);

                    if isstruct(varTmpFieldValue)
                        % Recursive cleaning for nested struct
                        strCleanedStruct = CBaseDatastruct.CleanAndSortStructFields(varTmpFieldValue);

                        % Remove field if nested struct is empty
                        if isempty(fieldnames(strCleanedStruct))
                            % Keep struct schema, mark empty
                            strOutputStruct(idS).(charFieldName) = [];
                            bEmpty(idS) = true;
                        else
                            strOutputStruct(idS).(charFieldName) = strCleanedStruct;
                        end

                    elseif isempty(varTmpFieldValue)
                        % Remove field if its value is empty
                        strOutputStruct(idS).(charFieldName) = [];
                        bEmpty(idS) = true;
                    end
                    
                end

                % If ALL elements are empty for this field, remove it once, uniformly
                if all(bEmpty)
                    strOutputStruct = rmfield(strOutputStruct, charFieldName);
                end

            end

            % After cleaning, sort remaining fields alphabetically
            if ~isempty(strOutputStruct) && isstruct(strOutputStruct)
                try
                    % Use MATLAB's built-in orderfields (R2017b+)
                    strOutputStruct = orderfields(strOutputStruct);
                catch
                    % Fallback for older MATLAB versions
                    cellSortedFieldNames = sort(fieldnames(strOutputStruct));
                    strReorderedStruct  = struct();
                    for dIdx2 = 1:numel(cellSortedFieldNames)
                        charSortedName = cellSortedFieldNames{dIdx2};
                        strReorderedStruct.(charSortedName) = strOutputStruct.(charSortedName);
                    end
                    strOutputStruct = strReorderedStruct;
                end
            end
        end

        %%% Static method to save data (from input object or struct) TODO
        function [objDatastruct] = saveDataToFileStatic(objDatastruct, charFilename, charFormat, charClassName, kwargs)
            arguments
                objDatastruct   (1,:) {CBaseDatastruct.validateObjectOrStruct_(objDatastruct)}
                charFilename    (1,:) string {mustBeA(charFilename, ["string", "char"])} = fullfile('.', lower(string(class(objDatastruct))));
                charFormat      (1,:) string {mustBeA(charFormat, ["string", "char"]), mustBeMember(charFormat, ["json", "yaml", "mat", "struct", "yml"])} = "mat"
                charClassName   (1,:) char {mustBeText} = "varDatastruct"
            end
            arguments
                kwargs.bSaveAsWrapped       (1,1) logical = false;
                kwargs.bFlattenBeforeSave   (1,1) logical = false;
                kwargs.bJsonPrettyPrint     (1,1) logical = true;
            end

            if charFormat == "yml"
                charFormat = "yaml"; % To allow both formats
            end

            % Ensure name is a valid matlab name
            charClassName = matlab.lang.makeValidName(charClassName);
            charInstanceSaveName = strcat("obj", charClassName);

            % Object saving method
            fprintf("\nSaving datastruct to file %s in format %s...\n", charFilename, charFormat);

            [charRootFolder, charFilename_, charFileExt] = fileparts(charFilename);

            % Handle arrays of objects
            if not(isfolder(charRootFolder))
                mkdir(charRootFolder)
            end

            if strcmpi(charRootFolder, '')
                charRootFolder = '.';
                charFilename = fullfile( charRootFolder, strcat(charFilename_, charFileExt) );
            end

            % Save according to requested format
            switch charFormat

                case "mat"
                    if isempty(charFileExt) || strcmpi(charFileExt, "")
                        charFilename = strcat(charFilename, '.mat');
                    end

                    strTmp.(charInstanceSaveName) = objDatastruct;
                    save(charFilename, "-struct", "strTmp"); % Save content of strTmp

                case "struct"
                    if isempty(charFileExt) || strcmpi(charFileExt, "")
                        charFilename = strcat(charFilename, '.mat');
                    end
                    warning(['This may be a lossy saving, as all properties that contain objects may be lost ' ...
                        'if cannot be converted to struct. Prefer using .mat format directly if possible.'])

                    strData = CBaseDatastruct.toStructStatic(objDatastruct, kwargs.bFlattenBeforeSave);

                    strTmp.(charInstanceSaveName) = strData;
                    save(charFilename, "-struct", "strTmp"); % Save content of strTmp

                case "yaml"
                    if isempty(charFileExt) || strcmpi(charFileExt, "")
                        charFilename = strcat(charFilename, '.yml');
                    end

                    % Check yaml package is available
                    if isempty( which('yaml.dumpFile') )
                        error('YAML toolbox not found. Please install Martin Koch''s yaml and add it to your MATLAB path.');
                    end

                    charYamlParsed = CBaseDatastruct.toYamlStatic(objDatastruct, ...
                                                                kwargs.bSaveAsWrapped, ...
                                                                kwargs.bFlattenBeforeSave, ...
                                                                charClassName);

                    % Write file to disk
                    fileID = fopen(charFilename, 'w');
                    fwrite(fileID, charYamlParsed, 'char');
                    fclose(fileID);

                case "json"
                    if isempty(charFileExt) || strcmpi(charFileExt, "") || strcmpi(charFileExt, ".cfg")
                        charFilename = strcat(charFilename, '.json');
                    end

                    charJsonParsed = CBaseDatastruct.toJsonStatic(objDatastruct, kwargs.bFlattenBeforeSave, kwargs.bJsonPrettyPrint);

                    % Write to file
                    fileID = fopen(charFilename, 'w');
                    fprintf(fileID, '%s', charJsonParsed);
                    fclose(fileID);

                otherwise
                    error('Invalid selected format.')

            end

            fprintf(" DONE.\n");

        end
      
        function objDatastruct = fromStructStatic(strDatastruct, charTargetDatastruct, bStrictUnknown, bStrictMissing)
            %FROMSTRUCTSTATIC Build a datastruct instance from a struct payload.
            arguments (Input)
                strDatastruct (1,1) struct
                charTargetDatastruct (1,:) {mustBeA(charTargetDatastruct, ["string", "char", "CBaseDatastruct"])} = ""
                bStrictUnknown (1,1) logical = true
                bStrictMissing (1,1) logical = false
            end
            arguments (Output)
                objDatastruct (1,1) {mustBeA(objDatastruct, 'CBaseDatastruct')}
            end

            % Select build target: existing instance or class name.
            if isa(charTargetDatastruct, "CBaseDatastruct")
                objDatastruct = charTargetDatastruct;
            else
                charTargetClassName = char(string(charTargetDatastruct));

                % Optional inference from wrapped payload: struct('obj<ClassName>', payload)
                if isempty(strtrim(charTargetClassName))
                    cellFields_ = fieldnames(strDatastruct);
                    if isscalar(cellFields_)
                        charOnlyField_ = cellFields_{1};
                        if startsWith(charOnlyField_, "obj")
                            charInferredClass_ = char(extractAfter(string(charOnlyField_), "obj"));
                            if ~isempty(strtrim(charInferredClass_))
                                charTargetClassName = charInferredClass_;
                            end
                        end
                    end
                end

                if isempty(strtrim(charTargetClassName))
                    error("fromStructStatic:MissingTargetClass", ...
                        "Target class is empty. Provide class name or a wrapper key of form obj<ClassName>.");
                end

                objDatastruct = CBaseDatastruct.getDefaultInstance(charTargetClassName);
            end

            % Delegate recursive assignment/type handling to instance method.
            objDatastruct = objDatastruct.fromStruct(strDatastruct, bStrictUnknown, bStrictMissing);
        end

        function objInstance = getDefaultInstance(charClassName)
            arguments
                charClassName (1,:) char = ""
            end
            % Static function based on Visitor design pattern

            try
                % hDefaultConstructor = str2func(strcat(charClassName, '()'));
                objInstance = feval(charClassName);
                mustBeA(objInstance, charClassName);
            catch ME
                error(['You called getDefaultInstance of the base class with a class that is not default constructible. ' ...
                    'Please either implement the method or make the class constructible without inputs. Error message: %s'], ME.getReport());
            end
        end

        function objInstance = fromYamlStatic(thisClass, charInputYaml, bIsFile, bStrict)
            arguments
                thisClass     (1,:) {mustBeA(thisClass, ["string", "char", "CBaseDatastruct"])}
                charInputYaml (1,:) char {mustBeText} % Either yaml string or path to yaml file
                bIsFile         logical = []   % Auto-detect if empty
                bStrict         (1,1) logical = false
            end
            % Static function based on Visitor design pattern

            % error(['Not implemented yet: note that this is more difficult than dumping. ' ...
            %     'One has to first build the specific class, which means it must be somehow empty constructable.' ...
            %     'This is not enforceable easily. Otherwise, another option is to force each derived class to implement the method.'])

            %% Function code
            if isa(thisClass, "CBaseDatastruct") && ismethod(thisClass, "getDefaultInstance")
                % Construct a default instance
                objInstance = thisClass.getDefaultInstance();
            else
                % Attempt to construct a default instance using base class method
                objInstance = CBaseDatastruct.getDefaultInstance(thisClass);  
            end

            % Call implementation on instance
            objInstance = objInstance.fromYaml(charInputYaml, bIsFile, bStrict);
        end

        function [] = fromJsonStatic(charInputFile)
            arguments
                charInputFile % either json string or path to json file
            end
            % TODO, use JSON (MATLAB)
        end

        % TODO with protobuf or msgpack
        function [] = serialize()
            error('Not implemented yet.')
        end

        function [] = deserialize()
            error('Not implemented yet.')
        end
   
    end

    methods (Access = protected)
        function self = assignField_(self, charField, varValueIn, bStrict)
            %ASSIGNFIELD_ Assign one property with type-aware recursion/casting
            % Implementation:
            % 1) Inspect current property default/type via meta.Property and runtime value.
            % 2) If target is a CBaseDatastruct (single, array, or in cell), recurse building objects.
            % 3) Else if numeric/logical/char/string, attempt safe cast to existing class.
            % 4) Else assign verbatim.
            arguments
                self
                charField   (1,:) char
                varValueIn
                bStrict     (1,1) logical = false
            end

            % If the property does not exist (possible non-strict), skip
            if ~isprop(self, charField)
                return;
            end

            % Inspect meta
            objMeta = metaclass(self);
            idx = find(strcmp({objMeta.PropertyList.Name}, charField), 1, 'first');
            % objMetaProperties = objMeta.PropertyList(idx);

            % Determine target class expectation from current value (default)
            hasDefault = false;
            charDefaultClass = '';
            try
                currVal = self.(charField);
                if ~isempty(currVal)
                    hasDefault = true; charDefaultClass = class(currVal);
                end
            catch
                currVal = [];
            end

            % Helper to check subclass-of CBaseDatastruct
            isCBaseSubclass = @(cls) ~isempty(cls) && exist(cls,'class')==8 && any(strcmp(superclasses(cls), 'CBaseDatastruct'));

            % Case A: struct destined to a CBaseDatastruct-like property
            if isstruct(varValueIn)
                % If default value is a CBaseDatastruct, use its class to build
                if hasDefault && isCBaseSubclass(charDefaultClass)
                    newObj = feval(charDefaultClass);
                    newObj = newObj.fromStruct(varValueIn, bStrict);
                    self.(charField) = newObj;
                    return;
                end

                % If no default class info, but property name hints a class? Not reliable.
                % Try soft match if the struct is wrapped (obj<Class>)
                valueMaybeUnwrapped = CBaseDatastruct.unwrapWrapper_(varValueIn, ''); %#ok<NASGU>
                % Without schema knowledge, assign struct as-is.
                self.(charField) = varValueIn;
                return;
            end

            % Case B: struct array -> object array or struct array assignment
            if isstruct(varValueIn) && numel(varValueIn) > 1
                if hasDefault && isCBaseSubclass(charDefaultClass)
                    arr = arrayfun(@(s) feval(charDefaultClass).fromStruct(s, bStrict), varValueIn, 'UniformOutput', false);
                    % Convert to homogeneous array if possible
                    try
                        self.(charField) = reshape([arr{:}], size(varValueIn));
                    catch
                        self.(charField) = arr; % fallback to cell array
                    end
                else
                    self.(charField) = varValueIn; % keep as struct array
                end
                return;
            end

            % Case C: cell containing structs/objects -> recurse per element
            if iscell(varValueIn)
                cellIn = varValueIn;
                if hasDefault && isCBaseSubclass(charDefaultClass)
                    % Expecting cell of objects; map structs to objects of that class
                    cellOut = cell(size(cellIn));
                    for k = 1:numel(cellIn)
                        vk = cellIn{k};
                        if isstruct(vk)
                            cellOut{k} = feval(charDefaultClass).fromStruct(vk, bStrict);
                        else
                            cellOut{k} = vk; % accept already-built object or scalar
                        end
                    end
                    self.(charField) = cellOut;
                else
                    % Generic cell: just recurse lightly over structs
                    cellOut = cell(size(cellIn));
                    for k = 1:numel(cellIn)
                        % vk = cellIn{k};
                        % if isstruct(vk)
                        cellOut{k} = cellIn{k};
                        % else
                        %     cellOut{k} = vk;
                        % end
                    end
                    self.(charField) = cellOut;
                end
                return;
            end

            % Case D: primitive types — try safe cast to default class if present
            if hasDefault && ~isempty(charDefaultClass)
                try
                    switch charDefaultClass
                        case {'double','single','uint8','uint16','uint32','uint64','int8','int16','int32','int64'}
                            self.(charField) = cast(varValueIn, charDefaultClass);
                            return;
                        case {'logical'}
                            self.(charField) = logical(varValueIn);
                            return;
                        case {'string'}
                            self.(charField) = string(varValueIn);
                            return;
                        case {'char'}
                            if isstring(varValueIn)
                                varValueIn = char(varValueIn); 
                            end
                            self.(charField) = char(varValueIn);
                            return;
                        otherwise
                            % If default is an object (non-CBaseDatastruct), accept as-is if compatible
                            if isa(varValueIn, charDefaultClass)
                                self.(charField) = varValueIn; 
                                return;
                            end
                    end
                catch ME
                    if bStrict
                        rethrow(ME);
                    else
                        % fallthrough to plain assignment
                    end
                end
            end

            % Default: assign verbatim
            self.(charField) = varValueIn;
        end

    end

    methods (Static, Access = private)

        function varOut = FlattenValue_(varInput)
            arguments
                varInput
            end
            % Local helper function for flattening of arrays
            if isstruct(varInput)
                % Handle struct arrays elementwise
                varOut = varInput;

                for idK = 1:numel(varInput)
                    cellFields = fieldnames(varInput(idK));

                    for idF = 1:numel(cellFields)
                        charField_ = cellFields{idF};
                        varOut(idK).(charField_) = CBaseDatastruct.FlattenValue_(varInput(idK).(charField_));
                    end
                end

                return

            elseif iscell(varInput)
                % Handle cell object
                varOut = cell(size(varInput));

                for idK = 1:numel(varInput)
                    varOut{idK} = CBaseDatastruct.FlattenValue_(varInput{idK});
                end

                return

            elseif istable(varInput) || isa(varInput,'timetable') || isa(varInput,'containers.Map') || isobject(varInput)
                % Leave tables/timetables/containers.Map and objects as-is
                varOut = varInput;
                return


            elseif isnumeric(varInput) || islogical(varInput)
                % Arrays to flatten: numeric, logical, char, string, datetime, duration, categorical
                % MATLAB linear indexing is column-major; reshape(1,[]) preserves that order and yields a row.

                try
                    dArraySize = size(varInput);
                    if isnumeric(varInput) || ~ismatrix(varInput) || (islogical(varInput) && numel(dArraySize) > 1)
                        if numel(dArraySize) > 2
                            % Collapse first 2 dims, preserve others
                            varOut = reshape(varInput, [prod(dArraySize(1:2)), dArraySize(3:end)]);
                        else
                            % For vectors/matrices: force row
                            varOut = reshape(varInput, 1, []);
                        end
                    else
                        varOut = varInput;
                    end
                catch
                    % Fallback for edge cases (e.g., empty size handling on some types)
                    varOut = transpose(varInput(:));
                end
                return

            end

            % Default: pass through
            varOut = varInput;

        end

        function varOut = handleCellElement_(varIn)
            arguments
                varIn
            end

            %HANDLECELLELEMENT_ Helper for ConvertCellsToMatrices_
            % Recursively normalize cells that come from YAML lists into
            % numeric matrices/vectors/tensors when possible.
            if isstruct(varIn)
                varOut = CBaseDatastruct.ConvertCellsToMatrices_(varIn);
                return;
            end

            if ~iscell(varIn)
                % Base case: primitive / already-normalized value
                varOut = varIn;
                return;
            end

            % 1) Recurse element-wise first
            cellRec = cellfun(@(y) CBaseDatastruct.handleCellElement_(y), varIn, 'UniformOutput', false);

            % 2) Struct cells -> struct array if schema matches
            if ~isempty(cellRec) && all(cellfun(@isstruct, cellRec(:)))
                try
                    varOut = reshape([cellRec{:}], size(cellRec));
                    return;
                catch
                    % fall through and keep as cell if concatenation fails
                end
            end

            % 3) All strings/chars -> string array
            if ~isempty(cellRec) && all(cellfun(@(y) isstring(y) || ischar(y), cellRec(:)))
                try
                    varOut = string(cellRec);
                    return;
                catch
                    % keep as cell if shapes disagree
                end
            end

            % 4) All numeric/logical -> attempt dense conversions
            isNumLike = @(y) (isnumeric(y) || islogical(y));
            if ~isempty(cellRec) && all(cellfun(isNumLike, cellRec(:)))
                % 4.a scalars -> cell2mat directly
                if all(cellfun(@isscalar, cellRec(:)))
                    try
                        varOut = cell2mat(cellRec);
                        varOut = reshape(varOut, size(cellRec));
                        return;
                    catch
                        % Class mismatch: cast to double then cell2mat
                        cellCast = cellfun(@double, cellRec, 'UniformOutput', false);
                        varOut = cell2mat(cellCast);
                        return;
                    end
                end

                % 4.b vectors with identical length -> stack into 2-D
                if all(cellfun(@isvector, cellRec(:)))
                    ui32Lengths = cellfun(@numel, cellRec(:));
                    if isscalar(unique(ui32Lengths))
                        % Choose orientation based on first element
                        varFirst = cellRec{1};

                        if isrow(varFirst)
                            % Row vectors -> rows stacked (M x N)
                            varOut = vertcat(cellRec{:});
                        else
                            % Column vectors -> columns stacked (N x M)
                            varOut = horzcat(cellRec{:});
                        end
                        return;
                    end
                end

                % 4.c 2-D matrices with identical size -> 3-D tensor cat along 3rd dim
                bIsMatrix2D = @(y) isnumeric(y) && ismatrix(y);
                if all(cellfun(bIsMatrix2D, cellRec(:)))
                    ui32Size1 = size(cellRec{1});
                    bHasSameSize = all(cellfun(@(y) isequal(size(y), ui32Size1), cellRec(:)));
                    
                    if bHasSameSize
                        try
                            varOut = cat(3, cellRec{:});
                            return;
                        catch
                            % As a fallback, preallocate then assign
                            varOut = zeros([ui32Size1 numel(cellRec)], 'like', cellRec{1});
                            for idk = 1:numel(cellRec)
                                varOut(:,:,idk) = cellRec{idk};
                            end
                            return;
                        end
                    end
                end

            end

            % 5) If none of the above patterns matched, keep as (normalized) cell
            varOut = cellRec;
        end

        function outValue = convertValue_(inVal)
            % Private helper function to recurse fields when converting objects.
            if isenum(inVal)
                % Handle enumeration classes by conversion to strings.
                outValue = string(inVal);
                return;
            end

            if isa(inVal, "CBaseDatastruct")
                % Only CBaseDatastruct-derived objects own the recursive export contract.
                if isempty(inVal)
                    outValue = [];

                elseif numel(inVal) > 1
                    tmpConvertedArray = arrayfun(@(out) out.toStruct(), inVal);
                    outValue = reshape(tmpConvertedArray, size(inVal));

                else
                    outValue = inVal.toStruct();
                end

                return;
            end

            if istable(inVal) || isa(inVal, 'timetable') || isa(inVal, 'containers.Map') || (isobject(inVal) && not(isstring(inVal)))
                % Runtime payloads are intentionally omitted from struct/YAML export.
                outValue = [];
                return;
            end

            if iscell(inVal)
                % Recurse on CELLS
                outValue = cellfun(@CBaseDatastruct.convertValue_, inVal, 'UniformOutput', false);
 
            elseif isstruct(inVal)
                % Recurse on STRUCTS
                subflds = fieldnames(inVal);

                for idj = 1:numel(subflds)
                    charFieldName = subflds{idj};

                    if isscalar(inVal)
                        inVal.(charFieldName) = CBaseDatastruct.convertValue_(inVal.(charFieldName));
                    else
                        for idS = 1:numel(inVal)
                            inVal(idS).(charFieldName) = CBaseDatastruct.convertValue_(inVal(idS).(charFieldName));
                        end
                    end
                end

                outValue = inVal;
            else
                % EVERYTHING ELSE (numeric, char, etc) --> do nothing
                outValue = inVal;
            end
        end

        function strUnwrappedField = unwrapWrapper_(strValueIn, charTargetClass)
            %UNWRAPWRAPPER_ If top-level struct is like struct('obj<Class>', payload), unwrap it.
            arguments
                strValueIn (1,1) struct
                charTargetClass (1,:) char
            end

            if isscalar(fieldnames(strValueIn))

                charFld = fieldnames(strValueIn); charFld = charFld{1};
                charExpected = strcat('obj', charTargetClass);

                if strcmp(charFld, charExpected)
                    strUnwrappedField = strValueIn.(charFld);
                    if ~isstruct(strUnwrappedField)
                        error('unwrapWrapper_:PayloadType', 'Wrapper field %s must contain a struct.', charFld);
                    end
                    return;
                end
            end

            strUnwrappedField = strValueIn;
        end

        function validateObjectOrStruct_(objDatastruct)
            if not(isstruct(objDatastruct) || isa(objDatastruct, "CBaseDatastruct"))
                error("CBaseDatastruct:InvalidRootType", ...
                    "CBaseDatastruct export root must be a struct or derive from CBaseDatastruct. Received %s.", ...
                    class(objDatastruct));
            end
        end
    end


end
