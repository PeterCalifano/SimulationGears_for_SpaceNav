# Shape loading with `DefineShapeModel` and `CShapeModel`

The extension for custom shapes and gravity data is done. This file keeps the rules. The headers of both functions list all
options.

## Rules

- A known scenario takes mesh, reference size, shape matrix and gravity constants from `CScenarioRegistry`.
- `EnumScenarioName.FromShape` is the way to load a custom shape. It needs one mesh file (`charShapeModelObjPath`).
  `EnumScenarioName.NotDefined` means "no defaults" and stays for old callers.
- Physical inputs of a custom shape: `dMass_kg`, `dDensity_kgm3`, `dGravParam_m3mps2`, and optionally `dVolume_m3`.
  `BuildShapeModelPhysicalMetadata` computes the missing values, and the volume from the mesh when it is not given. Values
  that contradict each other are an error.
- The third output of `DefineShapeModel` holds source, units and physical data. The class does not store them.
- Gravity modes: `none`, `registry` (stored coefficients), `compute` (fit on the mesh) and `auto`. The mode `auto` uses the stored
  coefficients up to the registered degree. A body without stored coefficients gets no field.
- Stored coefficients are unnormalized `[Clm, Slm]` columns, at most degree and order 16. The registry gives the degree of the
  source and the stored degree.
- The fit needs a mesh centred on its centre of mass and rejects others. The coefficients of degree 1 are zero.
- Paths for Blender come from their own input and are not needed for a custom shape.

Tests: `testDefineShapeModel`, `testCShapeModel`, `testFitSpherHarmCoeffToPolyhedrGrav`.
