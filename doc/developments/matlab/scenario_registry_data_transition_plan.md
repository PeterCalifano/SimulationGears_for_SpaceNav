# Scenario data in SimulationGears

`CScenarioRegistry` is the only source of scenario names, SPICE names, physical constants, shape defaults and gravity
coefficients. The transition of the data is done, except for the old SPICE kernels of Itokawa and Bennu.

## Contract

- `ResolveSimGearsDataRoot` finds the manifests: the explicit root, then `SIMGEARS_DATA_ROOT`, then `data/` of this repository.
  There is no fallback to the data folder of another repository.
- `data/scenarios/<name>/manifest.json` lists source, checksum and purpose of each file. Only manifests are tracked.
  `LoadScenarioDataManifest` reads and checks them. `tools/data/fetch_scenario_assets.py` downloads and verifies the files.
- `ResolveScenarioAssetPath` finds the files themselves. They may be in an asset folder outside the repository.
- Three groups of kernels: common kernels in `data/common`, target kernels in the scenario, spacecraft trajectory, attitude and
  frames in a mission pack. A scenario pack holds no spacecraft trajectory.
- A scenario with `charDefaultSpiceMetaKernelRelativePath` in the registry loads this metakernel. The other scenarios still need
  the old kernel folder from the caller (`CSPICEkerLoader`).
- `ApophisElongated` is a scenario of its own. The names `ItokawaModified` and `ModifiedItokawa` are errors.
- Length units are `EnumLengthUnits` inside the code and text in saved data.
- Normal setup never fits gravity coefficients. `GenerateScenarioSHGravityCoefficients` makes them offline for a registered
  target and scales them to the registered mean radius.

## Apophis gravity field of degree 16

Fitted once on the full registered mesh (3,996 faces, 2,000 vertices), with a centre of mass shift of 3.511e-7 km. The field has
151 rows. RMS error of the perturbation against the polyhedron: 2.876e-2 for acceleration, 9.050e-3 for potential. The reference
radius is the mean radius, 0.175930344 km. The radius of the enclosing sphere, 0.248137567 km, belongs to the fit only.
The field before and after the change of radius agrees to 3.46e-16 (acceleration) and 9.28e-17 (potential).

## Open: move the remaining SPICE kernels (task 10)

- [ ] Sort each old kernel into common, scenario or mission data.
- [ ] Define the manifest of a mission pack.
- [ ] Copy the kernels into the data folders, with checksum and source in the manifest.
- [ ] Give Itokawa and Bennu a metakernel in the registry. Move each user of the old folder in its own repository.
- [ ] Compare one frame, one attitude and one ephemeris query per moved pack.
- [ ] Remove the old folder after an archive exists, no code reads it and the owner agrees.
