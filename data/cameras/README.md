# Camera catalogue

`LoadCameraProfile(charId)` reads the camera catalogue `cameras.yml` in this folder. The folder is
found through `ResolveSimGearsDataRoot` (`data/` in this repository, or `SIMGEARS_DATA_ROOT`).

Only `cameras_template.yml`, this README and `.gitignore` are tracked. The real `cameras.yml` and the
CSV curve files it names are kept untracked and synced by hand between machines.

To start a new catalogue:

1. Copy `cameras_template.yml` to `cameras.yml` in this folder.
2. Replace the `example` entry with the real cameras, keeping every key the template lists.
3. Put any CSV curve files the entries name next to `cameras.yml`.
4. For entries that use `measured`, give `calibration_files` and set `COSMICA_CAMERA_CAL_DIR` to the
   calibration folder.

`LoadCameraProfile(charId, charProfileFile)` reads another catalogue file instead.
