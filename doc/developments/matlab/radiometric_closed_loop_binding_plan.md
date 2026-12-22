# Radiometric camera binding

Status, 22 Dec 2026: the camera binding and the camera catalogue are built and tested in this
repository. The closed-loop hosts (nav-system and COSMICA) do not use them from committed code yet.

## 1. Purpose

A closed-loop run can take its navigation images from the Spectra-RT physical camera: photons in,
12-bit codes out. The preview path (`RenderCameraFrame` with `ApplyCameraImageErrors`) stays the
default and its images are unchanged.

All camera parameters go to Spectra-RT through its MATLAB bindings. No engine or camera file is
written for the renderer.

## 2. What is built

| Item | Role |
|---|---|
| `data/cameras/cameras.yml` | Camera catalogue. Untracked; `cameras_template.yml` documents every key |
| `LoadCameraProfile` | Reads one catalogue entry and returns the intrinsics, the sensor metadata and the sensitivity map |
| `SCameraSensorMetadata` | Optics, detector response, digitization, noise values and exposure limits of one camera |
| `CSensorCamera` | Passes the camera to the renderer once, then renders one frame per request |
| `SImageRequest` | Pose, Sun direction, frame ID and commanded exposure of one frame |
| `SubmitSpectraFrame` | Renders one request, shared by the preview and the physical camera |
| `CodesToUint8WithoutBias` | Removes the detector offset and converts the codes to the 8-bit image |
| `AssertNoHostedEffects` | Rejects MATLAB image effects on a physical frame |
| `AssertHostedCameraNoiseCompatible` | Rejects MATLAB noise on a renderer with a configured sensor |

Setup, once per run:

1. Load the scene and build the geometry.
2. `LoadCameraProfile(charId)`.
3. `CSensorCamera(...)`. It checks the camera values, then passes the geometry in millimetres and
   micrometres, the optics and the response as wavelength tables, the digitization, the noise and the
   sensitivity map. It then reads the frame size, focal length, pixel pitch and exposure back.
   A missing read noise or dark current counts as zero and gives a warning. Any other missing detector
   value is an error that names the value.

Per frame, `CSensorCamera.acquire(objRequest)` sets the exposure, renders, reads the codes and checks
the frame ID, the exposure and the Bayer tile of the returned frame.

`bEnableDetectorNoise=false` keeps the mean signal, the mean dark charge, the full-well clipping and
the quantization, and draws no shot, dark or read noise.

## 3. Detector chain

Spectra-RT applies these steps to each photosite, following the EMVA 1288 linear camera model:

1. expected photo-electrons from the render, times the relative sensitivity;
2. Poisson draw of photo-electrons and dark electrons;
3. clip at the full well;
4. Gaussian read noise in electrons;
5. offset, division by the gain, rounding and clip to the code range.

The random draws are keyed by seed, frame ID and pixel. The same seed and frame ID repeat the same
frame. The MATLAB random stream is not used.

## 4. Error sources in the two paths

| Effect | Preview path | Physical camera |
|---|---|---|
| Spectral response, optics, Bayer tile | none | Spectra-RT |
| Shot noise | `ApplyCameraImageErrors` | Spectra-RT |
| Dark current | none | Spectra-RT |
| Read noise | `ApplyCameraImageErrors`, in codes | Spectra-RT, in electrons |
| Pixel sensitivity | none | sensitivity map |
| Full well, quantization | clip and cast in codes | Spectra-RT |
| Detector offset | mean of the white noise | Spectra-RT, removed in the 8-bit image |
| Blur, bloom, bright spots, dead pixels and columns, gamma | `ApplyCameraImageErrors` | rejected |

The physical camera sends no simulated noise value to the frontend. Onboard algorithms use their own
noise settings.

## 5. Known limits

- An off-centre principal point needs a Spectra-RT build that applies it. `CSensorCamera` finds this
  out from the getter `getCameraPrincipalPointEigen_px`. With an older build it rejects a principal
  point that is not the image centre.
- The onboard camera is separate from the physical camera. If the principal point of the physical
  camera is off-centre, the caller must give the same point to the onboard camera.
- The binding needs Spectra-RT functions that are not in a Spectra-RT commit yet. Without them the
  constructor fails with `CSensorCamera:Provider`.

## 6. Open steps

Camera class:

- [x] Test the Bayer order, the optics transmittance, the cosine-fourth falloff and the principal
      point through `CSensorCamera`.
- [x] Accept an off-centre principal point when Spectra-RT applies it.
- [ ] `acquire` returns the raw codes (`uint16`) as its first and default output. A separate method
      converts them to the 8-bit image and replaces `CodesToUint8WithoutBias`.
- [ ] Decide if Blender stays a preview-only renderer, and state it in the documentation.

Camera catalogue:

- [ ] Import the eight `SDefaultCameras` presets of nav-frontend and remove that class.
- [x] Keep the exposure limits in the sensor metadata only. `CSensorCamera.dExposureLimits_s` gives
      them to the caller.
- [ ] nav-system and COSMICA read the exposure limits from `CSensorCamera.dExposureLimits_s`.

Closed loop:

- [ ] nav-system acquires through `CSensorCamera` when the run gives one.
- [ ] COSMICA selects the camera in its run profile, uses the camera ids of the catalogue and derives
      the detector seed from the scenario seed.
- [ ] Short closed-loop run with the physical camera on one maintained profile.

Validation:

- [ ] Absolute radiometry: compare the expected electrons on a Lambertian plate with the camera
      equation for the solar irradiance at the plate distance.
- [ ] Renderer Monte Carlo variance against shot noise at the samples per pixel of the run profiles.
- [ ] Time per 2048x1536 frame.

## 7. References

- EMVA Standard 1288, Release 4.0 Linear, 2021.
  https://www.emva.org/wp-content/uploads/EMVA1288Linear_4.0Release.pdf
- J. R. Janesick, Photon Transfer: DN -> lambda, SPIE Press, 2007. doi:10.1117/3.725073
- G. C. Holst, T. S. Lomheim, CMOS/CCD Sensors and Camera Systems, 2nd ed., SPIE Press, 2011.
- onsemi, AR0331/D 1/3-inch 3.1 Mp CMOS digital image sensor, Rev. 15, May 2022.
- G. Kopp, J. L. Lean, A new, lower value of total solar irradiance, Geophys. Res. Lett. 38, L01706,
  2011. doi:10.1029/2010GL045777
