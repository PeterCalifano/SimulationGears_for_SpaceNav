# Batched triangle queries on prepared meshes

`TraceTriangleRayBatch` and `QueryTriangleNearestPointBatch` evaluate many rays or points against one
prepared triangle mesh in a single call. They use generated MEX files when these are on the path, and
MATLAB code otherwise. Both give the results of the scalar functions `TraceTriangleRay` and
`QueryTriangleNearestPoint`.

## Interfaces

```matlab
[bHit, dDistance, ui32TriangleId] = TraceTriangleRayBatch( ...
    strRayData, dOrigins, dDirections, dMinDistances, dMaxDistances, ...
    ui32IgnoreTriangles, bAnyHit, bTwoSided);

[dDistance, dClosestPoint, ui32TriangleId] = ...
    QueryTriangleNearestPointBatch(strRayData, dPoints);
```

- Origins, directions and points are 3-by-N; intervals, ignored IDs and outputs are 1-by-N, and
  `dClosestPoint` is 3-by-N. Lengths are in the units of the mesh.
- A miss returns `false`, distance -1 and ID 0.
- The ray interval is open below and closed above. Directions are not normalised, so the distance is a ray
  parameter.
- Nearest points with equal distances return the lowest source ID.
- Any-hit rays keep the traversal order of the scalar function.

Validate the prepared mesh once with `ValidateTriangleRayData`. Example with one triangle:

```matlab
strData = BuildTriangleRayData(reshape([0;0;0;1;0;0;0;1;0], 3, 3, 1), true);
ValidateTriangleRayData(strData);
[bHit, dDistance, ui32Id] = TraceTriangleRayBatch( ...
    strData, [.2;.2;1], [0;0;-1], 0, Inf, uint32(0), false, true);
% bHit = true, dDistance = 1, ui32Id = uint32(1)
[dDistance, dClosest, ui32Id] = QueryTriangleNearestPointBatch(strData, [.2;.2;1]);
% dDistance = 1, dClosest = [.2;.2;0], ui32Id = uint32(1)
```

## Build and use the MEX files

```matlab
strRayBuild = CodegenTriangleTracing(charEmptyRayOutput, strRayData, charKernel='ray_batch');
strNearestBuild = CodegenTriangleTracing(charEmptyNearestOutput, strRayData, charKernel='nearest_batch');
```

- Each output folder holds a `_MEX.m` adapter, a `_MEX_kernel` binary and a `_MEX_signature.mat` file with
  the capacities and source hashes. Add these folders to the path, without their `Build` subfolders.
  Generated files are not tracked by git.
- The default capacities are 20,000,000 triangles, 8,388,607 nodes and 1,000,000 queries. A larger mesh or
  batch runs in MATLAB. Split the batch or raise `ui32MaxQueries` at the build.
- Set the environment variable `SIMGEARS_TRIANGLE_THREADS` to the number of OpenMP threads. The default is 1.
  Start MATLAB without `-singleCompThread` to use more than one thread.
- Rebuild after a change of the numeric sources. Run `clear functions` after replacing a build in place.

## Reuse of the mesh between calls

The first version copied the whole mesh into the MEX at every call. Each MEX now keeps one copy of the last
mesh (`TriangleBatchCachedQueries`).

- `TriangleBatchGeometryKey` reads the addresses and sizes of the ten mesh arrays, the triangle and node
  counts and the BVH flag. A changed key loads the mesh again.
- The adapter also keeps a reference to the MATLAB struct, so MATLAB does not reuse the addresses while the
  key is active. An edit of one field in place, or an equal copy at another address, loads the mesh again.
- Each MATLAB process has its own copy. Concurrent calls of the same MEX inside one process are not
  supported.
- The arrays grow in powers of two. A mesh of 3.1 million triangles needs 292 MiB in MATLAB and about
  480 MiB in each MEX, until `clear` removes it.

## Checks

- `testTriangleBatchQueries` covers random and analytic rays and points, ties, intervals, empty batches,
  mesh changes between calls and rejected inputs, with the MATLAB code and with the MEX files at 1 and 4
  threads.
- On an Itokawa mesh, 202,002 rays and 2,002 nearest points were bitwise equal between the first and the
  current version, at 1 and 4 threads.
- MATLAB and MEX results differ by at most 9e-16 in the ray parameter, 1.8e-15 in the nearest distance and
  1.4e-15 in the coordinates of the closest point. Hit flags and IDs are equal.

## Timing

Median of seven calls after warm-up on an Intel Core i7-14700K, on an Itokawa mesh with 3,145,727 triangles.
The machine was running other jobs. `Before` is the version that copied the mesh at every call.

| Query | Count | Before, 1 thread [ms] | Now, 1 thread [ms] | Before, 4 threads [ms] | Now, 4 threads [ms] |
| --- | ---: | ---: | ---: | ---: | ---: |
| Rays | 1 | 246 | 9 | 189 | 5 |
| Rays | 1,000 | 290 | 33 | 208 | 12 |
| Rays | 100,000 | 1,887 | 1,914 | 620 | 432 |
| Nearest points | 1 | 195 | 8 | 172 | 7 |
| Nearest points | 1,000 | 534 | 389 | 278 | 103 |

Loading the mesh into a MEX takes about 0.7 s. `BuildTriangleRayData` takes 49 s for this mesh, and
`ValidateTriangleRayData` takes 16 s. For a Bennu mesh with 17,847,766 triangles they take 332 s and 94 s,
and the prepared mesh needs 1.6 GiB.

`BenchmarkTriangleBatchQueries` repeats the timing.
