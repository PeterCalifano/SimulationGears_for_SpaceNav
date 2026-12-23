# Shape mesh reader

`LoadShapeMesh` is the only reader of OBJ and STL shape files. `CShapeModel` and other repositories call it.

## Contract

- Output: faces `F-by-3 uint32`, vertices `N-by-3 double`, source path and counts. Coordinates and units stay as in the file;
  `CShapeModel` converts units.
- OBJ: all index forms, negative indices, convex and concave polygons (split into triangles, same orientation), vertex colours,
  several objects per file, CRLF line endings. STL: text and binary, also binary files that start with `solid`.
- Bad records, indices out of range, polygons that are not planar or cross themselves, and empty geometry are errors.
- `bRepairMesh` joins equal vertices and removes empty faces and unused vertices. `bReadAuxiliary` returns texture coordinates and
  normals; it excludes repair and STL.
- Reading runs on the host only, not in generated code.

## Why there is one reader

A second, faster OBJ parser in `CShapeModel` returned wrong geometry for registered bodies (comparison of 14 November 2026):

| Mesh | Faces | Old parser | Time new / old (geometry, with texture and normals) |
| --- | ---: | --- | --- |
| Phobos, Deimos, Enceladus, Eros | 3.1 M | equal | 0.90, 0.96 to 1.09 |
| Mars, Saturn | 2.1 M | equal | 0.88 to 0.89, 0.97 to 0.98 |
| Itokawa | 3.1 M | equal | 0.77, 0.89 |
| Apophis, Bennu | 1.5 M, 0.2 M | equal | 0.92 to 0.96, 1.07 to 1.14 |
| Toutatis (CRLF) | 40 k | read 1 face | not comparable |
| Arrokoth (CRLF) | 101 k | read 0 faces | not comparable |
| Dimorphos (7 objects) | 2.7 M | read 476,162 of 1,335,242 vertices | 0.97, 1.11 |

Two properties of MATLAB `regexp` caused this. The dot matches line ends, so a pattern for vertex lines ran to the end of the
file. With `lineanchors`, `$` matches only before `\n`, so no CRLF line matched. The new reader is slower only for very
small files: 23 ms instead of 10 ms for 4,000 faces.

Tests: `testLoadShapeMesh`, `testCShapeModel`, `testDefineShapeModel`.
