# octree-raytracer

A CPU ray tracer that renders scenes described in a small declarative scene
language to PNG. It implements Whitted-style recursive ray tracing: primary rays
through a perspective camera, Blinn–Phong-style direct shading from point and
directional lights, hard shadows via shadow rays, and recursive specular
reflection to a configurable bounce depth. Meshes are intersected through an
octree built over their triangles, and rays that escape the scene sample a
cube-map environment.

The work demonstrates the analytic geometry of ray–primitive intersection, the
coordinate-space discipline that instanced scene graphs demand, and the
numerical care that keeps a recursive tracer free of self-intersection artifacts.

## Attribution

This project began from course-provided starter code. The table below is at the
file level and reflects what I actually wrote.

| Written by me | Provided as starter code |
| --- | --- |
| `Tracer.cpp` — the whole rendering core: primary ray generation, the intersection loop, shading, shadow rays, recursive reflection | `Octree.cpp` / `Octree.hpp` — AABB math and the Revelles octree traversal |
| `hittable/Sphere.cpp` — `Intersect()`, quadratic solve | `SceneParser.cpp` / `.hpp` — scene-file parser |
| `hittable/Plane.cpp` — `Intersect()` | `CubeMap.cpp` / `.hpp` — cube-map sampling |
| `hittable/Triangle.cpp` — `Intersect()`, barycentric solve (constructors are provided) | `ArgParser.*`, `main.cpp`, `helpers.*`, `Mesh.*` |
| `Illuminator.cpp` — the point-light branch (the directional branch is provided) | `Ray.hpp`, `HitRecord.hpp`, `CameraSpec.hpp`, `TracingComponent.hpp`, `HittableBase.hpp`, `Tracer.hpp`, and the Plane/Sphere/Triangle headers |
| `PerspectiveCamera.hpp` — `GenerateRay()` | `gloo/` — the entire scene-graph / rendering framework (69 files) |

To be explicit about one thing the repository name might otherwise imply: **the
octree is provided code, not mine.** My contribution is the tracer that queries
it. Provided code is reproduced here only as the context needed to make my own
code readable.

Third-party dependencies under `external/` are vendored upstream sources and are
not my work either; see [Building](#building).

## Implementation notes

### Intersection

Each primitive solves for the ray parameter `t` analytically and writes into a
shared `HitRecord` that carries the closest hit seen so far. Because the record
threads through every call, each `Intersect()` accepts a hit only if it beats
`record.time`, which makes closest-hit selection fall out of the traversal rather
than requiring a separate sorting pass.

- **Sphere** — the standard quadratic in `t`. The near root is preferred; if it
  falls below `t_min` the far root is tried, which is what lets the camera sit
  inside a sphere and still shade its interior correctly.
- **Plane** — solves `dot(n, o + td) = d`, rejecting rays parallel to the plane.
- **Triangle** — Cramer's rule on the 3×3 system `[-d, e1, e2][t u v]ᵀ = o - v0`,
  giving `t` and the barycentric coordinates `(u, v)` in one solve. Rejection is
  on `u < 0`, `v < 0`, or `u + v > 1`. Vertex normals are interpolated by the
  barycentric weights `(1-u-v, u, v)` so mesh shading is smooth rather than
  faceted.

### Coordinate spaces

Scene nodes carry arbitrary affine transforms, and primitives are defined in
their own local space. Rather than transform geometry, the tracer transforms the
*ray* into each object's local frame by the inverse local-to-world matrix —
direction with `w = 0`, origin with `w = 1`, so translation applies to the origin
only.

Two consequences drive the code:

- The hit point is computed in local space and pushed back out to world space,
  because shading (light positions, attenuation distances, the view vector) is
  all done in world space.
- Normals do **not** transform by the local-to-world matrix. They transform by
  the inverse transpose of its upper-left 3×3 block, which is what keeps normals
  perpendicular to surfaces under non-uniform scale. Using the plain matrix here
  is correct only for rigid transforms and silently wrong the moment a scene
  scales an object unevenly.

Local normals are also flipped to face the incoming ray before transformation, so
that surfaces are lit whichever side they are seen from.

### Shading and recursion

Direct lighting accumulates diffuse and specular terms per light. Specular uses
the reflection of the light direction about the normal dotted with the view
direction, raised to the material shininess, and is gated on the diffuse term
being positive so that specular highlights cannot appear on surfaces facing away
from the light. A single ambient term is added once, outside the light loop,
since ambient light is a property of the scene rather than of any one light.

Reflection recurses through the same `TraceRay` entry point with the bounce
budget decremented, and is skipped entirely when a material's specular
coefficient is zero — a cheap early-out that keeps diffuse-only scenes from
paying for the recursion.

### Numerical robustness

Secondary rays are the failure point in a naive tracer: a reflection or shadow
ray originating exactly on a surface re-intersects that same surface at `t ≈ 0`,
producing acne. Both are offset along their own direction by an epsilon before
being cast.

Shadow rays carry a second subtlety. An occluder only matters if it lies *between*
the surface and the light, so the tracer converts each shadow hit back to world
space and compares the true distance against the distance to the light, with a
small tolerance. Comparing raw `t` values would be meaningless here, because each
object's local space may be scaled differently — `t` is not a distance in any
common unit until it is brought back to world space. Directional lights report an
effectively infinite distance, so any occluder shadows them.

## Repository layout

```
.
├── assignment_code/
│   ├── assignment4/
│   │   ├── Tracer.cpp / .hpp        [mine / provided header]  rendering core
│   │   ├── PerspectiveCamera.hpp    [mine]      GenerateRay()
│   │   ├── Illuminator.cpp / .hpp   [mixed]     point-light branch is mine
│   │   ├── hittable/
│   │   │   ├── Sphere.cpp           [mine]      .hpp provided
│   │   │   ├── Plane.cpp            [mine]      .hpp provided
│   │   │   ├── Triangle.cpp         [mixed]     Intersect() is mine
│   │   │   ├── Mesh.cpp / .hpp      [provided]  octree-backed mesh
│   │   │   └── HittableBase.hpp     [provided]
│   │   ├── Octree.cpp / .hpp        [provided]  Revelles traversal
│   │   ├── SceneParser.cpp / .hpp   [provided]  scene-file parser
│   │   ├── CubeMap.cpp / .hpp       [provided]  environment sampling
│   │   ├── ArgParser.cpp / .hpp     [provided]
│   │   ├── Ray.hpp, HitRecord.hpp   [provided]
│   │   ├── CameraSpec.hpp           [provided]
│   │   ├── TracingComponent.hpp     [provided]
│   │   └── main.cpp                 [provided]
│   └── common/helpers.*             [provided]  normal calculation
├── gloo/                            [provided]  scene graph / framework
├── external/src/                    [third-party, vendored upstream]
│   ├── glfw-3.3.2/  glm-0.9.9.8/  imgui/  glad/  stb/
├── assets/assignment4/
│   ├── scene0*.txt                  [provided]  scene descriptions
│   ├── models/*.obj                 [provided]
│   └── tex/church/                  [third-party]  cube-map, © Emil Persson
├── gloo.cfg                         zero-byte project-root marker (required)
└── CMakeLists.txt                   [provided]
```

## File formats

**Scene files** (`assets/assignment4/scene0*.txt`) are a nested brace-delimited
format read by the provided parser. A scene declares a background, a camera, a
flat material list, and a tree of nodes; each node may carry a transform and
components, and materials are referenced positionally by index:

```
Background { color 0 0 0
             ambient_light 0.1 0.1 0.1 }

Camera { center 0 0 10
         direction 0 0 -1
         up 0 1 0
         fov 30 }

Materials {
    Material { diffuse 1 0 0  specular 1 1 1  shininess 20 }
    Material { diffuse 0 1 0 }
}

Scene {
    Node {
        Transform { translate 0 5 5 }
        Component<Light> { type point  color 0.9 0.9 0.9  attenuation 0.025 }
    }
    Node {
        Component<Material> { index 0 }
        Component<Object>   { type sphere  radius 1 }
    }
}
```

Object types are `sphere`, `plane`, `triangle`, and `mesh` (which references an
`obj_file`). Light types are `point` and `directional`. Nodes nest, and child
transforms compose with their parents'.

**Meshes** are Wavefront OBJ (`v`/`vn`/`f`); vertex normals are computed from
area-weighted face normals when the file omits them.

**Environment maps** are six PNGs named `left/right/up/down/front/back.png` in a
single directory.

**Output** is PNG.

## Building

Requires **CMake ≥ 3.6** and a **C++11** compiler. On Linux you also need X11
and OpenGL development headers, which GLFW's build looks for:

```sh
sudo apt install build-essential cmake xorg-dev libgl1-mesa-dev
```

All other dependencies are vendored under `external/src/` and are built from
source as part of the project — nothing is taken from the system, and there is
no separate dependency step. The vendored copies are GLFW 3.3.2 (zlib/libpng),
GLM 0.9.9.8 (MIT), Dear ImGui (MIT), GLAD (public domain), and stb (MIT/public
domain).

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
```

This produces `build/assignment4`. Verified on Linux with GCC 13.

## Running

The executable locates its assets by walking up from the **current working
directory** until it finds `gloo.cfg`, so run it from the repository root — not
from inside `build/`:

```sh
./build/assignment4 -input scene06_bunny_1k.txt -output bunny.png \
                    -size 300 300 -bounces 4 -shadows
```

`-input` is resolved relative to `assets/assignment4/`, so pass the scene's bare
filename rather than a path.

| Flag | Meaning |
| --- | --- |
| `-input <file>` | Scene file, relative to `assets/assignment4/` |
| `-output <file>` | Output PNG path |
| `-size <w> <h>` | Image dimensions (default `200 200`) |
| `-bounces <n>` | Recursive reflection depth (default `0`, i.e. no reflection) |
| `-shadows` | Enable shadow rays (off by default) |

Two defaults worth knowing: `-bounces` is `0` and `-shadows` is off, so the
out-of-the-box render shows neither reflections nor shadows. `scene07_arch.txt`
exercises both along with the cube-map environment. Unrecognised flags cause the
program to exit rather than be ignored.

Scenes render fast — `scene06_bunny_1k` at 200×200 with shadows and two bounces
completes in well under a second, the octree keeping mesh intersection off the
brute-force path.
