<div align="center">

<img src="https://capsule-render.vercel.app/api?type=waving&color=0:0F172A,55:164E63,100:0891B2&height=180&section=header&text=Raytracing&fontColor=FFFFFF&fontSize=54&animation=fadeIn&fontAlignY=39&desc=CPU%20Ray%20Tracer%20in%20Modern%20C%2B%2B&descAlignY=66&descSize=17" width="100%" alt="Raytracing — CPU Ray Tracer in Modern C++" />

# Raytracing

**From mathematical rays to rendered images.**

A compact, dependency-free CPU ray tracer that builds a 3D scene from spheres and computes lighting, shadows, reflection and refraction directly in C++.

![C++17](https://img.shields.io/badge/C%2B%2B-17-00599C?style=for-the-badge&logo=cplusplus&logoColor=white)
![CPU rendering](https://img.shields.io/badge/Rendering-CPU-0891B2?style=for-the-badge)
![Dependencies](https://img.shields.io/badge/Dependencies-Standard_Library-334155?style=for-the-badge)
[![MIT License](https://img.shields.io/badge/License-MIT-16A34A?style=for-the-badge)](LICENSE)

[Overview](#overview) · [Rendering Pipeline](#rendering-pipeline) · [Technical Design](#technical-design) · [Getting Started](#getting-started) · [Customization](#scene-customization)

<br />

<img src="raytracer_project/output.png" width="680" alt="Sample scene rendered by the ray tracing project" />

<sub>Sample render from the repository · Sphere-based scene with recursive optical effects</sub>

</div>

---

## Overview

Raytracing is a small software-rendering project that explores the mathematics behind computer-generated images. Instead of using a graphics engine or a GPU API, it traces a ray through each pixel, finds intersections with scene geometry, evaluates lighting and recursively follows secondary rays where applicable.

The implementation is intentionally self-contained: vector arithmetic, ray–sphere intersections, camera projection, optical shading and binary image encoding all live in a single C++ source file.

<div align="center">

|  Default image   | Primary rays  | Recursion setting |       Scene objects        |
| :--------------: | :-----------: | :---------------: | :------------------------: |
|  **640 × 480**   |  **307,200**  |       **5**       |       **6 spheres**        |
| 4:3 aspect ratio | One per pixel |   Maximum depth   | Including ground and light |

</div>

## Features

| Capability                  | Implementation                                                                 |
| :-------------------------- | :----------------------------------------------------------------------------- |
| **Perspective camera**      | Pixel-center sampling and normalized camera rays with adjustable field of view |
| **Ray–sphere intersection** | Geometric intersection test and nearest-hit selection                          |
| **Recursive reflection**    | Secondary reflected rays with Fresnel weighting                                |
| **Refraction**              | Snell's-law direction calculation with a total-internal-reflection check       |
| **Diffuse illumination**    | Lambertian cosine term evaluated against emissive sphere centers               |
| **Hard shadows**            | Visibility rays between surface points and light sources                       |
| **Color processing**        | Ambient contribution, clamping, gamma correction and 8-bit RGB conversion      |
| **Image output**            | Binary PPM (`P6`) generated without an image library                           |
| **Render timing**           | Elapsed wall-clock time printed with `std::chrono`                             |

## Rendering Pipeline

```mermaid
flowchart TD
    A[Scene initialization] --> B[Perspective camera]
    B --> C[Generate ray through pixel center]
    C --> D[Find nearest sphere intersection]
    D --> E{Intersection found?}
    E -- No --> F[Background color]
    E -- Yes --> G[Surface point and normal]
    G --> H{Optical material and depth limit?}
    H -- Yes --> I[Fresnel and reflected ray]
    I --> J[Refracted ray if enabled]
    J --> K[Combine recursive colors]
    H -- No --> L[Diffuse illumination and shadow rays]
    K --> M[Add ambient contribution]
    L --> M
    F --> N[Pixel color buffer]
    M --> N
    N --> O[Clamp and gamma correct]
    O --> P[Write binary PPM]
    classDef input fill:#164e63,stroke:#22d3ee,color:#fff
    classDef optics fill:#3730a3,stroke:#818cf8,color:#fff
    classDef output fill:#14532d,stroke:#4ade80,color:#fff
    class A,B,C input
    class G,H,I,J,K,L,M optics
    class N,O,P output
```

<div align="center">
  <img src="raytracer_project/ray_tracing_architecture.png" width="680" alt="Conceptual diagram of primary, reflected, refracted and shadow rays" />
  <br />
  <sub>Ray–surface interactions: primary rays, reflection, refraction and shadow rays.</sub>
</div>

## Technical Design

### 1. Camera and ray geometry

The camera is positioned at the origin and looks along the negative Z-axis. Pixel positions are converted to normalized image-plane coordinates, adjusted for aspect ratio and the vertical field of view, then normalized into ray directions.

A ray follows the parametric equation:

$$\mathbf{P}(t)=\mathbf{O}+t\mathbf{D}$$

A sphere with center $\mathbf{C}$ and radius $r$ is intersected by solving:

$$\|\mathbf{O}+t\mathbf{D}-\mathbf{C}\|^2=r^2$$

The implementation scans the sphere list and selects the nearest valid intersection returned by its geometric solver.

### 2. Surface lighting and shadows

Diffuse surfaces use a Lambertian cosine factor:

$$L_d=\mathbf{C}_s\odot\mathbf{E}\,\max(0,\mathbf{N}\cdot\mathbf{L})$$

Here, $\mathbf{C}_s$ is the surface color, $\mathbf{E}$ is the light's emission color, and $\odot$ denotes component-wise multiplication. Shadow rays test whether another non-emissive sphere blocks the path to the light center. Blocked lights contribute no direct diffuse illumination.

A small origin offset (`EPSILON`) is used to reduce self-intersection artifacts. A constant ambient term supplies a basic approximation of indirect illumination.

### 3. Recursive optical shading

Reflection uses the incident direction and surface normal:

$$\mathbf{R}=\mathbf{I}-2(\mathbf{I}\cdot\mathbf{N})\mathbf{N}$$

The refraction helper uses Snell's law:

$$n_1\sin\theta_1=n_2\sin\theta_2$$

The Fresnel helper computes reflectance using the average of the squared polarization coefficients rather than Schlick's approximation. When the optical branch is selected, reflected and transmitted colors are weighted by Fresnel reflectance and the material's transparency, then tinted by its surface color.

> [!NOTE]
> The optical branch is a simplified educational material model, not a physically based BSDF. The refractive index is fixed, and the `reflection` field currently enables the recursive branch rather than acting as an independent reflectance multiplier.

### 4. Image encoding

The renderer stores a floating-point RGB color for each pixel. Before writing the image, it clamps channels to the range `[0, 1]`, applies a gamma exponent of `1 / 2.2` and quantizes each channel to a byte.

```text
Floating-point RGB  →  Clamp  →  Gamma correction  →  8-bit RGB  →  P6 PPM
```

The output file is `image.ppm` in the current working directory.

## Source Architecture

| Symbol      | Responsibility                                                                               |
| :---------- | :------------------------------------------------------------------------------------------- |
| `Vec3`      | Vector arithmetic, component-wise color multiplication, normalization and dot/cross products |
| `Ray`       | Ray origin and direction                                                                     |
| `Sphere`    | Scene geometry, material properties, emission and intersection testing                       |
| `fresnel()` | Angle-dependent reflection weighting                                                         |
| `refract()` | Transmitted direction and total internal reflection check                                    |
| `trace()`   | Nearest hit, material shading, recursion and shadow visibility                               |
| `render()`  | Camera rays, pixel buffer, gamma conversion and PPM export                                   |
| `main()`    | Scene construction and execution timing                                                      |

## Repository Structure

Key files verified in the repository:

```text
Raytracing/
├── raytracer_project/
│   ├── raytracer.cpp       # Complete rendering implementation
│   ├── output.png          # Committed sample render
│   └── ray_diagram.png     # Conceptual ray diagram
├── Documentation.docx      # Supporting project documentation
├── LICENSE                 # MIT license
└── README.md               # Project overview and developer guide
```

## Getting Started

### Prerequisites

- Git (to clone the repository)
- A C++17-compatible compiler, such as GCC, Clang or MSVC
- Optional: [ImageMagick](https://imagemagick.org/) for converting PPM images into PNG

> [!IMPORTANT]
> Compile with **C++17 or later**. The source uses `std::clamp`, which is not part of C++11.

### Clone the repository

```bash
git clone https://github.com/dhruvjindal007/Raytracing.git
cd Raytracing/raytracer_project
```

### Build and run

<details open>
<summary><b>Windows — MinGW-w64 / GCC</b></summary>
<br />

From Command Prompt or PowerShell:

```powershell
g++ -std=c++17 -O2 raytracer.cpp -o raytracer.exe
.\raytracer.exe
```

</details>

<details>
<summary><b>Windows — Visual Studio Developer Command Prompt</b></summary>
<br />

```bat
cl /std:c++17 /O2 /EHsc raytracer.cpp /Fe:raytracer.exe
raytracer.exe
```

</details>

<details>
<summary><b>Linux / macOS — GCC or Clang</b></summary>
<br />

```bash
g++ -std=c++17 -O2 raytracer.cpp -o raytracer
./raytracer
```

You can also substitute `clang++` for `g++`.

</details>

After rendering, the program reports elapsed time and writes `image.ppm`. The runtime depends on hardware, compiler and scene complexity.

### View the result

Use a PPM-compatible image viewer, or convert with ImageMagick 7:

```bash
magick image.ppm image.png
```

The converted `image.png` is separate from the committed `output.png` preview.

## Scene Customization

The scene is defined directly in `main()`. The constructor accepts these parameters, in order:

| Parameter       | Purpose                                            |
| :-------------- | :------------------------------------------------- |
| `center`        | 3D position of the sphere                          |
| `radius`        | Size of the sphere                                 |
| `surfaceColor`  | RGB surface tint                                   |
| `reflection`    | Enables the reflective material path when positive |
| `transparency`  | Enables and weights transmitted color              |
| `emissionColor` | Light contribution for emissive spheres            |

For example, add a blue-tinted diffuse sphere before the call to `render()`:

```cpp
spheres.emplace_back(Vec3(-2, 2, -18), 1.0, Vec3(0.2, 0.5, 0.9));
```

Recompile and run to render the updated scene.

### Default render configuration

| Setting                 |   Value   | Location                            |
| :---------------------- | :-------: | :---------------------------------- |
| Resolution              | 640 × 480 | `render()`                          |
| Field of view           |    30°    | `render()`                          |
| Maximum recursion depth |     5     | `MAX_DEPTH`                         |
| Ray origin bias         |  0.0001   | `EPSILON`                           |
| Refractive index        |    1.1    | Optical helpers called by `trace()` |
| Ambient factor          |    0.1    | `trace()`                           |
| Gamma                   |    2.2    | `render()`                          |
| Samples per pixel       |     1     | Camera loop                         |

Change the desired values in `raytracer.cpp` and rebuild. Larger resolutions increase primary-ray count and pixel-buffer memory usage.

## Engineering Scope & Next Steps

This project prioritizes readable core graphics algorithms over production rendering performance.

- **Geometry:** spheres only; the ground is represented by a large sphere.
- **Lighting:** light centers are sampled directly; no area-light integration, distance attenuation or global illumination.
- **Sampling:** one ray per pixel, without anti-aliasing or stochastic sampling.
- **Execution:** sequential CPU rendering with linear scene traversal; no acceleration structure or GPU execution.
- **Optics:** the geometric intersection test can reject rays originating inside a sphere when its center lies behind the ray; normal orientation and medium transitions need further work for robust glass rendering. Directly visible light surfaces are not explicitly assigned their emission color by `trace()`.

Potential extensions:

- [ ] Robust ray–sphere roots and dielectric medium handling
- [ ] Independent material reflectance, refractive index and emission
- [ ] Multisample anti-aliasing and soft shadows
- [ ] Bounding volume hierarchy (BVH) acceleration
- [ ] Parallel CPU tile rendering
- [ ] Scene configuration from an external file
- [ ] Unit tests for geometry, optics and deterministic image output

## Documentation & License

See [Documentation.docx](Documentation.docx) for the supporting project document and [raytracer.cpp](raytracer_project/raytracer.cpp) for the implementation.

Distributed under the [MIT License](LICENSE). Copyright © 2025 Dhruv Jindal.

---

<div align="center">

**Built by [Dhruv Jindal](https://github.com/dhruvjindal007)**

<sub>Computer Graphics · Modern C++ · Geometric Algorithms · Software Rendering</sub>

<img src="https://capsule-render.vercel.app/api?type=waving&color=0:0F172A,100:0891B2&height=75&section=footer" width="100%" alt="" />

</div>
