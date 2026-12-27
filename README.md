# STL to JPG — CAD-style Feature-Edge Renderer

## Overview

`stl2jpg.py` converts STL 3D models into 2D JPG preview images.

It is designed for large collections of mechanical and automotive STL files.
The output resembles a CAD technical preview: a clean white background,
a very light solid model surface, and dark visible outlines and feature
edges.

The renderer uses the **original STL geometry**. It does not simplify the
mesh, decimate triangles, or randomly discard faces.

## Main features

- Reads binary and ASCII STL files through VTK.
- Creates one JPG for each STL, using the same filename.
- Produces images at exactly **1024 × 768 pixels**.
- Uses a white background.
- Does not use lighting, shading, or surface gradients.
- Extracts CAD-style feature edges instead of drawing every triangle edge.
- Draws camera-dependent silhouettes.
- Draws sharp edges between adjacent faces.
- Draws open mesh boundaries and non-manifold edges.
- Hides rear edges behind the opaque model surface using the depth buffer.
- Supports recursive folder scanning.
- Supports a separate output directory.
- Supports parallel processing with a selectable worker count.
- Continues processing if an individual STL fails.

## Requirements

- Windows, Linux, or macOS.
- Python 3.9 or newer recommended.
- VTK Python package.

Install VTK:

```powershell
py -m pip install vtk
```

Check the installation:

```powershell
py -c "import vtk; print(vtk.vtkVersion.GetVTKVersion())"
```

No `trimesh`, NumPy, or Matplotlib installation is required by this script.

## Basic usage

Convert STL files in one directory:

```powershell
python stl2jpg.py "M:\STL"
```

This creates JPG files beside their corresponding STL files.

Scan all subdirectories:

```powershell
python stl2jpg.py "M:\STL" -r
```

Put all output in a separate directory:

```powershell
python stl2jpg.py "M:\STL" -r -o "M:\STL_PREVIEWS"
```

For recursive processing, the relative directory structure is preserved
inside the output directory.

For example:

```text
M:\STL\
    Part_A.stl
    Interior\
        Part_B.stl

M:\STL_PREVIEWS\
    Part_A.jpg
    Interior\
        Part_B.jpg
```

## Parallel processing

The script uses **separate worker processes** to process multiple STL files
at the same time.

This is intentional. VTK rendering uses native VTK objects and an OpenGL
rendering context. Running multiple independent VTK renderers concurrently
inside Python threads is not reliably thread-safe across VTK builds and
graphics drivers. Separate processes isolate the VTK pipelines and rendering
contexts.

The default is **4 workers**.

```powershell
python stl2jpg.py "M:\STL" -r -o "M:\STL_PREVIEWS"
```

Select a different worker count with `-j` or `--workers`:

```powershell
python stl2jpg.py "M:\STL" -r -o "M:\STL_PREVIEWS" --workers 2
```

Examples:

```powershell
# One worker: lowest concurrent memory use
python stl2jpg.py "M:\STL" -r -o "M:\STL_PREVIEWS" -j 1

# Four workers: default
python stl2jpg.py "M:\STL" -r -o "M:\STL_PREVIEWS" -j 4

# Eight workers: higher throughput, higher memory use
python stl2jpg.py "M:\STL" -r -o "M:\STL_PREVIEWS" -j 8
```

### Choosing the worker count

Each worker loads and processes one complete STL at a time. Consequently,
memory consumption can increase roughly with the number of simultaneous
workers.

Recommended starting points:

| Available RAM | Suggested workers |
|---|---:|
| 8 GB | 1–2 |
| 16 GB | 2–4 |
| 32 GB | 4 |
| 64 GB or more | 4–8, depending on model size |

These are starting suggestions, not hard limits. Large or unusually complex
STL files may need fewer workers.

If Windows starts paging heavily or becomes unresponsive, reduce the worker
count:

```powershell
python stl2jpg.py "M:\STL" -r -o "M:\STL_PREVIEWS" -j 1
```

## Rendering and edge extraction

The renderer combines three edge categories.

### 1. Silhouette edges

Silhouette edges describe the visible outer contour of the model from the
chosen camera position. They are recalculated for each view.

### 2. Sharp feature edges

A sharp feature edge is an edge shared by adjacent faces whose angle is
greater than or equal to the configured feature-angle threshold.

For example, a 30-degree threshold generally keeps pronounced corners and
creases while suppressing many small triangulation transitions.

### 3. Boundary and non-manifold edges

Boundary edges belong to only one polygon. They can indicate open surfaces,
holes, or intentionally unclosed mesh regions.

Non-manifold edges are also included because they can be useful when
inspecting imperfect STL geometry.

### Hidden-edge removal

The model is rendered as an opaque, very light surface. The surface writes
to the depth buffer, so lines behind the visible surface are occluded.

The edge actor is drawn over the surface with polygon-offset handling to
reduce depth-buffer conflicts.

### No mesh simplification

The script does not use `vtkQuadricDecimation` or any other simplification
filter. All original triangles remain in the surface mesh.

This avoids the geometric distortion and missing surface patches that can
result from aggressive simplification or triangle sampling.

## Command-line options

| Option | Default | Description |
|---|---|---|
| `folder` | Required | Input directory containing STL files |
| `-r`, `--recursive` | Off | Scan subdirectories recursively |
| `-o`, `--output` | Input directory | Separate output directory |
| `-j`, `--workers` | `4` | Number of parallel worker processes |
| `--azimuth` | `45` | Camera horizontal angle in degrees |
| `--elevation` | `25` | Camera vertical angle in degrees |
| `--quality` | `95` | JPEG quality, from 1 to 100 |
| `--feature-angle` | `30` | Sharp-edge threshold in degrees |
| `--edge-width` | `2.0` | Feature-line width |
| `--edge-color` | `0,0,0` | Edge RGB values, each from 0 to 1 |
| `--surface-color` | `0.93,0.93,0.93` | Surface RGB values, each from 0 to 1 |
| `--multisamples` | `4` | VTK multisampling level; use 0 to disable |
| `--verbose` | Off | Print full tracebacks for failed files |

### Feature-angle examples

A smaller angle displays more edges:

```powershell
python stl2jpg.py "M:\STL" -r -o "M:\STL_PREVIEWS" --feature-angle 15
```

A larger angle suppresses more shallow edges:

```powershell
python stl2jpg.py "M:\STL" -r -o "M:\STL_PREVIEWS" --feature-angle 45
```

Suggested values:

| Angle | Typical result |
|---:|---|
| 15° | More detail; more edges |
| 30° | Balanced starting point |
| 45° | Cleaner, fewer internal edges |
| 60° | Only pronounced creases |

The best value depends on the geometry and tessellation quality of the STL
files. A curved surface represented by flat triangles can still produce
visible facet edges if the normal changes exceed the threshold.

### Edge width and color

Thicker lines:

```powershell
python stl2jpg.py "M:\STL" -r -o "M:\STL_PREVIEWS" --edge-width 2.5
```

Dark grey rather than black:

```powershell
python stl2jpg.py "M:\STL" -r -o "M:\STL_PREVIEWS" --edge-color 0.15,0.15,0.15
```

RGB values are floating-point values between 0 and 1, not 0–255.

### Surface color

The surface is intentionally almost white. It must remain opaque so that
the depth buffer can hide edges on the far side of the model.

For a slightly darker surface:

```powershell
python stl2jpg.py "M:\STL" -r -o "M:\STL_PREVIEWS" --surface-color 0.88,0.88,0.88
```

### Camera angle

Change the camera view:

```powershell
python stl2jpg.py "M:\STL" -r -o "M:\STL_PREVIEWS" --azimuth 60 --elevation 30
```

The camera uses parallel projection. This avoids perspective distortion and
keeps the model's proportions consistent.

### Multisampling

Multisampling can smooth line edges:

```powershell
python stl2jpg.py "M:\STL" -r -o "M:\STL_PREVIEWS" --multisamples 4
```

If the off-screen graphics driver does not support multisampling, try:

```powershell
python stl2jpg.py "M:\STL" -r -o "M:\STL_PREVIEWS" --multisamples 0
```

## Recommended command for a large collection

For the 1,305-file collection, start with:

```powershell
python stl2jpg.py "M:\STL" -r -o "M:\STL_PREVIEWS" --workers 4 --feature-angle 30 --edge-width 2
```

If memory use is too high, use:

```powershell
python stl2jpg.py "M:\STL" -r -o "M:\STL_PREVIEWS" --workers 2
```

## Output and failure handling

Each successful input file produces a JPG with the same base filename.

The script prints a completion line for each file, including the original
triangle count. Files that fail are reported and do not stop the rest of the
batch.

Use `--verbose` to display a full Python traceback for failures:

```powershell
python stl2jpg.py "M:\STL" -r -o "M:\STL_PREVIEWS" --verbose
```

The process exit code is:

- `0` when all files were rendered successfully.
- `1` when one or more files failed.

## Limitations and troubleshooting

### Some sharp edges are missing

Reduce the feature-angle threshold:

```powershell
--feature-angle 15
```

### Too many triangulation lines are visible

Increase the threshold:

```powershell
--feature-angle 45
```

### Lines are too faint

Increase line width and use black:

```powershell
--edge-width 2.5 --edge-color 0,0,0
```

### Rear edges are visible

The opaque surface and depth buffer normally hide rear edges. If this does
not work on a particular graphics backend, check the VTK/OpenGL environment
and try changing the multisampling setting.

### Memory usage is high

Reduce the number of workers. This script preserves the complete original
mesh in memory for each active worker; it is not a streaming STL renderer.

### A model has inconsistent or damaged topology

Feature and silhouette extraction depends on mesh connectivity and face
orientation. STL files with duplicate vertices that do not merge cleanly,
overlapping shells, degenerate triangles, or inconsistent normals can produce
unexpected edges. The script deliberately does not repair or simplify such
geometry because doing so could change the model.

## Files

- `stl2jpg.py` — batch STL renderer.
- `README.md` — this documentation.
