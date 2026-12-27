#!/usr/bin/env python3
"""
STL to JPG CAD-style feature-edge renderer.

The script renders original STL geometry without mesh simplification or
triangle sampling. It produces an unshaded, white-background preview with:
- camera-dependent silhouette edges,
- sharp feature edges,
- open boundary edges,
- hidden edges occluded by the opaque surface.

Parallel execution uses separate worker PROCESSES, not Python threads.
This is intentional: VTK rendering and OpenGL contexts are not reliably
thread-safe across concurrent rendering threads. Each process owns its
own VTK pipeline and rendering context.

Requirements:
    pip install vtk

Example:
    python stl2jpg.py "M:\\STL" -r -o "M:\\STL_PREVIEWS"
"""

import argparse
import concurrent.futures
import gc
import math
import os
import sys
import traceback
from pathlib import Path

import vtk


# ---------------------------------------------------------------------------
# Defaults
# ---------------------------------------------------------------------------

IMAGE_WIDTH = 1024
IMAGE_HEIGHT = 768
JPEG_QUALITY = 95

IMAGE_FILL_FACTOR = 0.94
CAMERA_AZIMUTH = 45.0
CAMERA_ELEVATION = 25.0

BACKGROUND_COLOR = (1.0, 1.0, 1.0)
SURFACE_COLOR = (0.93, 0.93, 0.93)
EDGE_COLOR = (0.0, 0.0, 0.0)

EDGE_WIDTH = 2.0
FEATURE_ANGLE = 30.0

DEFAULT_WORKERS = 4


# ---------------------------------------------------------------------------
# Vector helpers
# ---------------------------------------------------------------------------

def dot(a, b):
    return sum(a[i] * b[i] for i in range(3))


def subtract(a, b):
    return tuple(a[i] - b[i] for i in range(3))


def add(a, b):
    return tuple(a[i] + b[i] for i in range(3))


def scale(v, s):
    return tuple(x * s for x in v)


def cross(a, b):
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def normalize(v):
    length = math.sqrt(dot(v, v))
    if length < 1e-12:
        return (0.0, 0.0, 1.0)
    return scale(v, 1.0 / length)


# ---------------------------------------------------------------------------
# STL loading
# ---------------------------------------------------------------------------

def load_stl(filename):
    """Load an STL without decimation or triangle sampling."""
    reader = vtk.vtkSTLReader()
    reader.SetFileName(str(filename))

    # STL stores triangle vertices independently. Merging coincident points
    # reconstructs adjacency needed by feature-edge extraction.
    reader.MergingOn()
    reader.Update()

    mesh = vtk.vtkPolyData()
    mesh.DeepCopy(reader.GetOutput())

    if mesh.GetNumberOfPolys() == 0:
        raise RuntimeError("STL contains no triangles.")

    return reader, mesh


# ---------------------------------------------------------------------------
# Camera setup
# ---------------------------------------------------------------------------

def configure_camera(renderer, bounds, azimuth, elevation):
    xmin, xmax, ymin, ymax, zmin, zmax = bounds

    center = (
        (xmin + xmax) / 2.0,
        (ymin + ymax) / 2.0,
        (zmin + zmax) / 2.0,
    )

    az = math.radians(azimuth)
    el = math.radians(elevation)

    camera_offset = (
        math.cos(el) * math.cos(az),
        math.cos(el) * math.sin(az),
        math.sin(el),
    )

    view_direction = scale(camera_offset, -1.0)
    up_reference = (0.0, 0.0, 1.0)

    if abs(dot(view_direction, up_reference)) > 0.98:
        up_reference = (0.0, 1.0, 0.0)

    right = normalize(cross(view_direction, up_reference))
    camera_up = normalize(cross(right, view_direction))

    diagonal = math.sqrt(
        (xmax - xmin) ** 2
        + (ymax - ymin) ** 2
        + (zmax - zmin) ** 2
    )

    camera = renderer.GetActiveCamera()
    camera.SetFocalPoint(*center)
    camera.SetPosition(
        *add(center, scale(camera_offset, max(diagonal * 3.0, 1.0)))
    )
    camera.SetViewUp(*camera_up)
    camera.SetParallelProjection(1)

    # Fit the projected bounding-box corners, rather than stretching axes.
    half_width = 0.0
    half_height = 0.0

    for x in (xmin, xmax):
        for y in (ymin, ymax):
            for z in (zmin, zmax):
                relative = subtract((x, y, z), center)
                half_width = max(half_width, abs(dot(relative, right)))
                half_height = max(half_height, abs(dot(relative, camera_up)))

    aspect = float(IMAGE_WIDTH) / float(IMAGE_HEIGHT)
    parallel_scale = max(half_height, half_width / aspect, 0.001)
    camera.SetParallelScale(parallel_scale / IMAGE_FILL_FACTOR)

    renderer.ResetCameraClippingRange()
    return camera


# ---------------------------------------------------------------------------
# Feature-edge extraction
# ---------------------------------------------------------------------------

def create_feature_edges(mesh, camera, feature_angle):
    """
    Return a pipeline containing sharp/boundary edges and view silhouettes.

    The silhouette filter uses the supplied camera. Its default direction is
    camera-origin mode; no version-specific SetDirection... call is needed.
    """
    feature_filter = vtk.vtkFeatureEdges()
    feature_filter.SetInputData(mesh)
    feature_filter.BoundaryEdgesOn()
    feature_filter.FeatureEdgesOn()
    feature_filter.ManifoldEdgesOff()
    feature_filter.NonManifoldEdgesOn()
    feature_filter.SetFeatureAngle(feature_angle)
    feature_filter.ColoringOff()
    feature_filter.Update()

    normals = vtk.vtkPolyDataNormals()
    normals.SetInputData(mesh)
    normals.ComputePointNormalsOff()
    normals.ComputeCellNormalsOn()
    normals.ConsistencyOn()
    normals.AutoOrientNormalsOn()
    normals.SplittingOff()
    normals.Update()

    silhouette = vtk.vtkPolyDataSilhouette()
    silhouette.SetInputConnection(normals.GetOutputPort())
    silhouette.SetCamera(camera)
    silhouette.SetBorderEdges(True)
    silhouette.Update()

    append = vtk.vtkAppendPolyData()
    append.AddInputConnection(feature_filter.GetOutputPort())
    append.AddInputConnection(silhouette.GetOutputPort())
    append.Update()

    clean = vtk.vtkCleanPolyData()
    clean.SetInputConnection(append.GetOutputPort())
    clean.Update()

    return feature_filter, normals, silhouette, append, clean


# ---------------------------------------------------------------------------
# Rendering
# ---------------------------------------------------------------------------

def render_mesh(
    mesh,
    output_file,
    azimuth,
    elevation,
    quality,
    feature_angle,
    edge_color,
    edge_width,
    surface_color,
    multisamples,
):
    renderer = vtk.vtkRenderer()
    renderer.SetBackground(*BACKGROUND_COLOR)

    # Opaque, unshaded model surface. It writes depth so rear edges are hidden.
    surface_mapper = vtk.vtkPolyDataMapper()
    surface_mapper.SetInputData(mesh)
    surface_mapper.ScalarVisibilityOff()

    surface_actor = vtk.vtkActor()
    surface_actor.SetMapper(surface_mapper)

    surface_prop = surface_actor.GetProperty()
    surface_prop.SetRepresentationToSurface()
    surface_prop.SetColor(*surface_color)
    surface_prop.LightingOff()
    surface_prop.SetAmbient(1.0)
    surface_prop.SetDiffuse(0.0)
    surface_prop.SetSpecular(0.0)
    surface_prop.SetOpacity(1.0)

    renderer.AddActor(surface_actor)

    camera = configure_camera(
        renderer, mesh.GetBounds(), azimuth, elevation
    )

    edge_pipeline = create_feature_edges(mesh, camera, feature_angle)

    edge_mapper = vtk.vtkPolyDataMapper()
    edge_mapper.SetInputConnection(edge_pipeline[-1].GetOutputPort())
    edge_mapper.ScalarVisibilityOff()

    edge_actor = vtk.vtkActor()
    edge_actor.SetMapper(edge_mapper)

    edge_prop = edge_actor.GetProperty()
    edge_prop.SetColor(*edge_color)
    edge_prop.SetLineWidth(edge_width)
    edge_prop.LightingOff()
    edge_prop.SetOpacity(1.0)

    # Draw polygon edges slightly in front of the surface to reduce
    # depth-buffer conflicts. Positive polygon offset pushes polygons back.
    vtk.vtkMapper.SetResolveCoincidentTopologyToPolygonOffset()
    vtk.vtkMapper.SetResolveCoincidentTopologyPolygonOffsetParameters(1.0, 1.0)

    renderer.AddActor(edge_actor)

    window = vtk.vtkRenderWindow()
    window.SetOffScreenRendering(1)
    window.SetSize(IMAGE_WIDTH, IMAGE_HEIGHT)
    window.SetMultiSamples(multisamples)
    window.AddRenderer(renderer)

    try:
        window.Render()

        capture = vtk.vtkWindowToImageFilter()
        capture.SetInput(window)
        capture.SetInputBufferTypeToRGB()
        capture.ReadFrontBufferOff()
        capture.Update()

        writer = vtk.vtkJPEGWriter()
        writer.SetFileName(str(output_file))
        writer.SetQuality(quality)
        writer.SetInputConnection(capture.GetOutputPort())
        writer.Write()

        if not output_file.exists() or output_file.stat().st_size == 0:
            raise RuntimeError("JPG output was not created.")

    finally:
        window.Finalize()
        edge_pipeline = None


# ---------------------------------------------------------------------------
# Per-file worker
# ---------------------------------------------------------------------------

def process_one(job):
    """Top-level function so it can be called by Windows worker processes."""
    (
        input_name,
        output_name,
        azimuth,
        elevation,
        quality,
        feature_angle,
        edge_color,
        edge_width,
        surface_color,
        multisamples,
    ) = job

    input_file = Path(input_name)
    output_file = Path(output_name)

    reader = None
    mesh = None

    try:
        output_file.parent.mkdir(parents=True, exist_ok=True)
        reader, mesh = load_stl(input_file)
        triangle_count = mesh.GetNumberOfPolys()

        render_mesh(
            mesh,
            output_file,
            azimuth,
            elevation,
            quality,
            feature_angle,
            edge_color,
            edge_width,
            surface_color,
            multisamples,
        )

        return {
            "ok": True,
            "input": str(input_file),
            "output": str(output_file),
            "triangles": triangle_count,
        }

    except Exception as exc:
        return {
            "ok": False,
            "input": str(input_file),
            "error": str(exc),
            "traceback": traceback.format_exc(),
        }

    finally:
        mesh = None
        reader = None
        gc.collect()


# ---------------------------------------------------------------------------
# CLI helpers
# ---------------------------------------------------------------------------

def find_stl_files(folder, recursive, output_folder=None):
    iterator = folder.rglob("*") if recursive else folder.glob("*")
    result = []

    output_resolved = output_folder.resolve() if output_folder else None

    for path in iterator:
        if not path.is_file() or path.suffix.lower() != ".stl":
            continue

        # Avoid re-processing input files if the output folder is inside
        # the input tree and happens to contain STL files.
        if output_resolved is not None:
            try:
                path.resolve().relative_to(output_resolved)
                continue
            except ValueError:
                pass

        result.append(path)

    return sorted(result, key=lambda p: str(p).lower())


def parse_color(value):
    try:
        values = tuple(float(part.strip()) for part in value.split(","))
        if len(values) != 3 or any(v < 0.0 or v > 1.0 for v in values):
            raise ValueError()
        return values
    except ValueError:
        raise argparse.ArgumentTypeError(
            "Color must be three comma-separated values from 0 to 1."
        )


def build_output_path(input_file, input_folder, output_folder, recursive):
    if output_folder is None:
        return input_file.with_suffix(".jpg")

    if recursive:
        relative = input_file.relative_to(input_folder)
        return (output_folder / relative).with_suffix(".jpg")

    return output_folder / (input_file.stem + ".jpg")


def main():
    parser = argparse.ArgumentParser(
        description="Render STL files as CAD-style feature-edge JPG previews."
    )

    parser.add_argument("folder", help="Folder containing STL files.")

    parser.add_argument(
        "-r", "--recursive",
        action="store_true",
        help="Scan subfolders recursively.",
    )
    parser.add_argument(
        "-o", "--output",
        help="Output directory. Defaults to the input directory.",
    )
    parser.add_argument(
        "-j", "--workers",
        type=int,
        default=DEFAULT_WORKERS,
        help="Number of parallel worker processes (default: %(default)s).",
    )
    parser.add_argument(
        "--azimuth",
        type=float,
        default=CAMERA_AZIMUTH,
        help="Camera azimuth in degrees (default: %(default)s).",
    )
    parser.add_argument(
        "--elevation",
        type=float,
        default=CAMERA_ELEVATION,
        help="Camera elevation in degrees (default: %(default)s).",
    )
    parser.add_argument(
        "--quality",
        type=int,
        default=JPEG_QUALITY,
        help="JPEG quality, 1-100 (default: %(default)s).",
    )
    parser.add_argument(
        "--feature-angle",
        type=float,
        default=FEATURE_ANGLE,
        help="Sharp-edge threshold in degrees (default: %(default)s).",
    )
    parser.add_argument(
        "--edge-width",
        type=float,
        default=EDGE_WIDTH,
        help="Feature-line width in pixels (default: %(default)s).",
    )
    parser.add_argument(
        "--edge-color",
        type=parse_color,
        default=EDGE_COLOR,
        help="Edge RGB values from 0 to 1 (default: 0,0,0).",
    )
    parser.add_argument(
        "--surface-color",
        type=parse_color,
        default=SURFACE_COLOR,
        help="Surface RGB values from 0 to 1 (default: 0.93,0.93,0.93).",
    )
    parser.add_argument(
        "--multisamples",
        type=int,
        default=4,
        help="VTK multisampling level (default: 4; use 0 to disable).",
    )
    parser.add_argument(
        "--verbose",
        action="store_true",
        help="Print full error tracebacks for failed files.",
    )

    args = parser.parse_args()

    input_folder = Path(args.folder).resolve()
    if not input_folder.is_dir():
        parser.error("Input folder does not exist: {}".format(input_folder))

    if args.workers < 1:
        parser.error("--workers must be at least 1.")
    if not 1 <= args.quality <= 100:
        parser.error("--quality must be between 1 and 100.")
    if not 0 <= args.feature_angle <= 180:
        parser.error("--feature-angle must be between 0 and 180.")
    if args.edge_width <= 0:
        parser.error("--edge-width must be positive.")
    if args.multisamples < 0:
        parser.error("--multisamples cannot be negative.")

    output_folder = Path(args.output).resolve() if args.output else None

    files = find_stl_files(
        input_folder,
        args.recursive,
        output_folder,
    )

    if not files:
        print("No STL files found.")
        return 0

    print("STL CAD feature-edge renderer")
    print("VTK version:    {}".format(vtk.vtkVersion.GetVTKVersion()))
    print("Input:          {}".format(input_folder))
    print("Output:         {}".format(output_folder or input_folder))
    print("Files:          {}".format(len(files)))
    print("Resolution:     {}x{}".format(IMAGE_WIDTH, IMAGE_HEIGHT))
    print("Workers:        {}".format(args.workers))
    print("Feature angle:  {} degrees".format(args.feature_angle))
    print("Edge width:     {}".format(args.edge_width))
    print("Simplification: disabled (original geometry)")
    print()

    jobs = []
    for input_file in files:
        output_file = build_output_path(
            input_file, input_folder, output_folder, args.recursive
        )
        jobs.append((
            str(input_file),
            str(output_file),
            args.azimuth,
            args.elevation,
            args.quality,
            args.feature_angle,
            args.edge_color,
            args.edge_width,
            args.surface_color,
            args.multisamples,
        ))

    rendered = 0
    failed = 0
    total_triangles = 0

    # ProcessPoolExecutor is deliberate: each worker gets an isolated VTK
    # runtime and OpenGL context. This is more robust than concurrent VTK
    # rendering from Python threads, especially on Windows.
    with concurrent.futures.ProcessPoolExecutor(
        max_workers=args.workers
    ) as executor:

        future_map = {
            executor.submit(process_one, job): job[0]
            for job in jobs
        }

        completed = 0

        for future in concurrent.futures.as_completed(future_map):
            completed += 1
            input_name = future_map[future]

            try:
                result = future.result()
            except Exception as exc:
                result = {
                    "ok": False,
                    "input": input_name,
                    "error": "Worker process failed: {}".format(exc),
                    "traceback": traceback.format_exc(),
                }

            if result["ok"]:
                rendered += 1
                total_triangles += result["triangles"]
                print(
                    "[{}/{}] {} ... OK ({:,} triangles)".format(
                        completed,
                        len(files),
                        Path(result["input"]).name,
                        result["triangles"],
                    ),
                    flush=True,
                )
            else:
                failed += 1
                print(
                    "[{}/{}] {} ... FAILED: {}".format(
                        completed,
                        len(files),
                        Path(result["input"]).name,
                        result["error"],
                    ),
                    flush=True,
                )
                if args.verbose:
                    print(result.get("traceback", ""))

    print()
    print("=" * 60)
    print("Finished.")
    print("Rendered:           {}".format(rendered))
    print("Failed:             {}".format(failed))
    print("Original triangles: {:,}".format(total_triangles))
    print("=" * 60)

    return 1 if failed else 0


if __name__ == "__main__":
    # Required for Windows multiprocessing executable startup.
    sys.exit(main())
