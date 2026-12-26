
#!/usr/bin/env python3
"""
STL to JPG CAD-style feature-edge renderer.

Rendering:
- Original STL geometry, without decimation or triangle sampling.
- Camera-dependent silhouette edges.
- Sharp feature edges.
- Open mesh boundary edges.
- Hidden edges removed by the opaque surface.
- No shading or lighting.
- White background.
- Exact 1024x768 JPG output.

Requirements:
    pip install vtk
"""

import argparse
import gc
import math
import sys
import traceback
from pathlib import Path

import vtk


# ---------------------------------------------------------------------------
# Configuration
# ---------------------------------------------------------------------------

IMAGE_WIDTH = 1024
IMAGE_HEIGHT = 768
JPEG_QUALITY = 95

IMAGE_FILL_FACTOR = 0.94

CAMERA_AZIMUTH = 45.0
CAMERA_ELEVATION = 25.0

BACKGROUND_COLOR = (1.0, 1.0, 1.0)
SURFACE_COLOR = (0.97, 0.97, 0.97)
EDGE_COLOR = (0.08, 0.08, 0.08)

EDGE_WIDTH = 1.2

# Edges between faces with an angle greater than this are displayed.
FEATURE_ANGLE = 30.0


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

    reader = vtk.vtkSTLReader()
    reader.SetFileName(str(filename))

    # Merge coincident STL vertices to reconstruct connectivity.
    # This does not perform mesh simplification.
    reader.MergingOn()
    reader.Update()

    mesh = reader.GetOutput()

    if mesh is None or mesh.GetNumberOfPolys() == 0:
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

    offset = (
        math.cos(el) * math.cos(az),
        math.cos(el) * math.sin(az),
        math.sin(el),
    )

    view_direction = scale(offset, -1.0)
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
        *add(center, scale(offset, max(diagonal * 3.0, 1.0)))
    )
    camera.SetViewUp(*camera_up)
    camera.SetParallelProjection(1)

    # Project all eight bounding-box corners into camera coordinates.
    half_width = 0.0
    half_height = 0.0

    for x in (xmin, xmax):
        for y in (ymin, ymax):
            for z in (zmin, zmax):

                relative = subtract((x, y, z), center)

                px = abs(dot(relative, right))
                py = abs(dot(relative, camera_up))

                half_width = max(half_width, px)
                half_height = max(half_height, py)

    aspect = float(IMAGE_WIDTH) / IMAGE_HEIGHT

    parallel_scale = max(
        half_height,
        half_width / aspect,
        0.001,
    )

    camera.SetParallelScale(
        parallel_scale / IMAGE_FILL_FACTOR
    )

    renderer.ResetCameraClippingRange()

    return camera


# ---------------------------------------------------------------------------
# Feature-edge extraction
# ---------------------------------------------------------------------------

def create_feature_edges(mesh, camera, feature_angle):

    # Extract sharp edges and open boundaries.
    feature_filter = vtk.vtkFeatureEdges()
    feature_filter.SetInputData(mesh)

    feature_filter.BoundaryEdgesOn()
    feature_filter.FeatureEdgesOn()
    feature_filter.ManifoldEdgesOff()
    feature_filter.NonManifoldEdgesOn()

    feature_filter.SetFeatureAngle(feature_angle)
    feature_filter.ColoringOff()
    feature_filter.Update()

    # Calculate cell normals for camera-dependent silhouette extraction.
    normals = vtk.vtkPolyDataNormals()
    normals.SetInputData(mesh)
    normals.ComputePointNormalsOff()
    normals.ComputeCellNormalsOn()
    normals.ConsistencyOn()
    normals.AutoOrientNormalsOn()
    normals.SplittingOff()
    normals.Update()

    # Extract silhouette edges relative to the active camera.
    silhouette = vtk.vtkPolyDataSilhouette()
    silhouette.SetInputConnection(normals.GetOutputPort())

# Use the actual camera position to calculate silhouettes.
    silhouette.SetCamera(camera)
    silhouette.SetDirectionToCameraOrigin()

# Do not extract feature edges here:
# they are already handled by vtkFeatureEdges above.
    silhouette.SetEnableFeatureAngle(False)

    silhouette.SetBorderEdges(True)
    silhouette.Update()

    # Combine feature edges and silhouette edges.
    append = vtk.vtkAppendPolyData()
    append.AddInputConnection(feature_filter.GetOutputPort())
    append.AddInputConnection(silhouette.GetOutputPort())
    append.Update()

    # Remove duplicate lines where feature and silhouette edges overlap.
    clean = vtk.vtkCleanPolyData()
    clean.SetInputConnection(append.GetOutputPort())
    clean.Update()

    return (
        feature_filter,
        normals,
        silhouette,
        append,
        clean,
    )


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
):

    # Surface actor: opaque and completely unshaded.
    surface_mapper = vtk.vtkPolyDataMapper()
    surface_mapper.SetInputData(mesh)
    surface_mapper.ScalarVisibilityOff()

    surface_actor = vtk.vtkActor()
    surface_actor.SetMapper(surface_mapper)

    surface_property = surface_actor.GetProperty()
    surface_property.SetRepresentationToSurface()
    surface_property.SetColor(*surface_color)
    surface_property.LightingOff()
    surface_property.SetAmbient(1.0)
    surface_property.SetDiffuse(0.0)
    surface_property.SetSpecular(0.0)
    surface_property.SetOpacity(1.0)

    renderer = vtk.vtkRenderer()
    renderer.SetBackground(*BACKGROUND_COLOR)
    renderer.AddActor(surface_actor)

    # Configure the camera before calculating silhouettes.
    camera = configure_camera(
        renderer,
        mesh.GetBounds(),
        azimuth,
        elevation,
    )

    # Extract the CAD-style edges.
    edge_pipeline = create_feature_edges(
        mesh,
        camera,
        feature_angle,
    )

    edge_mapper = vtk.vtkPolyDataMapper()
    edge_mapper.SetInputConnection(edge_pipeline[-1].GetOutputPort())
    edge_mapper.ScalarVisibilityOff()

    # Offset line rendering slightly towards the camera to avoid
    # z-fighting with the polygon surface.
    # Enable depth offset to prevent z-fighting between
    # the opaque surface and the feature-edge lines.
    vtk.vtkMapper.SetResolveCoincidentTopologyToPolygonOffset()

    # Push polygon faces slightly behind their overlaid lines.
    vtk.vtkMapper.SetResolveCoincidentTopologyPolygonOffsetFaces(1)
    vtk.vtkMapper.SetResolveCoincidentTopologyPolygonOffsetParameters(
        1.0, 1.0
    )

    edge_actor = vtk.vtkActor()
    edge_actor.SetMapper(edge_mapper)

    edge_property = edge_actor.GetProperty()
    edge_property.SetColor(*edge_color)
    edge_property.SetLineWidth(edge_width)
    edge_property.LightingOff()
    edge_property.SetOpacity(1.0)

    renderer.AddActor(edge_actor)

    # Rendering.
    window = vtk.vtkRenderWindow()
    window.SetOffScreenRendering(1)
    window.SetSize(IMAGE_WIDTH, IMAGE_HEIGHT)
    window.SetMultiSamples(4)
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
# File processing
# ---------------------------------------------------------------------------

def process_file(
    input_file,
    output_file,
    azimuth,
    elevation,
    quality,
    feature_angle,
    edge_color,
    edge_width,
    surface_color,
):

    output_file.parent.mkdir(
        parents=True,
        exist_ok=True,
    )

    reader = None
    mesh = None

    try:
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
        )

        return triangle_count

    finally:
        mesh = None
        reader = None
        gc.collect()


# ---------------------------------------------------------------------------
# Batch processing
# ---------------------------------------------------------------------------

def find_stl_files(folder, recursive):

    files = folder.rglob("*") if recursive else folder.glob("*")

    return sorted(
        (
            p for p in files
            if p.is_file() and p.suffix.lower() == ".stl"
        ),
        key=lambda p: str(p).lower(),
    )


def parse_color(value):

    try:
        parts = tuple(float(x.strip()) for x in value.split(","))

        if len(parts) != 3:
            raise ValueError()

        if any(x < 0.0 or x > 1.0 for x in parts):
            raise ValueError()

        return parts

    except ValueError:
        raise argparse.ArgumentTypeError(
            "Color must be three comma-separated values from 0 to 1."
        )


# ---------------------------------------------------------------------------
# Main
# ---------------------------------------------------------------------------

def main():

    parser = argparse.ArgumentParser(
        description="Render STL files using CAD-style feature edges."
    )

    parser.add_argument(
        "folder",
        help="Input folder containing STL files.",
    )

    parser.add_argument(
        "-r", "--recursive",
        action="store_true",
        help="Scan subfolders recursively.",
    )

    parser.add_argument(
        "-o", "--output",
        help="Output folder. Defaults to the input folder.",
    )

    parser.add_argument(
        "--azimuth",
        type=float,
        default=CAMERA_AZIMUTH,
        help="Camera azimuth in degrees.",
    )

    parser.add_argument(
        "--elevation",
        type=float,
        default=CAMERA_ELEVATION,
        help="Camera elevation in degrees.",
    )

    parser.add_argument(
        "--quality",
        type=int,
        default=JPEG_QUALITY,
        help="JPG quality, 1-100.",
    )

    parser.add_argument(
        "--feature-angle",
        type=float,
        default=FEATURE_ANGLE,
        help="Minimum angle between faces for a sharp edge.",
    )

    parser.add_argument(
        "--edge-width",
        type=float,
        default=EDGE_WIDTH,
        help="Visible edge width in pixels.",
    )

    parser.add_argument(
        "--edge-color",
        type=parse_color,
        default=EDGE_COLOR,
        help="Edge RGB values from 0 to 1.",
    )

    parser.add_argument(
        "--surface-color",
        type=parse_color,
        default=SURFACE_COLOR,
        help="Surface RGB values from 0 to 1.",
    )

    parser.add_argument(
        "--verbose",
        action="store_true",
    )

    args = parser.parse_args()

    input_folder = Path(args.folder).resolve()

    if not input_folder.is_dir():
        parser.error("Input folder does not exist.")

    if not 1 <= args.quality <= 100:
        parser.error("--quality must be between 1 and 100.")

    if not 0 <= args.feature_angle <= 180:
        parser.error("--feature-angle must be between 0 and 180.")

    if args.edge_width <= 0:
        parser.error("--edge-width must be positive.")

    output_folder = (
        Path(args.output).resolve()
        if args.output
        else input_folder
    )

    files = find_stl_files(
        input_folder,
        args.recursive,
    )

    if not files:
        print("No STL files found.")
        return 0

    print("STL CAD feature-edge renderer")
    print("VTK version:   {}".format(vtk.vtkVersion.GetVTKVersion()))
    print("Input:         {}".format(input_folder))
    print("Output:        {}".format(output_folder))
    print("Files:         {}".format(len(files)))
    print("Resolution:    {}x{}".format(IMAGE_WIDTH, IMAGE_HEIGHT))
    print("Feature angle: {} degrees".format(args.feature_angle))
    print("Simplification: DISABLED")
    print()

    rendered = 0
    failed = 0
    total_triangles = 0

    for index, input_file in enumerate(files, 1):

        if args.output:
            if args.recursive:
                relative = input_file.relative_to(input_folder)
                output_file = (
                    output_folder / relative
                ).with_suffix(".jpg")
            else:
                output_file = (
                    output_folder / input_file.with_suffix(".jpg").name
                )
        else:
            output_file = input_file.with_suffix(".jpg")

        print(
            "[{}/{}] {} ... ".format(
                index,
                len(files),
                input_file.name,
            ),
            end="",
            flush=True,
        )

        try:
            if args.verbose:
                print()

            triangle_count = process_file(
                input_file,
                output_file,
                args.azimuth,
                args.elevation,
                args.quality,
                args.feature_angle,
                args.edge_color,
                args.edge_width,
                args.surface_color,
            )

            rendered += 1
            total_triangles += triangle_count

            print(
                "OK ({:,} triangles)".format(triangle_count)
            )

        except Exception as exc:
            failed += 1

            print("FAILED: {}".format(exc))

            if args.verbose:
                traceback.print_exc()

        finally:
            gc.collect()

    print()
    print("=" * 55)
    print("Finished.")
    print("Rendered:          {}".format(rendered))
    print("Failed:            {}".format(failed))
    print("Original triangles:{:>14,}".format(total_triangles))
    print("=" * 55)

    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
