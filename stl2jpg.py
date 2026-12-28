#!/usr/bin/env python3
"""
STL to JPG CAD-style feature-edge renderer.

The script renders original STL geometry without mesh simplification or
triangle sampling. It produces an unshaded, white-background preview with:
- camera-dependent silhouette edges,
- sharp feature edges,
- open boundary edges,
- hidden edges occluded by the opaque surface,
- optional inlaid filename/archive label in the bottom-right corner.

It can also optionally scan .zip and .rar archives for .stl files, extract
them without overwriting existing files, render them, and delete the extracted
temporary files after generation.

Parallel execution uses separate worker PROCESSES, not Python threads.
This is intentional: VTK rendering and OpenGL contexts are not reliably
thread-safe across concurrent rendering threads. Each process owns its
own VTK pipeline and rendering context.

Requirements:
    pip install vtk
    Optional for .rar support: pip install rarfile (plus unrar/bsdtar/7z on PATH)

Example:
    python stl2jpg.py "M:\\STL" -r -o "M:\\STL_PREVIEWS"
    python stl2jpg.py "M:\\STL" -r --archives -o "M:\\STL_PREVIEWS"
"""

import argparse
import concurrent.futures
import gc
import math
import os
import shutil
import sys
import traceback
import zipfile
from pathlib import Path

import vtk

try:
    import rarfile
except ImportError:
    rarfile = None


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

TEXT_COLOR = (0.0, 0.0, 0.0)
TEXT_HEIGHT = 20
TEXT_MARGIN = 5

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
# Inlaid text overlay
# ---------------------------------------------------------------------------

def add_text_overlay(renderer, label_text, text_color, text_height=TEXT_HEIGHT, margin=TEXT_MARGIN):
    """
    Add a 2D text label anchored to the bottom-right corner using AddViewProp()
    for compatibility with vtkOpenGLRenderer across VTK versions.
    """
    text_actor = vtk.vtkTextActor()
    text_actor.SetInput(label_text)

    # Anchor bottom-right corner 5 px inside image edges.
    text_actor.SetPosition(IMAGE_WIDTH - margin, margin)

    text_prop = text_actor.GetTextProperty()
    text_prop.SetFontFamilyToArial()
    text_prop.SetFontSize(int(text_height))
    text_prop.SetColor(*text_color)
    text_prop.SetJustificationToRight()
    text_prop.SetVerticalJustificationToBottom()
    text_prop.ShadowOff()

    # Use AddViewProp() rather than AddActor2D() to avoid AttributeError on
    # vtkmodules.vtkRenderingOpenGL2.vtkOpenGLRenderer.
    renderer.AddViewProp(text_actor)
    return text_actor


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
    label_text=None,
    text_color=TEXT_COLOR,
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

    text_actor = None
    if label_text:
        text_actor = add_text_overlay(
            renderer,
            label_text,
            text_color,
            text_height=TEXT_HEIGHT,
            margin=TEXT_MARGIN,
        )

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
        text_actor = None
        edge_pipeline = None


# ---------------------------------------------------------------------------
# Archive extraction helpers
# ---------------------------------------------------------------------------

def _get_unique_extract_path(target_dir, filename):
    """
    Return a path inside target_dir for filename that does not overwrite an
    existing file.
    """
    candidate = target_dir / filename
    if not candidate.exists():
        return candidate

    stem = Path(filename).stem
    suffix = Path(filename).suffix
    counter = 1
    while True:
        candidate = target_dir / "{}_{}{}".format(stem, counter, suffix)
        if not candidate.exists():
            return candidate
        counter += 1


def extract_archive_member(archive_path, member_name):
    """
    Extract a single STL entry from a .zip or .rar archive into the archive's
    directory without overwriting any existing file. Returns the extracted Path.
    """
    target_dir = archive_path.parent
    member_basename = Path(member_name.replace("\\", "/")).name
    extract_path = _get_unique_extract_path(target_dir, member_basename)

    ext = archive_path.suffix.lower()
    if ext == ".zip":
        with zipfile.ZipFile(archive_path, "r") as zf:
            with zf.open(member_name, "r") as src, open(extract_path, "xb") as dst:
                shutil.copyfileobj(src, dst)
    elif ext == ".rar":
        if rarfile is None:
            raise RuntimeError(
                "RAR support requires the 'rarfile' package (pip install rarfile)."
            )
        with rarfile.RarFile(archive_path, "r") as rf:
            with rf.open(member_name, "r") as src, open(extract_path, "xb") as dst:
                shutil.copyfileobj(src, dst)
    else:
        raise RuntimeError("Unsupported archive format: {}".format(ext))

    return extract_path


# ---------------------------------------------------------------------------
# Per-file worker
# ---------------------------------------------------------------------------

def process_one(job):
    """Top-level function so it can be called by Windows worker processes."""
    (
        input_name,
        output_name,
        archive_member,
        display_name,
        archive_display_name,
        azimuth,
        elevation,
        quality,
        feature_angle,
        edge_color,
        edge_width,
        surface_color,
        multisamples,
        show_text,
        text_color,
    ) = job

    input_path = Path(input_name)
    output_file = Path(output_name)
    extracted_file = None

    reader = None
    mesh = None

    try:
        output_file.parent.mkdir(parents=True, exist_ok=True)

        if archive_member is not None:
            extracted_file = extract_archive_member(input_path, archive_member)
            stl_to_load = extracted_file
        else:
            stl_to_load = input_path

        reader, mesh = load_stl(stl_to_load)
        triangle_count = mesh.GetNumberOfPolys()

        label_text = None
        if show_text:
            if archive_display_name:
                label_text = "{}\n{}".format(archive_display_name, display_name)
            else:
                label_text = display_name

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
            label_text=label_text,
            text_color=text_color,
        )

        return {
            "ok": True,
            "input": display_name,
            "archive": archive_display_name,
            "output": str(output_file),
            "triangles": triangle_count,
        }

    except Exception as exc:
        return {
            "ok": False,
            "input": display_name,
            "archive": archive_display_name,
            "error": str(exc),
            "traceback": traceback.format_exc(),
        }

    finally:
        mesh = None
        reader = None
        if extracted_file is not None and extracted_file.exists():
            try:
                extracted_file.unlink()
            except OSError:
                pass
        gc.collect()


# ---------------------------------------------------------------------------
# CLI helpers
# ---------------------------------------------------------------------------

def find_inputs(folder, recursive, output_folder=None, include_archives=False):
    """
    Find standalone .stl files and (optionally) .stl entries inside .zip/.rar
    archives. Returns a list of dicts describing each job source.
    """
    iterator = folder.rglob("*") if recursive else folder.glob("*")
    items = []
    skipped_rar_archives = 0

    output_resolved = output_folder.resolve() if output_folder else None

    for path in iterator:
        if not path.is_file():
            continue

        # Avoid re-processing input files if the output folder is inside
        # the input tree.
        if output_resolved is not None:
            try:
                path.resolve().relative_to(output_resolved)
                continue
            except ValueError:
                pass

        suffix = path.suffix.lower()

        if suffix == ".stl":
            items.append({
                "source_path": path,
                "archive_member": None,
                "display_name": path.name,
                "archive_display_name": None,
            })
        elif include_archives and suffix == ".zip":
            try:
                with zipfile.ZipFile(path, "r") as zf:
                    for info in zf.infolist():
                        if info.is_dir():
                            continue
                        member_name = info.filename
                        if member_name.lower().endswith(".stl"):
                            base = Path(member_name.replace("\\", "/")).name
                            items.append({
                                "source_path": path,
                                "archive_member": member_name,
                                "display_name": base,
                                "archive_display_name": path.name,
                            })
            except Exception as exc:
                print("Warning: Could not read ZIP {}: {}".format(path.name, exc))
        elif include_archives and suffix == ".rar":
            if rarfile is None:
                skipped_rar_archives += 1
                continue
            try:
                with rarfile.RarFile(path, "r") as rf:
                    for info in rf.infolist():
                        if info.is_dir():
                            continue
                        member_name = info.filename
                        if member_name.lower().endswith(".stl"):
                            base = Path(member_name.replace("\\", "/")).name
                            items.append({
                                "source_path": path,
                                "archive_member": member_name,
                                "display_name": base,
                                "archive_display_name": path.name,
                            })
            except Exception as exc:
                print("Warning: Could not read RAR {}: {}".format(path.name, exc))

    if skipped_rar_archives:
        print(
            "Warning: Found {} .rar archive(s), but 'rarfile' is not installed. "
            "Run: pip install rarfile".format(skipped_rar_archives)
        )

    items.sort(
        key=lambda x: (
            str(x["source_path"]).lower(),
            (x["archive_member"] or "").lower(),
        )
    )
    return items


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


def build_output_path(item, input_folder, output_folder, recursive):
    source_path = item["source_path"]
    archive_member = item["archive_member"]

    if archive_member is None:
        if output_folder is None:
            return source_path.with_suffix(".jpg")
        if recursive:
            relative = source_path.relative_to(input_folder)
            return (output_folder / relative).with_suffix(".jpg")
        return output_folder / (source_path.stem + ".jpg")

    # For archive entries, name the output using the archive stem + member stem
    # to avoid collisions across different archives or folders.
    member_stem = Path(archive_member.replace("\\", "/")).stem
    jpg_name = "{}__{}.jpg".format(source_path.stem, member_stem)

    if output_folder is None:
        return source_path.parent / jpg_name

    if recursive:
        relative_dir = source_path.parent.relative_to(input_folder)
        return output_folder / relative_dir / jpg_name

    return output_folder / jpg_name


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
        "--archives",
        action="store_true",
        help="Also search for .stl files inside .zip and .rar archives.",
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
        "--no-text",
        action="store_true",
        help="Disable the inlaid filename text in the bottom-right corner.",
    )
    parser.add_argument(
        "--text-color",
        type=parse_color,
        default=TEXT_COLOR,
        help="Inlaid text RGB values from 0 to 1 (default: 0,0,0).",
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

    items = find_inputs(
        input_folder,
        args.recursive,
        output_folder,
        include_archives=args.archives,
    )

    if not items:
        print("No STL files found.")
        return 0

    show_text = not args.no_text

    print("STL CAD feature-edge renderer")
    print("VTK version:    {}".format(vtk.vtkVersion.GetVTKVersion()))
    print("Input:          {}".format(input_folder))
    print("Output:         {}".format(output_folder or input_folder))
    print("Files:          {}".format(len(items)))
    print("Archives:       {}".format("enabled (.zip, .rar)" if args.archives else "disabled"))
    print("Inlaid text:    {}".format("enabled" if show_text else "disabled"))
    print("Resolution:     {}x{}".format(IMAGE_WIDTH, IMAGE_HEIGHT))
    print("Workers:        {}".format(args.workers))
    print("Feature angle:  {} degrees".format(args.feature_angle))
    print("Edge width:     {}".format(args.edge_width))
    print("Simplification: disabled (original geometry)")
    print()

    jobs = []
    for item in items:
        output_file = build_output_path(
            item, input_folder, output_folder, args.recursive
        )
        jobs.append((
            str(item["source_path"]),
            str(output_file),
            item["archive_member"],
            item["display_name"],
            item["archive_display_name"],
            args.azimuth,
            args.elevation,
            args.quality,
            args.feature_angle,
            args.edge_color,
            args.edge_width,
            args.surface_color,
            args.multisamples,
            show_text,
            args.text_color,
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
            executor.submit(process_one, job): (job[3], job[4])
            for job in jobs
        }

        completed = 0

        for future in concurrent.futures.as_completed(future_map):
            completed += 1
            display_name, archive_name = future_map[future]

            try:
                result = future.result()
            except Exception as exc:
                result = {
                    "ok": False,
                    "input": display_name,
                    "archive": archive_name,
                    "error": "Worker process failed: {}".format(exc),
                    "traceback": traceback.format_exc(),
                }

            label = (
                "{} [{}]".format(result["input"], result["archive"])
                if result.get("archive")
                else result["input"]
            )

            if result["ok"]:
                rendered += 1
                total_triangles += result["triangles"]
                print(
                    "[{}/{}] {} ... OK ({:,} triangles)".format(
                        completed,
                        len(items),
                        label,
                        result["triangles"],
                    ),
                    flush=True,
                )
            else:
                failed += 1
                print(
                    "[{}/{}] {} ... FAILED: {}".format(
                        completed,
                        len(items),
                        label,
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