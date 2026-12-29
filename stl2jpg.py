#!/usr/bin/env python3
r"""
STL to JPG CAD-style feature-edge renderer.

The script renders original STL geometry without mesh simplification or
triangle sampling. It produces an unshaded, white-background preview with:
- camera-dependent silhouette edges,
- sharp feature edges,
- open boundary edges,
- hidden edges occluded by the opaque surface,
- optional bottom-right inlaid text label (filename, plus archive name when
  extracted from a .zip or .rar archive),
- optional JSON index in the output folder to skip already-rendered files,
- optional JSON error log in the output folder to record failed files,
- graceful mid-run stop by pressing 'C' (saves index & error log safely),
- suppressed VTK C++ error output and debug/output windows,
- flat single-folder output (all JPGs written directly into the output folder).

Parallel execution uses separate worker PROCESSES, not Python threads.
Each process owns its own VTK pipeline and rendering context.

Requirements:
    pip install vtk
    Optional for .rar archives: pip install rarfile (plus 7z/unrar on PATH)

Example:
    python stl2jpg.py "M:\STL" -r -o "M:\STL_PREVIEWS"
    python stl2jpg.py "M:\STL" -r --scan-archives --prune-index -o "M:\STL_PREVIEWS"
"""

import argparse
import concurrent.futures
import gc
import json
import math
import os
import shutil
import subprocess
import sys
import traceback
import zipfile
from datetime import datetime, timezone
from pathlib import Path

import vtk

# Non-blocking keyboard detection on Windows (msvcrt) vs POSIX (select/termios)
if os.name == "nt":
    import msvcrt
else:
    import select
    import termios
    import tty

try:
    import rarfile
    HAS_RARFILE = True
except ImportError:
    rarfile = None
    HAS_RARFILE = False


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

TEXT_ENABLED = True
TEXT_COLOR = (0.0, 0.0, 0.0)
TEXT_HEIGHT_PX = 20
TEXT_MARGIN_PX = 5

DEFAULT_INDEX_NAME = "stl2jpg_index.json"
DEFAULT_ERRORS_NAME = "stl2jpg_errors.json"
DEFAULT_WORKERS = 4


# ---------------------------------------------------------------------------
# VTK output/error window suppression
# ---------------------------------------------------------------------------

def suppress_vtk_output():
    """Suppress VTK C++ error/warning prints and stop popup output windows."""
    vtk.vtkObject.GlobalWarningDisplayOff()
    try:
        vtk.vtkOutputWindow.SetGlobalWarningDisplay(0)
    except Exception:
        pass
    try:
        null_out = vtk.vtkOutputWindow()
        null_out.SetDisplayModeToNever()
        vtk.vtkOutputWindow.SetInstance(null_out)
    except Exception:
        try:
            file_out = vtk.vtkFileOutputWindow()
            file_out.SetFileName(os.devnull)
            vtk.vtkOutputWindow.SetInstance(file_out)
        except Exception:
            pass
    try:
        vtk.vtkLogger.SetStderrVerbosity(vtk.vtkLogger.VERBOSITY_OFF)
    except Exception:
        pass


# ---------------------------------------------------------------------------
# Non-blocking keyboard helper ('C' to cancel gracefully)
# ---------------------------------------------------------------------------

class CancelKeyMonitor:
    """Checks non-blockingly if the user pressed 'c' or 'C'."""

    def __init__(self):
        self._is_windows = os.name == "nt"
        self._fd = None
        self._old_settings = None
        self._enabled = False

    def __enter__(self):
        if self._is_windows:
            self._enabled = True
        else:
            try:
                if sys.stdin.isatty():
                    self._fd = sys.stdin.fileno()
                    self._old_settings = termios.tcgetattr(self._fd)
                    tty.setcbreak(self._fd)
                    self._enabled = True
            except Exception:
                self._enabled = False
        return self

    def __exit__(self, exc_type, exc, tb):
        if not self._is_windows and self._enabled and self._fd is not None and self._old_settings is not None:
            try:
                termios.tcsetattr(self._fd, termios.TCSADRAIN, self._old_settings)
            except Exception:
                pass

    def check_cancel(self):
        """Return True if 'c' or 'C' was pressed."""
        if not self._enabled:
            return False
        if self._is_windows:
            while msvcrt.kbhit():
                ch = msvcrt.getwch()
                if ch in ("c", "C"):
                    return True
            return False
        try:
            while select.select([sys.stdin], [], [], 0)[0]:
                ch = sys.stdin.read(1)
                if ch in ("c", "C"):
                    return True
        except Exception:
            pass
        return False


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
# JSON Index / Error-log helpers
# ---------------------------------------------------------------------------

def load_json_store(path):
    """Load an existing JSON store ({version, entries}) or return empty."""
    if path is None or not path.exists():
        return {"version": 1, "entries": {}}

    try:
        data = json.loads(path.read_text(encoding="utf-8"))
        if not isinstance(data, dict) or not isinstance(data.get("entries"), dict):
            return {"version": 1, "entries": {}}
        return data
    except Exception as exc:
        print(f"[WARN] Could not read {path}: {exc} (starting fresh)", flush=True)
        return {"version": 1, "entries": {}}


def save_json_store(path, data):
    """Atomically write a JSON store to disk."""
    if path is None:
        return
    path.parent.mkdir(parents=True, exist_ok=True)
    data["version"] = 1
    data["updated_at"] = datetime.now(timezone.utc).isoformat()
    tmp_path = path.with_suffix(path.suffix + ".tmp")
    tmp_path.write_text(
        json.dumps(data, indent=2, sort_keys=True),
        encoding="utf-8",
    )
    tmp_path.replace(path)


def prune_index_entries(entries, valid_keys, output_folder):
    """Remove index entries whose source was not found or whose output JPG is missing."""
    removed = []
    for key in list(entries.keys()):
        output_path = Path(key) if Path(key).is_absolute() else (output_folder / key)
        missing_source = key not in valid_keys
        missing_output = not output_path.exists() or output_path.stat().st_size == 0
        if missing_source or missing_output:
            removed.append(key)
            del entries[key]
    return removed


# ---------------------------------------------------------------------------
# STL loading
# ---------------------------------------------------------------------------

def load_stl(filename):
    """Load an STL without decimation or triangle sampling."""
    reader = vtk.vtkSTLReader()
    reader.SetFileName(str(filename))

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
# Inlaid text overlay helper
# ---------------------------------------------------------------------------

def create_text_actor(label_text, text_color, font_size, margin_px, image_width):
    """Create a bottom-right aligned vtkTextActor positioned margin_px from edges."""
    text_actor = vtk.vtkTextActor()
    text_actor.SetInput(label_text)

    prop = text_actor.GetTextProperty()
    prop.SetFontSize(int(font_size))
    prop.SetColor(*text_color)
    prop.SetFontFamilyToArial()
    prop.SetJustificationToRight()
    prop.SetVerticalJustificationToBottom()
    prop.SetOpacity(1.0)
    prop.SetLineSpacing(1.1)

    text_actor.SetPosition(image_width - margin_px, margin_px)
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

    camera = configure_camera(renderer, mesh.GetBounds(), azimuth, elevation)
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

    vtk.vtkMapper.SetResolveCoincidentTopologyToPolygonOffset()
    vtk.vtkMapper.SetResolveCoincidentTopologyPolygonOffsetParameters(1.0, 1.0)

    renderer.AddActor(edge_actor)

    if label_text:
        text_actor = create_text_actor(
            label_text=label_text,
            text_color=text_color,
            font_size=TEXT_HEIGHT_PX,
            margin_px=TEXT_MARGIN_PX,
            image_width=IMAGE_WIDTH,
        )
        renderer.AddViewProp(text_actor)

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
# Archive extraction helpers (.zip and .rar) — atomic write
# ---------------------------------------------------------------------------

def extract_zip_member(archive_path, member_name, target_path):
    """Atomically extract a ZIP member without overwriting an existing file."""
    if target_path.exists():
        return False
    target_path.parent.mkdir(parents=True, exist_ok=True)
    tmp_path = target_path.with_name(f".{target_path.name}.extracting")
    try:
        with zipfile.ZipFile(archive_path, "r") as zf:
            with zf.open(member_name, "r") as src, open(tmp_path, "wb") as dst:
                shutil.copyfileobj(src, dst)
        tmp_path.replace(target_path)
    except Exception:
        if tmp_path.exists():
            try:
                tmp_path.unlink()
            except OSError:
                pass
        raise
    return True


def extract_rar_member(archive_path, member_name, target_path):
    """Atomically extract a RAR member without overwriting an existing file."""
    if target_path.exists():
        return False
    target_path.parent.mkdir(parents=True, exist_ok=True)
    tmp_path = target_path.with_name(f".{target_path.name}.extracting")

    try:
        if HAS_RARFILE:
            with rarfile.RarFile(archive_path, "r") as rf:
                with rf.open(member_name) as src, open(tmp_path, "wb") as dst:
                    shutil.copyfileobj(src, dst)
            tmp_path.replace(target_path)
            return True

        seven_z = shutil.which("7z") or shutil.which("7za")
        if seven_z:
            tmp_dir = target_path.parent / f".extract_{target_path.stem}"
            tmp_dir.mkdir(parents=True, exist_ok=True)
            try:
                cmd = [
                    seven_z, "e", "-y",
                    f"-o{tmp_dir}",
                    str(archive_path),
                    member_name,
                ]
                subprocess.run(cmd, check=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
                extracted_file = tmp_dir / Path(member_name).name
                if not extracted_file.exists():
                    raise RuntimeError(
                        f"7z failed to extract '{member_name}' from '{archive_path.name}'."
                    )
                extracted_file.replace(target_path)
                return True
            finally:
                shutil.rmtree(tmp_dir, ignore_errors=True)

        raise RuntimeError("RAR extraction requires 'rarfile' (pip install rarfile) or '7z' on PATH.")
    except Exception:
        if tmp_path.exists():
            try:
                tmp_path.unlink()
            except OSError:
                pass
        raise


def list_archive_stls(archive_path):
    ext = archive_path.suffix.lower()
    stls = []

    if ext == ".zip":
        with zipfile.ZipFile(archive_path, "r") as zf:
            for info in zf.infolist():
                if not info.is_dir() and info.filename.lower().endswith(".stl"):
                    stls.append(info.filename)
    elif ext == ".rar":
        if HAS_RARFILE:
            with rarfile.RarFile(archive_path, "r") as rf:
                for info in rf.infolist():
                    if not info.isdir() and info.filename.lower().endswith(".stl"):
                        stls.append(info.filename)
        else:
            seven_z = shutil.which("7z") or shutil.which("7za")
            if not seven_z:
                raise RuntimeError("RAR scanning requires 'rarfile' (pip install rarfile) or '7z' on PATH.")
            proc = subprocess.run(
                [seven_z, "l", "-slt", str(archive_path)],
                check=True,
                capture_output=True,
                text=True,
            )
            for line in proc.stdout.splitlines():
                if line.startswith("Path = "):
                    candidate = line[len("Path = "):].strip()
                    if candidate.lower().endswith(".stl"):
                        stls.append(candidate)

    return sorted(stls, key=lambda s: s.lower())


# ---------------------------------------------------------------------------
# Per-file worker
# ---------------------------------------------------------------------------

def _init_worker():
    """Initializer run once per spawned worker process."""
    suppress_vtk_output()


def process_one(job):
    (
        input_name,
        output_name,
        index_key,
        azimuth,
        elevation,
        quality,
        feature_angle,
        edge_color,
        edge_width,
        surface_color,
        multisamples,
        label_enabled,
        text_color,
        archive_path_str,
        archive_member,
        verbose,
    ) = job

    input_file = Path(input_name)
    output_file = Path(output_name)
    archive_path = Path(archive_path_str) if archive_path_str else None
    extracted_here = False

    reader = None
    mesh = None

    try:
        output_file.parent.mkdir(parents=True, exist_ok=True)

        if archive_path is not None and archive_member is not None:
            ext = archive_path.suffix.lower()
            if ext == ".zip":
                extracted_here = extract_zip_member(archive_path, archive_member, input_file)
            elif ext == ".rar":
                extracted_here = extract_rar_member(archive_path, archive_member, input_file)
            else:
                raise RuntimeError(f"Unsupported archive format: {ext}")

        if verbose:
            origin = f"{input_file.name} (from {archive_path.name})" if archive_path else str(input_file)
            print(f"[LOAD] {origin}", flush=True)

        reader, mesh = load_stl(input_file)
        triangle_count = mesh.GetNumberOfPolys()

        label_text = None
        if label_enabled:
            stl_basename = input_file.name
            label_text = f"{stl_basename}\n{archive_path.name}" if archive_path else stl_basename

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
            "input": str(input_file),
            "output": str(output_file),
            "index_key": index_key,
            "triangles": triangle_count,
            "archive": archive_path.name if archive_path else None,
            "archive_member": archive_member,
        }

    except Exception as exc:
        return {
            "ok": False,
            "input": str(input_file),
            "index_key": index_key,
            "archive": archive_path.name if archive_path else None,
            "archive_member": archive_member,
            "error": str(exc),
            "traceback": traceback.format_exc(),
        }

    finally:
        mesh = None
        reader = None
        gc.collect()
        if extracted_here and input_file.exists():
            try:
                input_file.unlink()
            except OSError:
                pass


# ---------------------------------------------------------------------------
# CLI helpers
# ---------------------------------------------------------------------------

def is_under_path(path, parent):
    try:
        path.resolve().relative_to(parent.resolve())
        return True
    except ValueError:
        return False


def find_inputs(folder, recursive, output_folder=None, scan_archives=False):
    iterator = folder.rglob("*") if recursive else folder.glob("*")
    items = []
    output_resolved = output_folder.resolve() if output_folder else None

    for path in iterator:
        if not path.is_file():
            continue
        if output_resolved is not None and is_under_path(path, output_resolved):
            continue

        ext = path.suffix.lower()
        if ext == ".stl":
            items.append(("stl", path, None))
        elif scan_archives and ext in (".zip", ".rar"):
            try:
                members = list_archive_stls(path)
            except Exception as exc:
                print(f"[WARN] Could not inspect archive {path}: {exc}", flush=True)
                continue

            for member in members:
                member_name = Path(member).name
                extract_target = path.parent / member_name
                items.append(("archive", extract_target, (path, member)))

    return sorted(items, key=lambda x: (str(x[1]).lower(), str(x[2] or "").lower()))


def parse_color(value):
    try:
        values = tuple(float(part.strip()) for part in value.split(","))
        if len(values) != 3 or any(v < 0.0 or v > 1.0 for v in values):
            raise ValueError()
        return values
    except ValueError:
        raise argparse.ArgumentTypeError("Color must be three comma-separated values from 0 to 1.")


def build_output_path(input_file, output_folder):
    """Write all generated JPGs directly into the single output folder (flat)."""
    return output_folder / (input_file.stem + ".jpg")


def main():
    suppress_vtk_output()

    parser = argparse.ArgumentParser(description="Render STL files as CAD-style feature-edge JPG previews.")
    parser.add_argument("folder", help="Folder containing STL files (and optionally archives).")
    parser.add_argument("-r", "--recursive", action="store_true", help="Scan subfolders recursively.")
    parser.add_argument("-o", "--output", help="Output directory. Defaults to the input directory.")
    parser.add_argument("-j", "--workers", type=int, default=DEFAULT_WORKERS, help="Parallel worker processes.")
    parser.add_argument("--azimuth", type=float, default=CAMERA_AZIMUTH, help="Camera azimuth in degrees.")
    parser.add_argument("--elevation", type=float, default=CAMERA_ELEVATION, help="Camera elevation in degrees.")
    parser.add_argument("--quality", type=int, default=JPEG_QUALITY, help="JPEG quality, 1-100.")
    parser.add_argument("--feature-angle", type=float, default=FEATURE_ANGLE, help="Sharp-edge angle in degrees.")
    parser.add_argument("--edge-width", type=float, default=EDGE_WIDTH, help="Feature-line width in pixels.")
    parser.add_argument("--edge-color", type=parse_color, default=EDGE_COLOR, help="Edge RGB 0..1.")
    parser.add_argument("--surface-color", type=parse_color, default=SURFACE_COLOR, help="Surface RGB 0..1.")
    parser.add_argument("--no-text", action="store_true", help="Disable inlaid bottom-right text.")
    parser.add_argument("--text-color", type=parse_color, default=TEXT_COLOR, help="Text RGB 0..1 (default: 0,0,0).")
    parser.add_argument("--scan-archives", action="store_true", help="Search STL files inside *.zip and *.rar.")
    parser.add_argument("--index-file", help=f"Index JSON path (default: <output>/{DEFAULT_INDEX_NAME}).")
    parser.add_argument("--no-index", action="store_true", help="Disable index tracking/skipping.")
    parser.add_argument("--prune-index", action="store_true", help="Remove index entries whose source STL or output JPG no longer exists.")
    parser.add_argument("--errors-file", help=f"Error-log JSON path (default: <output>/{DEFAULT_ERRORS_NAME}).")
    parser.add_argument("--no-error-log", action="store_true", help="Disable writing failed items to stl2jpg_errors.json.")
    parser.add_argument("--skip-known-errors", action="store_true", help="Skip items previously recorded in the error log.")
    parser.add_argument("--force", action="store_true", help="Re-render files even if present in the index.")
    parser.add_argument("--multisamples", type=int, default=4, help="VTK multisampling level.")
    parser.add_argument("--verbose", action="store_true", help="Print active file before VTK load and full tracebacks on failure.")

    args = parser.parse_args()

    input_folder = Path(args.folder).resolve()
    if not input_folder.is_dir():
        parser.error(f"Input folder does not exist: {input_folder}")

    output_folder = Path(args.output).resolve() if args.output else input_folder
    label_enabled = not args.no_text

    index_path = None
    if not args.no_index:
        index_path = Path(args.index_file).resolve() if args.index_file else (output_folder / DEFAULT_INDEX_NAME)

    errors_path = None
    if not args.no_error_log:
        errors_path = Path(args.errors_file).resolve() if args.errors_file else (output_folder / DEFAULT_ERRORS_NAME)

    index_data = load_json_store(index_path)
    entries = index_data.setdefault("entries", {})

    error_data = load_json_store(errors_path)
    error_entries = error_data.setdefault("entries", {})

    items = find_inputs(input_folder, args.recursive, output_folder, scan_archives=args.scan_archives)

    valid_keys = set()
    item_outputs = []
    for kind, target_path, archive_info in items:
        output_file = build_output_path(target_path, output_folder)
        index_key = output_file.name
        valid_keys.add(index_key)
        item_outputs.append((kind, target_path, archive_info, output_file, index_key))

    pruned_count = 0
    if args.prune_index and index_path is not None:
        removed = prune_index_entries(entries, valid_keys, output_folder)
        pruned_count = len(removed)
        if pruned_count:
            print(f"Pruned {pruned_count} stale index entr{'y' if pruned_count == 1 else 'ies'}.")

    if not item_outputs:
        if pruned_count:
            save_json_store(index_path, index_data)
        print("No STL files found.")
        return 0

    jobs = []
    skipped_indexed = 0
    skipped_errors = 0

    for kind, target_path, archive_info, output_file, index_key in item_outputs:
        if (
            index_path is not None
            and not args.force
            and index_key in entries
            and output_file.exists()
            and output_file.stat().st_size > 0
        ):
            skipped_indexed += 1
            continue

        if (
            args.skip_known_errors
            and not args.force
            and errors_path is not None
            and index_key in error_entries
        ):
            skipped_errors += 1
            continue

        if kind == "archive":
            archive_path, member_name = archive_info
            archive_path_str, archive_member = str(archive_path), member_name
        else:
            archive_path_str, archive_member = None, None

        jobs.append((
            str(target_path),
            str(output_file),
            index_key,
            args.azimuth,
            args.elevation,
            args.quality,
            args.feature_angle,
            args.edge_color,
            args.edge_width,
            args.surface_color,
            args.multisamples,
            label_enabled,
            args.text_color,
            archive_path_str,
            archive_member,
            args.verbose,
        ))

    print(
        f"Items found: {len(item_outputs)} | Skipped (indexed): {skipped_indexed} | "
        f"Skipped (known errors): {skipped_errors} | Queued: {len(jobs)}"
    )
    print("Press 'C' at any time to stop safely after the current in-flight jobs finish.", flush=True)
    if not jobs:
        if pruned_count:
            save_json_store(index_path, index_data)
        return 0

    rendered = 0
    failed = 0
    total_triangles = 0
    cancelled = False

    with CancelKeyMonitor() as key_monitor:
        with concurrent.futures.ProcessPoolExecutor(
            max_workers=args.workers,
            initializer=_init_worker,
        ) as executor:
            pending = {}
            job_iter = iter(jobs)
            completed = 0

            def submit_next():
                try:
                    job = next(job_iter)
                except StopIteration:
                    return False
                fut = executor.submit(process_one, job)
                pending[fut] = job
                return True

            for _ in range(args.workers):
                if not submit_next():
                    break

            while pending:
                if not cancelled and key_monitor.check_cancel():
                    cancelled = True
                    print("\n[STOP] 'C' pressed — waiting for active workers to finish and saving index...", flush=True)

                done, _ = concurrent.futures.wait(
                    pending.keys(),
                    timeout=0.25,
                    return_when=concurrent.futures.FIRST_COMPLETED,
                )

                for future in done:
                    job = pending.pop(future)
                    completed += 1
                    try:
                        result = future.result()
                    except Exception as exc:
                        result = {
                            "ok": False,
                            "input": job[0],
                            "index_key": job[2],
                            "error": f"Worker process failed: {exc}",
                            "traceback": traceback.format_exc(),
                        }

                    display_name = Path(result["input"]).name
                    if result.get("archive"):
                        display_name = f"{display_name} (from {result['archive']})"

                    if result["ok"]:
                        rendered += 1
                        total_triangles += result["triangles"]
                        entries[result["index_key"]] = {
                            "source": Path(result["input"]).name,
                            "archive": result.get("archive"),
                            "archive_member": result.get("archive_member"),
                            "triangles": result["triangles"],
                            "rendered_at": datetime.now(timezone.utc).isoformat(),
                        }
                        error_entries.pop(result["index_key"], None)
                        print(f"[{completed}/{len(jobs)}] {display_name} ... OK ({result['triangles']:,} triangles)", flush=True)
                    else:
                        failed += 1
                        error_entries[result["index_key"]] = {
                            "source": Path(result["input"]).name,
                            "archive": result.get("archive"),
                            "archive_member": result.get("archive_member"),
                            "error": result["error"],
                            "failed_at": datetime.now(timezone.utc).isoformat(),
                        }
                        print(f"[{completed}/{len(jobs)}] {display_name} ... FAILED: {result['error']}", flush=True)
                        if args.verbose:
                            print(result.get("traceback", ""))

                    if not cancelled:
                        submit_next()

    save_json_store(index_path, index_data)
    save_json_store(errors_path, error_data)

    status_label = "Stopped early (user pressed 'C')." if cancelled else "Finished."
    print(
        f"{status_label} Rendered: {rendered}, Skipped (indexed): {skipped_indexed}, "
        f"Skipped (errors): {skipped_errors}, Failed: {failed}, Triangles: {total_triangles:,}"
    )
    if cancelled:
        return 0
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
