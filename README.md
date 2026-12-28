# STL to JPG CAD Feature-Edge Renderer

`stl2jpg.py` renders original STL geometry (without simplification or triangle sampling) into unshaded, white-background CAD-style JPG previews featuring silhouette edges, sharp feature edges, and open boundary edges.

## Features

- **Full-fidelity geometry:** No mesh decimation or triangle sampling.
- **CAD-style rendering:** White background, flat opaque surface color (default light gray), crisp black silhouette and feature edges.
- **Bottom-right inlaid label (enabled by default):** Draws the source filename (without folder path) 5 px from the bottom-right edges at 20 px height, with configurable color (default black). Uses `vtkRenderer.AddViewProp()` for broad VTK compatibility.
- **Archive support (optional):** With `--archives`, scans `.zip` and `.rar` files for `.stl` entries, extracts each file without overwriting existing files, renders it with an extra line showing the archive filename, and deletes the temporary extracted file immediately after generation.
- **Process-based parallelism:** Uses separate worker processes (`ProcessPoolExecutor`) so each worker owns an isolated VTK pipeline and OpenGL context.

## Requirements

- Python 3.8+
- `vtk` (`pip install vtk`)
- **Optional for `.rar` archive support:** `rarfile` (`pip install rarfile`) plus an extraction tool such as `unrar`, `bsdtar`, or `7z` on your `PATH`.

## Usage

```bash
python stl2jpg.py "<folder>" [options]
```

### Examples

Render all STL files in a folder recursively into a separate output directory:
```bash
python stl2jpg.py "M:\STL" -r -o "M:\STL_PREVIEWS"
```

Include STL files stored inside `.zip` and `.rar` archives:
```bash
python stl2jpg.py "M:\STL" -r --archives -o "M:\STL_PREVIEWS"
```

Customize inlaid text color (dark gray) or disable it completely:
```bash
python stl2jpg.py "M:\STL" -r --text-color 0.2,0.2,0.2
python stl2jpg.py "M:\STL" -r --no-text
```

## CLI Options

| Option | Default | Description |
| --- | --- | --- |
| `folder` | *(required)* | Input folder containing STL files (and optionally archives). |
| `-r`, `--recursive` | off | Scan subfolders recursively. |
| `--archives` | off | Also search for `.stl` files inside `.zip` and `.rar` archives. |
| `-o`, `--output` | input folder | Output directory for generated `.jpg` files. |
| `-j`, `--workers` | `4` | Number of parallel worker processes. |
| `--azimuth` | `45.0` | Camera azimuth angle in degrees. |
| `--elevation` | `25.0` | Camera elevation angle in degrees. |
| `--quality` | `95` | JPEG quality (`1`–`100`). |
| `--feature-angle` | `30.0` | Sharp-edge threshold in degrees (`0`–`180`). |
| `--edge-width` | `2.0` | Feature-line width in pixels. |
| `--edge-color` | `0,0,0` | Edge RGB color values from `0` to `1`. |
| `--surface-color` | `0.93,0.93,0.93` | Surface RGB color values from `0` to `1`. |
| `--no-text` | off | Disable the inlaid filename text in the bottom-right corner. |
| `--text-color` | `0,0,0` | Inlaid text RGB color values from `0` to `1`. |
| `--multisamples` | `4` | VTK multisampling level (`0` to disable). |
| `--verbose` | off | Print full error tracebacks for failed files. |

## Notes on Archive Extraction

- When `--archives` is enabled, each `.stl` found inside a `.zip` or `.rar` archive is extracted into the archive's directory using a non-overwriting filename (if a file with the same name already exists, a numeric suffix such as `_1`, `_2` is appended).
- The generated JPG for an archived STL is named `<archive_stem>__<stl_stem>.jpg` to prevent collisions across archives.
- The inlaid label displays two lines for archived entries: the archive filename on the first line and the STL filename on the second line.
- Extracted temporary STL files are always deleted in a `finally` block after rendering completes (or fails).