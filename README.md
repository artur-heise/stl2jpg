# STL to JPG CAD Feature-Edge Renderer

`stl2jpg.py` renders original STL geometry (without simplification or triangle sampling) into unshaded, white-background CAD-style JPG previews featuring silhouette edges, sharp feature edges, and open boundary edges.

![Output example](example.png)

## Features

* **Full-fidelity geometry:** No mesh decimation or triangle sampling.
* **CAD-style rendering:** White background, flat opaque surface color (default light gray), crisp black silhouette and feature edges.
* **Bottom-right inlaid label (enabled by default):** Draws the source filename (without folder path) 5 px from the bottom-right edges at 20 px height, with configurable color (default black). Uses `vtkRenderer.AddViewProp()` for broad VTK compatibility.
* **Archive support (optional):** With `--scan-archives`, scans `.zip` and `.rar` files for `.stl` entries, extracts each file atomically (via a temporary file/folder so crashes cannot leave truncated `.stl` files behind) without overwriting existing files, renders it with a second line showing the archive filename, and deletes the temporary extracted file after generation.
* **Incremental re-runs (index file):** Maintains `<output>/stl2jpg_index.json` by default so re-runs skip already-rendered files unless their `.jpg` is missing/empty or `--force` is passed. Stale entries can be removed with `--prune-index`.
* **Error log tracking:** Maintains `<output>/stl2jpg_errors.json` by default (kept separate from the index) to record failed files. Entries are automatically cleared if a previously failed file succeeds on a later run. Use `--skip-known-errors` to skip them during re-runs.
* **Process-based parallelism:** Uses separate worker processes (`ProcessPoolExecutor`) so each worker owns an isolated VTK pipeline and OpenGL context.

## Requirements

* Python 3.8+
* `vtk` (`pip install vtk`)
* **Optional for `.rar` archive support:** `rarfile` (`pip install rarfile`) plus an extraction tool such as `unrar`, `bsdtar`, or `7z` on your `PATH` (or `7z` / `7za` alone on `PATH`).

## Usage

```bash
python stl2jpg.py "<folder>" [options]
```

### Examples

Render all STL files in a folder recursively into a separate output directory:

```bash
python stl2jpg.py "M:\STL" -r -o "M:\STL_PREVIEWS"
```

Include STL files stored inside `.zip` and `.rar` archives, prune stale index entries, and skip previously failed files:

```bash
python stl2jpg.py "M:\STL" -r --scan-archives --prune-index --skip-known-errors -o "M:\STL_PREVIEWS"
```

Force a full re-render and refresh both the index and error log:

```bash
python stl2jpg.py "M:\STL" -r --force -o "M:\STL_PREVIEWS"
```

Customize inlaid text color (dark gray) or disable it completely:

```bash
python stl2jpg.py "M:\STL" -r --text-color 0.2,0.2,0.2
python stl2jpg.py "M:\STL" -r --no-text
```

Diagnose a failing binary STL with VTK stderr messages paired to the active filename:

```bash
python stl2jpg.py "M:\STL" -r -j 1 --verbose
```

## CLI Options

| Option | Default | Description |
| --- | --- | --- |
| `folder` | *(required)* | Input folder containing STL files (and optionally archives). |
| `-r`, `--recursive` | off | Scan subfolders recursively. |
| `--scan-archives` | off | Also search for `.stl` files inside `.zip` and `.rar` archives. |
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
| `--index-file` | `<output>/stl2jpg_index.json` | Custom path for the JSON tracking index. |
| `--no-index` | off | Disable reading or writing the index file. |
| `--prune-index` | off | Remove stale entries whose source STL (or archive entry) is no longer found or whose output `.jpg` is missing/empty. |
| `--errors-file` | `<output>/stl2jpg_errors.json` | Custom path for the JSON error log. |
| `--no-error-log` | off | Disable writing failed items to the error log. |
| `--skip-known-errors` | off | Skip items already recorded in the error log on re-runs (overridden by `--force`). |
| `--force` | off | Re-render all files even if already recorded in the index or error log. |
| `--multisamples` | `4` | VTK multisampling level (`0` to disable). |
| `--verbose` | off | Print `[LOAD] <file>` before loading into VTK and print full error tracebacks for failed files. |

## Notes

* **Archive extraction:** When `--scan-archives` is enabled, each `.stl` found inside a `.zip` or `.rar` archive is extracted atomically next to the archive without overwriting an existing file. If extracted by the script, it is deleted after rendering completes (or fails). The inlaid label displays the STL filename on the first line and the archive filename on the second line.
* **Index pruning:** `--prune-index` is opt-in so that running on a subfolder or without `--scan-archives` does not accidentally drop entries created by earlier runs.
* **Error log separation:** Failed items are written to `stl2jpg_errors.json` rather than `stl2jpg_index.json`, so you can always distinguish successfully rendered previews from broken or unreadable STLs. If a previously failed file succeeds on a subsequent run, it is automatically removed from the error log.
* **Diagnosing VTK C++ errors:** VTK occasionally writes errors (such as `Remaining file length bad` for truncated binary STLs) directly to `stderr` before Python catches the exception. Running with `-j 1 --verbose` prints `[LOAD] <file>` immediately before `load_stl()` so you can match the message to the exact file.