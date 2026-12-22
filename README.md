<p align="center">
  <img src="assets/volpe.png" alt="Volpe Studio" width="160">
</p>

# Volpe Studio

Free Linux software for the 3DMakerpro **Fox** 3D scanner: capture, live scanning,
editing, measuring and export, written in Rust.

> **This is a beta.** It has been tested with one Fox, on Ubuntu, by one person. Expect
> rough edges, keep copies of what matters, and please
> [report what does not work](#report-a-problem).

> **You need the calibration file of your own scanner** (`calib_<serial number>.txt`).
> Volpe Studio cannot create or download it, and nothing can be scanned without it.
> Opening, editing and measuring existing models works without a scanner.

Three interfaces over the same operations:

- **GUI** (`volpe-gui`): Handheld, Turntable and Edit modes around a software
  rendered 3D view, with dark and light themes in seven languages.
- **CLI** (`volpe`): `probe`, `capture`, `decode`, `scan`, `reconstruct`, `texture`, `convert`, `fuse`, `info`, `process`, `align`, `measure`, `calib`, `turntable`, `receive`.
- **MCP** (`volpe-mcp`): stdio server with 13 stateless tools for AI agent control.

## Features

| Area | What it does |
|---|---|
| Device | detects the Fox cameras, reads the serial number (flash or USB serial string), identifies the model |
| Brightness | 9 exposure/gain levels applied to both cameras, plus live preview exposure slider and overexposure warning |
| Capture | synchronized A/B image pairs, saved as PGM/PPM with previews |
| Depth | calibrated single-frame Fox decoding (Fast and Fine quality) from camera A to a sparse PFM in millimetres |
| Scan | continuous preview with countdown timer, distance bar and live recording, sensitivity levels, texture-assisted tracking, steadier stitching, up to 5000 frames, replay of saved sequences |
| Frames | every scan keeps its registered frames: view one, leave some out, realign, rebuild, split into a new object, copy or move to another scan |
| Turntable & Light | rotation and rotation-plus-tilt turntables over USB serial or Bluetooth LE, programmed courses, recognition of the empty turntable, ring-light control |
| Fusion | TSDF integration of PFM depth maps, point cloud or marching-cubes mesh |
| Processing | outlier removal, screened Poisson, islands, flat/domed/blended holes, pinned smoothing, QEM simplify, 6-axis/drop/mirror/weld |
| Alignment | automatic scale-independent search over several objects, side-by-side matching by points, plane clip and reorient |
| Measurement | straight and along-surface distance, angle, polyline, enclosed area, volume of an object, of a selection or of both sides of a cut, point-to-plane, multi-loop cross-sections, wall thickness, curvature, CSV export |
| Texture | camera-B vertex observations, multi-view atlas export and single-atlas OBJ display, texture from phone or camera photos placed by matching points |
| 3D view | software rasterizer with Points/Wireframe/Face/Face+Edge, Flat/Smooth shading, backface culling, hole/bbox/plane/section overlays, keyboard shortcuts |
| Project layers | organize meshes and point clouds in nested groups with saved measurements, camera view, pose and atlas; import of `.scanproj` and mobile `.jmis` projects (zip or 7z) and of single `.rscan` scans |
| Export & LAN | PLY, OBJ (+MTL), STL, ASC/XYZ format conversion and big-endian TCP LAN batch receiver (`volpe receive`) |
| Calibration | offline calibration store by serial number (`CalibStore`), calibration/device file validation, undistortion preview |
| Settings | appearance, units, scan delay, shortcuts and language (English, Italian, German, French, Spanish, Portuguese, simplified Chinese), mm/inch units |

## Install

Download the `.deb` for Ubuntu or Debian (amd64) from the
[releases](https://github.com/ALENOC/volpe-studio/releases), then:

```bash
sudo apt install ./volpe_*_amd64.deb
```

`bash tools/make-deb.sh` builds the same package from source, in `dist/`. It installs
the programs in `/usr/bin` and **Volpe Studio** in the applications menu.

## First scan

1. Connect the scanner and import its calibration file from the **Device** menu.
2. Choose **Handheld**. Keep the object at 25 to 40 cm with at least 5 cm of empty
   space behind it, and lower the brightness until no red appears.
3. If the scanner stands still and you turn the object, tick **Ignore the background**.
4. Press **Scan** and move slowly. Green is what the scanner sees now, orange what it
   already has. Flat faces need their edges in view.
5. Press **Finish**. In **Edit**, **Process** turns the points into a surface.

The white lights of the Fox come on only while camera B is in use: tick **Record color
(camera B)**. The shape comes from an infrared pattern that the eye does not see.

## Build from source

Requires stable Rust (edition 2021) and ImageMagick (`magick`, used by `volpe-gui` for
the window icon).

```bash
cd volpe
cargo test --workspace
cargo build --release
```

## Quick use

```bash
volpe probe                          # cameras and serial number
volpe capture --out capture --pairs 4 --level 6
volpe decode --calib /path/to/calibration.txt capture/pair_0000_A.pgm depth.pfm
volpe scan --calib /path/to/calibration.txt --frames 16 scan.ply
volpe info scan.ply                  # inspect vertices, faces, bbox, volume
volpe process --fill-holes 24 --curved-holes --smooth 5 --pin-boundary --drop-floor scan.ply clean.ply
volpe align --method fpfh --radius 5 --out merged.ply --merge fixed.ply moving.ply
volpe measure --section 0,0,5,0,0,1 --thickness --curvature clean.ply
volpe calib list ~/.local/share/volpe-studio/calib
volpe turntable discover             # USB serial turntable / ring-light adapters
volpe receive --port 19527 --out received
volpe-gui                            # graphical interface
```

Use the calibration for the connected unit. The decode command prints the four
intrinsics flags for `volpe fuse` and accepts `--near` and `--far` in millimetres
(default 200 and 650). In **Device > Calibration library**, enter the calibration in **Device file**,
select a camera-A PGM, enter the output PFM path and choose **Decode depth**.

In the GUI, import the calibration from the **Device** menu, then choose
**Handheld** or **Turntable**. The preview opens with the options of the
**Adjust** panel: brightness, detail, working range and camera-B color.
**Scan** starts recording, **Pause** allows inspection, **Finish** saves the
registered points as PLY and opens them in **Edit**. `--fine` selects the same
fine decoding in `volpe scan` and `volpe reconstruct`, next to
`--sensitivity 1-9`, `--steady` and `--track-texture` (needs camera B).

When the scanner stands still and you turn the object by hand, tick **Ignore the
background** (`--ignore-background`) and leave at least 5 cm of empty space behind
the object. Turntable mode always does this. While recording, the 3D view turns
with the object: green is what the scanner sees now, orange what it already has.
Drag to look from another side, double click to return to the scanner's view.

`volpe reconstruct --calib FILE OUT.ply SCAN.frames` tracks a saved scan again.

A scan saves its registered frames in a `.frames` file beside the PLY.
**Device > Scan frames** lists them. Every change writes a new file, so undo and
older projects keep working; delete the files you no longer need. Frames copied
or moved to another scan keep the place they have in the 3D view, so align the
two objects first.

Right click an object or a group and choose **Unload from memory** to keep it in
the list while its geometry waits on disk. The eye icon loads it again. Saving
the project always includes unloaded objects.

In Turntable mode, **Recognize turntable** looks at the empty turntable and then
keeps only what stands on it. **Device > Turntable** connects the motorized ones.

**Device > Texture from photos** projects ordinary photos on a mesh: mark at
least six details on the photo and on the model, then project the placed photos.

The Chinese interface needs an installed font such as Noto Sans CJK.

**Device > Saved frame tools** captures bursts and replays saved frames.

Pass `--color` to `scan` or `reconstruct`, or tick the camera-B option, to save
vertex observations. Replay reads the matching `*_B.ppm` beside each `*_A.pgm`
or `*_A.pfm`. The Fox's second sensor records intensity. To bake an atlas, run
**Apply photo texture** in the **Process** panel or
`volpe texture --calib FILE --mesh MESH OUT_DIR FRAME...` with the original
mesh coordinates and ordered camera-A frames. The output folder contains the
OBJ, MTL and atlas image. Saving a project embeds the texture.

In **Edit**, dragging orbits the view, Shift+drag pans and the wheel zooms.
Ctrl+drag uses the active tool: select (freehand, rectangle, polygon, ellipse,
connected surface or sphere), cut along a line, move, or measure. Alt+drag
removes from the selection. The right side holds the **Process**, **Align** and
**Orient** panels above the object list, which organizes models in nested
groups. An OBJ with several diffuse materials opens as a group with one object
per surface, and a group exports as one OBJ with separate maps. Diffuse maps can
be PNG, baseline JPEG or Netpbm images.

Capture and the flash read need read and write access to `/dev/videoN` (membership of
the `video` group is normally enough). When the flash cannot be read or is blank, the
serial number comes from the USB serial string in sysfs, which needs no special access.

## The Fox in short

- Two UVC cameras with a Sonix bridge (`SN9C285` in the flash header): `0c45:636a`
  (camera A, NIR, sees the projected pattern) and `0c45:636b` (camera B, texture),
  MJPEG 1280x720 at 10 fps, images rotated 180 degrees. Both sensors are monochrome:
  the chroma of the JPEG frames is flat. The pattern projector is on while streaming.
- 10-character serial number with prefix `JMM8`, read from the SPI flash of camera A
  (address 0x1F100) through the Sonix extension unit
  `{28f03370-6311-4a2e-ba2c-6890eb334016}`, selector 3. Some units leave that address
  blank and carry the serial number only in the USB `iSerial` string, used as fallback.
- Brightness on 9 levels that set exposure (V4L2 `exposure_time_absolute`, 20 to 156,
  in 100 us units) and gain (0 to 60) of both cameras. Backlight compensation has a
  range of 0..2 and no visible effect.

## Status

Tested with a connected Fox: detection of both cameras, serial number, brightness,
paired capture, depth decoding, and handheld scans of a still scene and of an object
turned by hand. With the scanner still at about 30 cm, repeated scans of a flat face
agreed within a few hundredths of a millimeter and a step of about 3 mm measured 3.01 mm.

Not verified yet:

- other Fox units, and large dimensions against a reference;
- motorized turntables and ring light (USB and Bluetooth LE), recognition of the
  turntable, and the phone shutter;
- how much sensitivity, texture tracking and steadier stitching help in moving scans;
- mobile projects (`.jmis`) written by a phone: they are tested with files built from
  the known layout;
- the translations, which need review by native speakers.

Not supported: password-protected archives, transparent textures, cloud accounts and
downloading calibrations. Volpe Studio works offline.

## Report a problem

Open an [issue](https://github.com/ALENOC/volpe-studio/issues/new/choose) and pick the
form that fits. For a scan that came out wrong, the `.frames` file saved beside the PLY
in `~/Volpe_Scans` lets the problem be replayed exactly. It contains the shape of what
you scanned: share it only if that is fine with you. Do not post your calibration file
or your serial number.

See [CONTRIBUTING.md](CONTRIBUTING.md) for code and translations.

## Layout

```
assets/       logo
tools/        build, packaging and utility scripts
volpe/        Rust workspace (core, uvc, io, oneshot, tsdf, device, cli, mcp, gui)
```

## License

Volpe Studio is free software: you can redistribute it and change it under the terms of
the [GNU General Public License](LICENSE), version 3 or any later version. It comes
without any warranty. Models you scan or edit with it are yours, with no conditions.

The libraries it uses are listed with their licenses in
[THIRD-PARTY-LICENSES.txt](THIRD-PARTY-LICENSES.txt). The interface uses the Source
Sans 3 typeface under the SIL Open Font License 1.1
(`volpe/crates/volpe-gui/assets/fonts/LICENSE-SourceSans3.txt`).

Independent project, not affiliated with or endorsed by 3DMakerpro. Product names belong
to their owners and are used only to say which hardware is supported.
