<p align="center">
  <img src="assets/volpe.png" alt="Volpe Studio" width="120">
</p>

<h1 align="center">Volpe Studio</h1>

<p align="center">
  <b>English</b> |
  <a href="docs/README.it.md">Italiano</a> |
  <a href="docs/README.de.md">Deutsch</a> |
  <a href="docs/README.fr.md">Français</a> |
  <a href="docs/README.es.md">Español</a> |
  <a href="docs/README.pt.md">Português</a> |
  <a href="docs/README.zh.md">简体中文</a>
</p>

<p align="center">
  <a href="https://github.com/ALENOC/volpe-studio/releases"><img src="https://img.shields.io/github/v/release/ALENOC/volpe-studio?include_prereleases&label=release&color=f0954a" alt="Release"></a>
  <a href="LICENSE"><img src="https://img.shields.io/badge/license-GPL--3.0--or--later-blue" alt="License: GPL-3.0-or-later"></a>
  <a href="https://github.com/ALENOC/volpe-studio/actions/workflows/package.yml"><img src="https://github.com/ALENOC/volpe-studio/actions/workflows/package.yml/badge.svg?branch=main" alt="Package"></a>
  <a href="https://github.com/ALENOC/volpe-studio/releases"><img src="https://img.shields.io/badge/status-beta-orange" alt="Status: beta"></a>
  <a href="https://github.com/ALENOC/volpe-studio/releases"><img src="https://img.shields.io/badge/Linux-amd64-333?logo=linux&logoColor=white" alt="Linux amd64"></a>
  <a href="volpe/README.md"><img src="https://img.shields.io/badge/Rust-stable-b7410e?logo=rust&logoColor=white" alt="Written in Rust"></a>
  <a href="docs/MANUAL.md"><img src="https://img.shields.io/badge/MCP%20server-18%20tools-6f42c1" alt="MCP server: 18 tools"></a>
</p>

Free Linux software for the 3DMakerpro **Fox** 3D scanner: scan, clean up, measure and export. Written in Rust.

<p align="center">
<picture>
  <source media="(prefers-color-scheme: light)" srcset="docs/images/edit-light.png">
  <img src="docs/images/edit-dark.png" alt="Volpe Studio with the finished model of a bear figurine" width="100%">
</picture>
<br>
<sub>A bear figurine scanned with the Fox, open in Volpe Studio. The raw scans were cleaned up, aligned and merged <b>by an AI assistant through the MCP server</b> of Volpe Studio. It also used scripts of its own: see below.</sub>
</p>

> **This is a beta.** It has been tested with one Fox, on one Ubuntu computer. Keep copies of what matters.
>
> **You need the calibration file of your own scanner** (`calib_<serial number>.txt`). Volpe Studio cannot create or download it, and cannot scan without it. If you do not have it, ask whoever sold or made your scanner. Opening, editing and measuring models works without a scanner.

## What it does

- **Scan** by hand or on a turntable, with a live 3D preview
- **Clean up**: background, stray points, loose pieces, holes, smoothing
- **Repair** a scan in which the object was recorded twice
- **Combine** several scans of the same object into one model
- **Measure** distances, angles, areas, volumes, sections and wall thickness
- **Texture** from ordinary photos (the Fox itself sees only shades of gray)
- **Export** to PLY, OBJ, STL, XYZ, ASC and OFF, for 3D printing or CAD
- **Work with AI assistants** through the built-in MCP server
- Seven languages, dark and light themes

## From raw scan to finished model, with AI

<p align="center">
<picture>
  <source media="(prefers-color-scheme: light)" srcset="docs/images/before-light.png">
  <img src="docs/images/before-dark.png" alt="Raw scan" width="49%">
</picture>
<picture>
  <source media="(prefers-color-scheme: light)" srcset="docs/images/after-light.png">
  <img src="docs/images/after-dark.png" alt="After the AI assistant" width="49%">
</picture>
<br>
<sub><b>The optimization was done by an AI assistant with MCP, not by a single click in the program.</b> Left: one raw scan in which tracking was lost and the bear was recorded twice. Right: the result. The assistant used the MCP tools for the first alignment and for the final surface, and scripts of its own to place 940 frames of three scans again, remove the background and correct the tips of the nose and feet. The underside comes from two earlier scans. These steps are now MCP tools and buttons of the program.</sub>
</p>

## Install

Download the `.deb` for Ubuntu 22.04 or later, or Debian 12 or later (amd64) from the [releases](https://github.com/ALENOC/volpe-studio/releases), then:

```bash
sudo apt install ./volpe_*_amd64.deb
```

## First scan

1. Connect the scanner and import its calibration file from the **Device** menu.
2. Choose **Handheld**. Keep the object 25 to 40 cm away and lower the brightness until no red appears.
3. If the scanner stands still and you turn the object, tick **Ignore the background** and leave at least 5 cm of empty space behind the object.
4. Press **Scan** and move slowly. If tracking is lost, go back to a part already scanned and wait.
5. Press **Finish** and wait: this is when small drifts are corrected.
6. In **Edit**, use **Process** to turn the points into a surface.

If the object appears twice, open **Device** > **Scan frames** and press **Repair scan**: every frame is put in place again.

To complete the underside, scan the object again in another position. In **Edit** show both scans and press the large **Align** button. Then choose **Merge from frames (best quality)**, or **Fill only what the reference lacks** to add just the missing areas.

## AI assistants: the MCP server

MCP is a common way for AI assistants to use programs. Volpe Studio includes a server, `volpe-mcp`, that gives an assistant 18 tools. You ask in your own words, for example:

- "This scan shows the object twice. Repair it and show me the result."
- "Clean this scan, close the holes and save an STL for printing."
- "Align these two scans, merge them and tell me how large the model is."
- "How thick are the walls of this part? Measure a section at 20 mm."

### What it can do

| Tools | What they do |
|---|---|
| `check_scan` | say how good a scan is and what to do next |
| `repair_scan` | put every frame in place again: undo a doubled object, or combine several scans into one with the best detail |
| `complete_scan` | fill only the missing areas with another scan |
| `clean_scan` | remove background and loose pieces |
| `view_model` | look at the model: pictures from up to eight sides |
| `process_mesh` | repair, smooth, simplify and rebuild a surface, with adjustable detail |
| `align_meshes` | align two scans and merge them |
| `measure_mesh` | area, volume, sections, wall thickness, curvature |
| `mesh_info` | size, points and triangles of a model |
| `convert` | change format: PLY, OBJ, STL, ASC, XYZ |
| `fuse` | join depth maps into points or a surface |
| `probe` `capture` | find the scanner and take image pairs |
| `calib_store` `calib_parse` `device_validate` `brightness_levels` | read and store calibration files, list brightness levels |
| `turntable_discover` | list the serial ports of turntables |

A usual job: check the scan, repair it, fill what is missing, build the surface, look at the result.

### What it cannot do

It does not control the program window and does not run a handheld scan. It works on files: open the result in Volpe Studio to see it. It cannot invent what the scanner never saw: closed holes are a guess.

### Connect an assistant

Open **File** > **Settings** > **AI assistants**, press **Copy** and paste the text into the MCP settings of your assistant. **Check the server** tells you whether it works.

```json
{
  "mcpServers": {
    "volpe": { "command": "/usr/bin/volpe-mcp" }
  }
}
```

<p align="center">
<picture>
  <source media="(prefers-color-scheme: light)" srcset="docs/images/mcp-settings-light.png">
  <img src="docs/images/mcp-settings-dark.png" alt="The AI assistants page of the settings" width="100%">
</picture>
</p>

### You decide what is allowed

- **Allow AI assistants** switches all tools on or off.
- **Allow use of the scanner** covers the scanner and the turntable ports.
- **Allow pictures of the models** is off at first. When it is on, the assistant can see what you scanned.
- **Limit to a folder** keeps the tools inside one folder.

The server runs on your computer, only when the assistant starts it, and opens no network port. What the tools answer (file names, sizes, the serial number of the scanner, the values of a calibration file) does reach the assistant, and possibly the company that runs it. The tools never replace a file that was there before. Check the result all the same.

## Limits to know

- Shiny, transparent and very dark objects leave holes: a matting spray helps.
- Smooth round objects (a ball, a cylinder) give the tracking nothing to hold on to.
- Fast movements can lose the tracking and record the object twice. **Repair scan** often corrects it, but not always.
- Not yet verified: other Fox units, motorized turntables, the ring light, and projects made with a phone.
- The translations need a review by native speakers.

## Problems and ideas

Open an [issue](https://github.com/ALENOC/volpe-studio/issues/new/choose) and pick the form that fits. Do not post your calibration file or your serial number, and remember that a `.frames` file contains the shape of what you scanned.

## More

- [Manual: all functions, command line, build from source](docs/MANUAL.md)
- [Contributing](CONTRIBUTING.md)

## License

<a href="LICENSE"><img src="https://img.shields.io/badge/license-GPL--3.0--or--later-blue?style=for-the-badge" alt="GPL-3.0-or-later"></a>

Volpe Studio is free software under the [GNU GPL](LICENSE), version 3 or later, without any warranty. What you scan is yours. [The license explained in plain words](docs/license/en.md).

Independent project, not affiliated with or endorsed by 3DMakerpro. Product names belong to their owners and only say which hardware is supported.
