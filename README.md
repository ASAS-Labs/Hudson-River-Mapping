# Hudson River Park Esplanade — true-colour LiDAR map

![ASAS Labs · NYU · CUNY · Hudson River Park](docs/logos.gif)

A walkable 3D point cloud of 1.1 km of the Hudson River Park esplanade, surveyed by
ASAS Labs. It has **72.7 million LiDAR points, each coloured from the camera image
that saw it**, with pedestrians, bikes, dogs, boats and cars removed.

**Live Website of Hudson River Map Point Cloud Coloured (LiDAR):** https://asas-labs.github.io/Hudson-River-Mapping/

It is served by GitHub Pages from this repository (Settings → Pages → *Deploy from a
branch* → `main` / root).

> **Origin.** Developed by [Nishant-ZFYII](https://github.com/Nishant-ZFYII) in
> [`Nishant-ZFYII/Hudson-River-Map`](https://github.com/Nishant-ZFYII/Hudson-River-Map),
> which keeps the full commit history. Published here for ASAS Labs. The Gaussian-splat
> reconstruction of the same route is in
> [`ASAS-Labs/Gaussian-Splatting`](https://github.com/ASAS-Labs/Gaussian-Splatting).

## Controls

The default mode is **rail**: you move along the exact route the survey vehicle drove,
starting just after its U-turn, where the long straight begins.

| key | action |
|---|---|
| `W` `S` / `↑` `↓` | move along the path |
| `A` `D` / `←` `→` | turn |
| `Ctrl` + `←` `→` | pivot in place |
| `PgUp` `PgDn` | rise and drop |
| drag | look around |

- The `nav` button cycles **rail → walk → orbit → earth**.
- `south · mid · north` jump along the route, and `overview` shows the whole corridor
  from above.
- Point size, point budget, EDL shading, adaptive sizing and point shape are on the
  panel.

## How it is hosted

The point cloud is a Potree 2.0 octree of 454 MiB. GitHub refuses files over 100 MiB,
so `pointclouds/run2_clean3/` holds it as five parts of at most 96 MiB
(`octree.bin.0` … `octree.bin.4`, described by `parts.json`). The viewer stitches byte
ranges back together across the parts. The bytes are identical to the original octree
(checked by SHA-256), so nothing is decimated.

Every piece the viewer reads comes from this site first. If GitHub fails, the viewer
switches automatically to a copy in the Hugging Face dataset
[`ASASLab/hudson-esplanade-pointcloud`](https://huggingface.co/datasets/ASASLab/hudson-esplanade-pointcloud).
It asks Hugging Face once for a direct CDN link, renews it before its one-hour expiry,
and reads the pieces from the CDN.

That matters because Hugging Face allows an anonymous visitor 3,000 requests per 5
minutes, and Potree reads the cloud as thousands of small pieces (about 1,600 just to
open it). A viewer reading directly from Hugging Face was cut off within seconds of
walking. Through the CDN link, a visit costs about six Hugging Face requests (measured:
751 CDN reads moved the count by 7).

Failed pieces are retried rather than drawn as holes, and a source that keeps failing
rests while the other serves. The panel's **served by** line shows which source is in
use. `?source=site` or `?source=hf` pins one source, for testing.

**Versions.** `?cloud=<version>` opens another cloud listed in `clouds.json`, from
`pointclouds/<version>/` with Hugging Face `<version>/` as its backup. A version that
has its own walking route carries `path.json` beside it. Such a version opens at the
start of its route (or at its `start_s` in `clouds.json`), and `?s=<metres>` opens that
far along it. Without `?cloud`, the page opens `clouds.json`'s `default`, or
`run2_clean3` when that is unset. The desktop app in
[ASAS-Labs/Gaussian-Splatting](https://github.com/ASAS-Labs/Gaussian-Splatting/tree/main/app)
adds versions here through a pull request when it publishes a new recording.

The reader is `window.potreeFetchRange` in `index.html`. It is hooked into Potree at the
two places marked `HUDSON PATCH` in `build/potree/potree.<hash>.js`. Upstream Potree
handed any response, even an error page, to its decoder.

## Run it locally

Potree streams with HTTP Range requests. Python's built-in `http.server` ignores them,
so the browser has to download each whole 96 MiB part before it can draw anything from
it. The server in this repo sends only the bytes asked for:

```bash
python3 mapping/serve_range.py 8777 .      # then open http://127.0.0.1:8777/
```

It binds to 127.0.0.1 only.

## If it is slow or blank

The page needs hardware-accelerated WebGL. If `chrome://gpu` shows `llvmpipe` or
*Software only*, the browser is rendering on the CPU. On Linux machines whose display
runs on an unsupported integrated GPU, launch Chrome with
`--use-angle=vulkan --enable-features=Vulkan --ignore-gpu-blocklist`. The
Gaussian-Splatting repo's `docs/GPU_SETUP.md` shows how to make that permanent.

## Rebuilding the map from a recording

For a new recording, the simplest route is the desktop app in
[ASAS-Labs/Gaussian-Splatting](https://github.com/ASAS-Labs/Gaussian-Splatting/tree/main/app).
It runs every step below and publishes the result as a new version.

The scripts in `mapping/` read the robot's `.mcap` bags directly; the main path needs
no ROS. `build_clean_map.py` reads its locations from `mapping/hudson_paths.py`. Its
defaults are relative to that file's own folder: `HUDSON_DATA` is `mapping/` itself,
and `runs/`, `liosam/` and `bags/` are looked for in its parent. On the survey
workstation, `export HUDSON_DATA=~/hudson/present` restores the layout it was written
for, with `HUDSON_BAGS` set to the folder that holds the recordings.
To use yours, set `HUDSON_BAGS` (the folder of recordings) or `HUDSON_BAG_<RUN>` (one
recording), `HUDSON_TRAJ_<RUN>` (its `transformations.pcd`) and `HUDSON_DATA`, plus
`HUDSON_VIEWER` (the map viewer folder; otherwise the map is installed into
`HUDSON_DATA/viewer`) and `HUDSON_POTREE` (the PotreeConverter binary; without it the
script looks for `~/potree_build/PotreeConverter/build/PotreeConverter` and fails at
the octree step if it is not there). The full list is at the top of
`mapping/hudson_paths.py`; the other scripts in `mapping/` take their folders from the
same file.

The scripts need Python 3 with `numpy`, `scipy`, `opencv-python`, `torch` and
`torchvision` (Mask R-CNN), `mcap`, `laspy` and `matplotlib`.

1. **Trajectory.** Run LIO-SAM with GPS on the bag; it writes `transformations.pcd`.
   This step runs in ROS 2 and is not part of this repo.
2. **Camera–LiDAR extrinsic.** `mapping/extrinsic_solved.json` holds the solved
   extrinsic for this rig. `calib_*.py` and `recover_extrinsic.py` re-solve it if the
   sensors move. See `docs/15_lidar_camera_calibration.md`.
3. **Colourise and clean:**
   ```bash
   python mapping/build_clean_map.py --run run2 --colour best --min_votes 3 --tag clean3
   ```
   - Each LiDAR point takes the colour of the camera pixel that saw it.
   - Mask R-CNN removes people, bikes, dogs, boats and cars **per scan**, before
     accumulation.
   - Voxels are 1.5 cm; colour is the best view, and a point needs votes from several
     distinct sensor positions.
   - The published build is labelled "best+votes". The exact vote count was not
     recorded; 3 is the value the script documents for removing parked objects.

   The script then writes LAS (`pcd_rgb_to_las.py`) and builds the octree with
   [PotreeConverter](https://github.com/potree/PotreeConverter) 2.1.3, built from
   source:
   `PotreeConverter <map>.las -o <out> --encoding BROTLI -m poisson`.
4. **Split for GitHub and install:**
   ```bash
   python mapping/split_octree.py --src <PotreeConverter output> --dst pointclouds/run2_clean3
   ```
   This writes the five parts and `parts.json`, and verifies them by SHA-256. To keep
   the Hugging Face backup current, upload `metadata.json`, plus `octree.bin` and
   `hierarchy.bin` with a `.png` suffix, to the dataset's `run2_clean3/`.

`docs/` holds the project record for this part of the work. It covers localisation,
the map build, calibration, the replay and web viewer, and the GCS upload, with the
data provenance in `docs/14_gcs_upload_and_data_provenance.md`. These are dated working
notes: they cite scripts and paths on the survey workstation, and later notes supersede
earlier ones. The full record, including the notes they refer to, is in the
Gaussian-Splatting repo's
[`record/`](https://github.com/ASAS-Labs/Gaussian-Splatting/tree/main/record).

## Tests

`tests/sources_test.mjs` runs the viewer in headless Chrome against this repository,
served at its GitHub Pages address, with Hugging Face simulated locally. Nothing
leaves the machine and no Hugging Face allowance is used.

```bash
cd tests && npm install
MODE=normal    node sources_test.mjs   # GitHub serves everything; zero Hugging Face requests
MODE=sitedown  node sources_test.mjs   # GitHub down; the CDN takes over
MODE=expiry    node sources_test.mjs   # CDN links expire mid-walk; renewed
MODE=ratelimit node sources_test.mjs   # a 429 on the link request; rests and resumes
MODE=flaky     node sources_test.mjs   # 8% of GitHub reads fail; retried, no holes
```

Each run also checks that byte ranges read through the page are identical to the
octree, including ranges that cross part boundaries. The tests launch
`/usr/bin/google-chrome`; set `CHROME=/path/to/chrome` if yours is elsewhere.

## Layout

| path | contents |
|---|---|
| `index.html`, `path.json` | The viewer and the driven route the rail follows |
| `clouds.json` | Versions `?cloud=` can open; empty until the desktop app publishes one |
| `build/`, `libs/` | Potree 2.0 and its libraries, with the `HUDSON PATCH` reader hook |
| `pointclouds/run2_clean3/` | The octree in five parts, `parts.json`, `hierarchy.bin` and `metadata.json` |
| `mapping/` | Map building, calibration, conversion, rendering, the range server and `split_octree.py` |
| `docs/` | Project record for the mapping work |
| `tests/` | Offline viewer tests |

## History

Until December 2026 the live site served the full 102.7 M-point survey map in ten
corridor segments, coloured by height. That version is in the history of
`Nishant-ZFYII/Hudson-River-Map` at commit `a945e77`.

## Licence

No licence file is included yet; that is ASAS Labs' decision. The point-cloud dataset
on Hugging Face is published under CC-BY-4.0.
