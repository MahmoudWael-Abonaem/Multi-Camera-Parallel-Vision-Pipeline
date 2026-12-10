# Multi-Camera Bucket-Conveyor Parallel Processing Pipeline

A C++17 / Qt6 / OpenCV multi-threaded simulation and vision pipeline modeling an 8-slot bucket-conveyor sorting line across multiple independent camera stations.

## Project Files

| File | Description |
|---|---|
| `bucket_conveyor_pipeline.cpp` | Complete simulator, OpenCV slot analyzer, multi-frame ball tracker/fuser, and CSV logger. |
| `CMakeLists.txt` | CMake build configuration (C++17, Qt6 Core/Gui, OpenCV core/imgproc). |
| `Results.csv` | Full 60-second benchmark output log (1,248 balls across 3 camera stations). |
| `Architecture_Diagram.pdf` | 4-stage pipeline architecture diagram (threads, bounded queues, data structures, data flow). |
| `Technical_Report.docx` | Technical write-up covering tracking logic, multithreading/scaling, synchronization, and real-world PLC/camera considerations. |

## Prerequisites (Ubuntu / Linux)

```bash
sudo apt-get update
sudo apt-get install -y build-essential cmake qt6-base-dev libopencv-dev
```

## Build

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
```

## Usage

```bash
./build/bucket_conveyor_pipeline [stations] [workers] [rate_scale] [seconds] [extra_work_ms]
```

| Argument | Default | Description |
|---|---|---|
| `stations` | `3` | Number of independent camera station threads (`8, 10, 12 Hz` cycling, ±10% timing jitter). |
| `workers` | `0` (auto) | Number of OpenCV analysis worker threads (`0` auto-detects CPU logical cores). |
| `rate_scale` | `1.0` | Multiplier applied to all station trigger rates. |
| `seconds` | `30` | Run duration in seconds. |
| `extra_work_ms` | `0` | Optional artificial per-frame delay for overload testing. |

### Example Runs

```bash
# Default 3-station run (30 seconds)
./build/bucket_conveyor_pipeline

# 3-station 60-second sustained run
./build/bucket_conveyor_pipeline 3 0 1.0 60

# 12-station 60-second scaling run
./build/bucket_conveyor_pipeline 12 0 1.0 60
```

> **Note:** Running the binary writes `Results.csv` in the current working directory, overwriting any existing `Results.csv`. Run from a temporary folder (or back up `Results.csv` first) if you want to preserve the included log.

## Results & Benchmark Summary

Benchmarked on **Intel Core i5-10300H @ 2.50 GHz** (4 cores / 8 logical threads, Ubuntu on WSL2; `~1.2–1.3 ms` OpenCV CPU analysis time per 8-bucket frame):

| Configuration (60s Sustained Run) | Throughput | Total Frames | Dropped Frames | Max Queue Depth | Avg Latency (p95) | Tracked Balls (Complete / Truncated) | Color & Defect Accuracy |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **3 Camera Stations** (`Results.csv`) | `29.9 FPS` | 1,794 | **0** | 1 / 50 | **1.48 ms** (`2.18 ms`) | **1,248** (1,228 / 20) | **100%** |
| **12 Camera Stations** (Scaling Test) | `119.6 FPS` | 7,191 | **0** | 2 / 50 | **1.37 ms** (`1.96 ms`) | **5,029** (4,960 / 69) | **100%** |

- **`Results.csv` Breakdown (3-Station 60s Run):** `1,248` logged balls across Stations `0` (`330`), `1` (`421`), and `2` (`497`); `772` healthy / `476` defective; balanced color distribution (`green: 320`, `red: 316`, `orange: 309`, `yellow: 303`); diameter range `28.01–31.99 mm` (mean `29.97 mm`).
