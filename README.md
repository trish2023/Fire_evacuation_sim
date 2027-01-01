# Disaster Evacuation Simulator

An interactive 2D and 3D evacuation simulator developed using C++ and OpenGL to study evacuation behaviour, intelligent pathfinding, fire propagation and crowd congestion.

## Features

- Interactive 2D building layout editor
- 3D visualization with multiple camera modes
- A* pathfinding and dynamic route replanning
- Fire propagation and smoke diffusion
- Crowd congestion heatmaps
- Real-time evacuation simulation
- Layout comparison using multiple simulation runs
- CSV export for statistical analysis
- Map saving and loading

## Technologies Used

- C++17
- OpenGL
- FreeGLUT
- GLU
- GNU Make
- MSYS2 / MinGW-w64

## Installation and Execution

### Windows

Install MSYS2 and open the MINGW64 terminal.

Install the required dependencies:

```bash
pacman -S --needed mingw-w64-x86_64-gcc mingw-w64-x86_64-freeglut make
```

Navigate to the project directory and run:

```bash
make
./evac.exe
```

### Linux (Debian/Ubuntu)

```bash
sudo apt update
sudo apt install build-essential libglut-dev libglu1-mesa-dev
make
./evac
```

## Controls

| Key | Function |
|-----|----------|
| W | Place wall |
| X | Place exit |
| P | Place person |
| F | Place fire |
| E | Eraser |
| B | Room fill |
| T | Select wall block |
| Space | Start / Pause simulation |
| Z | Reset simulation |
| + / - | Adjust simulation speed |
| V | Toggle evacuation paths |
| H | Toggle congestion heatmap |
| K | Toggle smoke visualization |
| M | Toggle minimap |
| Tab | Switch between 2D and 3D |
| C | Change camera mode |
| I | Follow next person |
| S | Save map |
| L | Load map |
| A | Store baseline layout |
| D | Compare layouts |
| Q | Quit |

## Algorithms and Concepts

- A* shortest path algorithm with hazard-aware costs
- Dynamic path replanning
- Probabilistic fire propagation
- Smoke diffusion
- Flood fill
- Geometric transformations
- Computer graphics rasterization
- Congestion analysis

## Project Structure

| File | Description |
|------|-------------|
| main.cpp | Application entry point and input handling |
| agents.cpp | Agent movement and pathfinding |
| fire.cpp | Fire and smoke simulation |
| grid.cpp | Building grid and map management |
| raster.cpp | Rasterization algorithms |
| transform.cpp | Geometric transformations |
| render2d.cpp | 2D rendering |
| render3d.cpp | 3D visualization |
| minimap.cpp | Minimap rendering |
| batch.cpp | Batch simulations and comparison |
| config.h | Simulation parameters |
| building.map | Sample building layout |
| Makefile | Build configuration |

## Layout Comparison

The simulator supports comparison of two building layouts
using ten simulation runs per layout with paired random seeds.

The results are exported to comparison.csv and include:

- Evacuation time
- Number of escaped individuals
- Number of trapped individuals
- Number of casualties

## Disclaimer

This simulator is intended for educational and experimental
purposes and should not be used for real-world building
safety certification.


<img width="400" height="400" alt="image" src="https://github.com/user-attachments/assets/edffac9d-260a-4435-85f9-191f8cec6060" />

<img width="400" height="400" alt="image" src="https://github.com/user-attachments/assets/8c3cae40-e80b-4309-9c18-df433209af67" />


