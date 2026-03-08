# TrussFrame v2.0 — 2D Frame Structural Analysis

A cross-platform desktop application for linear-elastic analysis of 2D rigid frames using the **direct stiffness method**. Completely rewritten in modern C++17 with a clean separation between the solver core, JSON I/O, and GUI.

![stack](https://img.shields.io/badge/C%2B%2B-17-blue)
![build](https://img.shields.io/badge/build-CMake%203.20+-green)
![gui](https://img.shields.io/badge/GUI-Dear%20ImGui-orange)
![test](https://img.shields.io/badge/tests-GoogleTest-yellow)

---

## Architecture

```
TrussFrame-v2/
├── CMakeLists.txt              CMake build (fetches all dependencies automatically)
├── src/
│   ├── core/                   Pure C++ solver — zero GUI dependency
│   │   ├── Types.h             Data structures: Node, Element, Section, Load, Result
│   │   ├── FrameSolver.h       Solver interface
│   │   └── FrameSolver.cpp     Direct stiffness method implementation
│   ├── io/                     JSON serialization layer
│   │   ├── JsonIO.h
│   │   └── JsonIO.cpp          nlohmann/json-based read/write
│   └── app/                    GUI application
│       └── main.cpp            Dear ImGui + GLFW + OpenGL3 frontend
├── tests/
│   └── test_solver.cpp         GoogleTest suite (6 tests including verification examples)
└── examples/
    ├── simply_supported_beam.json
    └── portal_frame.json
```

**Key design decisions:**

- **Solver is a library**, not an application. You can embed `truss_core` in any project, call `FrameSolver::solve()`, and get results back with no GUI code involved.
- **Dynamic allocation** replaces the old fixed `K[60][60]`. Node count is limited only by available memory.
- **Full symmetry assembly** — the global stiffness matrix is fully populated (not just upper triangle), matching the original code's approach for simplicity.
- **Penalty method** for boundary conditions (same as original).
- **Gaussian elimination** without pivoting (same as original; adequate for well-conditioned structural problems).

---

## Build Instructions

### Prerequisites

- **CMake 3.20+**
- **C++17 compiler**: GCC 9+, Clang 10+, MSVC 2019+, or Apple Clang 12+
- **OpenGL** headers and drivers (pre-installed on most systems)
- **Internet access** for the first build (CMake `FetchContent` downloads dependencies)

### Build (all platforms)

```bash
git clone <this-repo>
cd TrussFrame-v2

cmake -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --config Release

# Run GUI
./build/TrussFrame examples/simply_supported_beam.json

# Run tests
cd build && ctest --output-on-failure
```

### Build options

| Option | Default | Description |
|--------|---------|-------------|
| `TRUSSFRAME_BUILD_GUI` | `ON` | Build the ImGui desktop app |
| `TRUSSFRAME_BUILD_TESTS` | `ON` | Build the GoogleTest suite |

To build only the solver library and tests (no GUI, no OpenGL required):

```bash
cmake -B build -DTRUSSFRAME_BUILD_GUI=OFF
cmake --build build
```

### Platform-specific notes

**Linux (Ubuntu/Debian):**
```bash
sudo apt install build-essential cmake libgl-dev libxrandr-dev libxinerama-dev libxcursor-dev libxi-dev
```

**macOS:**
```bash
brew install cmake
# Xcode command-line tools provide the rest
```

**Windows (Visual Studio 2022):**
```bash
cmake -B build -G "Visual Studio 17 2022"
cmake --build build --config Release
```

---

## JSON Input Format

Models are defined in JSON. All IDs are **1-based**.

```jsonc
{
  "section": {
    "E": 200000,        // Young's modulus (consistent units)
    "A": 0.01,          // Cross-section area
    "I": 0.0001         // Second moment of area
  },
  "nodes": [
    { "id": 1, "x": 0.0, "y": 0.0 },
    { "id": 2, "x": 2.0, "y": 0.0 },
    { "id": 3, "x": 4.0, "y": 0.0 }
  ],
  "elements": [
    { "id": 1, "node_i": 1, "node_j": 2 },
    { "id": 2, "node_i": 2, "node_j": 3 }
  ],
  "boundary_conditions": [
    { "node_id": 1, "fix_x": true,  "fix_y": true,  "fix_theta": false },
    { "node_id": 3, "fix_x": false, "fix_y": true,  "fix_theta": false }
  ],
  "nodal_loads": [
    { "node_id": 2, "Px": 0, "Py": -10, "M": 0 }
  ],
  "member_loads": [
    { "elem_id": 1, "type": 1, "intensity": 5.0, "distance": 2.0 }
  ]
}
```

**Member load types:** `1` = uniform distributed load over length `distance` from i-end; `2` = concentrated force at distance from i-end.

**Sign conventions:** X positive rightward, Y positive upward, M positive counter-clockwise. Downward forces use negative `Py`.

---

## JSON Output Format

After solving, results can be saved as JSON:

```jsonc
{
  "section": { ... },
  "nodes": [ ... ],
  "elements": [ ... ],
  "result": {
    "ok": true,
    "error": "",
    "displacements": [u1, v1, θ1, u2, v2, θ2, ...],
    "element_forces": [
      {
        "elem_id": 1,
        "Ni": 0.0, "Qi": 5.0, "Mi": 0.0,
        "Nj": 0.0, "Qj":-5.0, "Mj": 10.0
      },
      ...
    ]
  }
}
```

---

## GUI Usage

The application opens with a left panel (controls) and a right panel (model viewport).

**Loading a model:** Either pass a JSON file as a command-line argument, or type the path in the "JSON Path" field and click **Load JSON**.

**Manual entry:** Expand "Model Input (manual)" and type data in semicolon-separated rows. Click **Apply Manual Input** to update the model.

**Solving:** Click the green **Solve** button. Results appear in the "Results" section and can be expanded to show per-node displacements.

**Saving:** Enter an output path and click **Save Results** to write a full JSON report.

**Viewport:** Shows the structural model with node labels, element lines, support symbols (triangles for pins, circles for rollers), and load arrows.

---

## Tests

The GoogleTest suite (`tests/test_solver.cpp`) includes:

| # | Test | What it verifies |
|---|------|------------------|
| 1 | `SimplySupportedBeam_MidspanLoad` | Reactions, shear, and moment against exact solution (P=10 kN, L=4 m) |
| 2 | `Cantilever_AxialLoad` | Pure axial response, zero shear/moment |
| 3 | `Cantilever_TransverseLoad` | Tip-loaded cantilever: Q=P, M=PL at fixed end |
| 4 | `JsonIO.RoundTrip` | Serialize model → JSON → parse → re-solve → compare results |
| 5 | `EmptyModel` | Graceful error on empty input |
| 6 | `InvalidNodeRef` | Graceful error on bad element connectivity |

Run with:

```bash
cd build && ctest --output-on-failure
# or directly:
./build/truss_tests
```

---

## Migration from v1.0 (VC6/MFC)

| Aspect | v1.0 (2005) | v2.0 (2026) |
|--------|-------------|-------------|
| Language | C++ (VC6 dialect) | C++17 |
| Build | .dsp/.dsw (VC6 only) | CMake 3.20+ (any compiler) |
| GUI | MFC (Windows only) | Dear ImGui + GLFW (cross-platform) |
| Containers | `CArray`, `CString` | `std::vector`, `std::string` |
| Matrix size | Fixed 60×60 (20 nodes max) | Dynamic (limited only by RAM) |
| I/O | Custom CSV in MFC dialogs | JSON files (nlohmann/json) |
| Testing | None | GoogleTest with analytical verification |
| Encoding | GBK | UTF-8 |
| Language | Chinese UI + comments | English throughout |

The core algorithm (element stiffness formulation, penalty BCs, Gaussian elimination, force recovery) is faithfully preserved from the original.

---

## Limitations & Future Work

- All elements share one section (E, A, I). Per-element sections could be added to `Element`.
- The solver uses dense Gaussian elimination without pivoting. For large models (>100 nodes), consider integrating Eigen for sparse solvers.
- Member loads are converted to equivalent nodal loads. The results do not currently include the superposition of fixed-end forces for element-level SFD/BMD recovery.
- No undo/redo in the GUI.

## Acknowledgments

This project is based on the course project from:

> **Matrix Analysis of Structures and Programming**
> East China Jiaotong University
> Instructor: **Prof. Weijin Zhang**

The original VC6/MFC implementation (circa 2005) demonstrated the direct
stiffness method for 2D frame analysis. This v2.0 rewrite modernizes the
codebase while preserving the core algorithm faithfully.

## License

Academic / educational use. Original algorithm circa 2005, modernized 2026.
