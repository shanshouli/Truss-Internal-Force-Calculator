#pragma once
// Types.h — Plain data structures for 2D frame structural analysis.
// No GUI or I/O dependencies; used by solver, JSON layer, and tests alike.

#include <cmath>
#include <string>
#include <vector>

namespace truss {

// ---------------------------------------------------------------------------
// Geometry & topology
// ---------------------------------------------------------------------------

struct Node {
    int    id;   // 1-based node number
    double x;
    double y;
};

struct Element {
    int id;      // 1-based element number
    int node_i;  // 1-based i-end node ID
    int node_j;  // 1-based j-end node ID
};

// ---------------------------------------------------------------------------
// Material / section (uniform for all elements in this version)
// ---------------------------------------------------------------------------

struct Section {
    double E = 1.0;   // Young's modulus
    double A = 1.0;   // Cross-section area
    double I = 1.0;   // Second moment of area (moment of inertia)
};

// ---------------------------------------------------------------------------
// Boundary conditions
// ---------------------------------------------------------------------------

struct BoundaryCondition {
    int  node_id;         // 1-based
    bool fix_x     = false;
    bool fix_y     = false;
    bool fix_theta = false;
};

// ---------------------------------------------------------------------------
// Loads
// ---------------------------------------------------------------------------

struct NodalLoad {
    int    node_id;  // 1-based
    double Px = 0.0;
    double Py = 0.0;
    double M  = 0.0;
};

enum class MemberLoadType {
    Uniform       = 1,   // Uniformly distributed load over length 'a' from i-end
    Concentrated  = 2    // Point force at distance 'a' from i-end
};

struct MemberLoad {
    int            elem_id;    // 1-based element number
    MemberLoadType type;
    double         intensity;  // q (distributed) or P (concentrated)
    double         distance;   // 'a' from the i-end
};

// ---------------------------------------------------------------------------
// Complete model input
// ---------------------------------------------------------------------------

struct FrameModel {
    Section                        section;
    std::vector<Node>              nodes;
    std::vector<Element>           elements;
    std::vector<BoundaryCondition> bcs;
    std::vector<NodalLoad>         nodal_loads;
    std::vector<MemberLoad>        member_loads;
};

// ---------------------------------------------------------------------------
// Results
// ---------------------------------------------------------------------------

/// End-forces for a single element in its local coordinate system.
struct ElementResult {
    int    elem_id;
    double Ni = 0.0;   // Axial force at i-end
    double Qi = 0.0;   // Shear force at i-end
    double Mi = 0.0;   // Bending moment at i-end
    double Nj = 0.0;   // Axial force at j-end
    double Qj = 0.0;   // Shear force at j-end
    double Mj = 0.0;   // Bending moment at j-end
};

struct AnalysisResult {
    bool                        ok = false;
    std::string                 error;
    std::vector<double>         displacements;  // size = 3 * num_nodes [u1,v1,θ1, u2,v2,θ2, ...]
    std::vector<ElementResult>  element_forces;
};

} // namespace truss
