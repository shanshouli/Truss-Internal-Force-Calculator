// FrameSolver.cpp — Direct stiffness method for 2D rigid frames.
//
// This is a faithful port of the original VC6 solver (CTrussDoc::OnCalculate)
// into modern C++ with dynamic allocation and proper error handling.

#include "FrameSolver.h"
#include <cmath>
#include <algorithm>

namespace truss {

// Penalty value for imposing BCs (large number method)
static constexpr double PENALTY = 1.0e20;

// ============================================================================
// Public API
// ============================================================================

AnalysisResult FrameSolver::solve(const FrameModel& model) const
{
    AnalysisResult result;

    const int NN = static_cast<int>(model.nodes.size());
    const int NE = static_cast<int>(model.elements.size());

    if (NN == 0 || NE == 0) {
        result.error = "Model must have at least one node and one element.";
        return result;
    }

    const int N = 3 * NN;  // total DOFs

    // -- Step 1: Assemble global stiffness matrix (stored row-major, N×N) --
    std::vector<double> K(N * N, 0.0);

    for (const auto& elem : model.elements) {
        const Node* ni = find_node(model, elem.node_i);
        const Node* nj = find_node(model, elem.node_j);
        if (!ni || !nj) {
            result.error = "Element " + std::to_string(elem.id) +
                           " references an undefined node.";
            return result;
        }

        ElemGeom g = element_geometry(*ni, *nj);
        if (g.L < 1e-12) {
            result.error = "Element " + std::to_string(elem.id) +
                           " has zero length.";
            return result;
        }

        // Global DOF indices (0-based): node k → DOFs 3*(k-1), 3*(k-1)+1, 3*(k-1)+2
        int gi = 3 * (elem.node_i - 1);
        int gj = 3 * (elem.node_j - 1);

        assemble_element(model.section, g, gi, gj, N, K);
    }

    // -- Step 2: Apply boundary conditions (penalty method) --
    for (const auto& bc : model.bcs) {
        int base = 3 * (bc.node_id - 1);
        if (base < 0 || base + 2 >= N) {
            result.error = "BC references invalid node " +
                           std::to_string(bc.node_id);
            return result;
        }
        if (bc.fix_x)     apply_penalty(K, base,     N);
        if (bc.fix_y)     apply_penalty(K, base + 1, N);
        if (bc.fix_theta) apply_penalty(K, base + 2, N);
    }

    // -- Step 3: Assemble load vector --
    std::vector<double> P(N, 0.0);

    for (const auto& nl : model.nodal_loads) {
        int base = 3 * (nl.node_id - 1);
        if (base < 0 || base + 2 >= N) {
            result.error = "Nodal load references invalid node " +
                           std::to_string(nl.node_id);
            return result;
        }
        P[base]     += nl.Px;
        P[base + 1] += nl.Py;
        P[base + 2] += nl.M;
    }

    for (const auto& ml : model.member_loads) {
        add_member_load(model, ml, P);
    }

    // -- Step 4: Gaussian elimination (forward sweep) --
    if (!forward_eliminate(K, P, N)) {
        result.error = "Stiffness matrix is singular (check BCs).";
        return result;
    }

    // -- Step 5: Back-substitution → displacements --
    back_substitute(K, P, N);

    result.displacements = P;  // P now holds the displacement vector

    // -- Step 6: Recover element end-forces --
    result.element_forces.reserve(NE);
    for (const auto& elem : model.elements) {
        const Node* ni = find_node(model, elem.node_i);
        const Node* nj = find_node(model, elem.node_j);
        ElemGeom g = element_geometry(*ni, *nj);
        int gi = 3 * (elem.node_i - 1);
        int gj = 3 * (elem.node_j - 1);
        result.element_forces.push_back(
            recover_forces(model.section, g, gi, gj, result.displacements, elem.id));
    }

    result.ok = true;
    return result;
}

// ============================================================================
// Private helpers
// ============================================================================

const Node* FrameSolver::find_node(const FrameModel& model, int id)
{
    for (const auto& n : model.nodes)
        if (n.id == id) return &n;
    return nullptr;
}

FrameSolver::ElemGeom FrameSolver::element_geometry(const Node& ni, const Node& nj)
{
    double dx = nj.x - ni.x;
    double dy = nj.y - ni.y;
    double L  = std::sqrt(dx * dx + dy * dy);
    return { L, dx / L, dy / L };
}

// Assemble 6×6 frame element stiffness into the global matrix.
// DOF order per node: [u, v, θ].  Element DOFs: [u_i, v_i, θ_i, u_j, v_j, θ_j].
//
// The element stiffness in global coordinates combines:
//   - Axial:   EA/L terms rotated by direction cosines
//   - Bending: 12EI/L³, 6EI/L², 4EI/L, 2EI/L terms rotated similarly
//
// This matches the classical 2D beam-column element formulation
// (see e.g., McGuire, Gallagher & Ziemian, "Matrix Structural Analysis").
void FrameSolver::assemble_element(const Section& sec, const ElemGeom& g,
                                   int gi, int gj, int N,
                                   std::vector<double>& K)
{
    double c  = g.cos_a;
    double s  = g.sin_a;
    double L  = g.L;
    double EAL = sec.E * sec.A / L;

    // Axial stiffness components
    double a1 = EAL * c * c;
    double a2 = EAL * c * s;
    double a3 = EAL * s * s;

    // Bending stiffness components
    double EI  = sec.E * sec.I;
    double b4  = EI / (L*L*L) * s * s;    // * 12 when used
    double b5  = EI / (L*L*L) * c * c;
    double b6  = EI / (L*L*L) * c * s;
    double b7  = EI / (L*L)   * s;        // * 6 when used
    double b8  = EI / (L*L)   * c;
    double b9  = EI / L;                   // * 4 or * 2 when used

    // Macro for row-major indexing
    #define KK(r,c) K[(r)*N + (c)]

    // ---- Row gi+0 (u_i) ----
    KK(gi,   gi)   += a1 + 12*b4;
    KK(gi,   gi+1) += a2 - 12*b6;
    KK(gi,   gi+2) += -6*b7;
    KK(gi,   gj)   += -a1 - 12*b4;
    KK(gi,   gj+1) += -a2 + 12*b6;
    KK(gi,   gj+2) += -6*b7;

    // ---- Row gi+1 (v_i) ----
    KK(gi+1, gi+1) += a3 + 12*b5;
    KK(gi+1, gi+2) += 6*b8;
    KK(gi+1, gj)   += -a2 + 12*b6;
    KK(gi+1, gj+1) += -a3 - 12*b5;
    KK(gi+1, gj+2) += 6*b8;

    // ---- Row gi+2 (θ_i) ----
    KK(gi+2, gi+2) += 4*b9;
    KK(gi+2, gj)   += 6*b7;
    KK(gi+2, gj+1) += -6*b8;
    KK(gi+2, gj+2) += 2*b9;

    // ---- Row gj+0 (u_j) ----
    KK(gj,   gi)   += -a1 - 12*b4;
    KK(gj,   gi+1) += -a2 + 12*b6;
    KK(gj,   gi+2) += 6*b7;
    KK(gj,   gj)   += a1 + 12*b4;
    KK(gj,   gj+1) += a2 - 12*b6;
    KK(gj,   gj+2) += 6*b7;

    // ---- Row gj+1 (v_j) ----
    KK(gj+1, gi)   += -a2 + 12*b6;
    KK(gj+1, gi+1) += -a3 - 12*b5;
    KK(gj+1, gi+2) += -6*b8;
    KK(gj+1, gj)   += a2 - 12*b6;
    KK(gj+1, gj+1) += a3 + 12*b5;
    KK(gj+1, gj+2) += -6*b8;

    // ---- Row gj+2 (θ_j) ----
    KK(gj+2, gi)   += -6*b7;
    KK(gj+2, gi+1) += 6*b8;
    KK(gj+2, gi+2) += 2*b9;
    KK(gj+2, gj)   += 6*b7;
    KK(gj+2, gj+1) += -6*b8;
    KK(gj+2, gj+2) += 4*b9;

    #undef KK
}

void FrameSolver::apply_penalty(std::vector<double>& K, int dof, int N)
{
    K[dof * N + dof] = PENALTY;
}

void FrameSolver::add_member_load(const FrameModel& model,
                                  const MemberLoad& ml,
                                  std::vector<double>& P)
{
    // Find the element
    const Element* elem = nullptr;
    for (const auto& e : model.elements)
        if (e.id == ml.elem_id) { elem = &e; break; }
    if (!elem) return;

    const Node* ni = find_node(model, elem->node_i);
    const Node* nj = find_node(model, elem->node_j);
    if (!ni || !nj) return;

    ElemGeom g = element_geometry(*ni, *nj);
    double L = g.L;
    double a = ml.distance;
    double q = ml.intensity;

    // Fixed-end forces at i-end and j-end (in local coordinates,
    // applied as global loads assuming horizontal element for now —
    // matching original code behavior).
    int base_i = 3 * (elem->node_i - 1);
    int base_j = 3 * (elem->node_j - 1);

    if (ml.type == MemberLoadType::Uniform) {
        // Equivalent nodal forces for partial UDL from i-end over length 'a'
        double Ri = q * a / (2*L*L*L) * (2*L*L*L - 2*L*a*a + a*a*a);
        double Mi = q * a*a * (6*L*L - 8*L*a + 3*a*a) / (12*L*L);
        double Rj = q * a - Ri;
        double Mj = q * a*a*a / (12*L*L) * (4*L - 3*a); // not in original but for completeness

        P[base_i + 1] += Ri;
        P[base_i + 2] += Mi;
        P[base_j + 1] += Rj;
        P[base_j + 2] -= Mj;
    }
    else if (ml.type == MemberLoadType::Concentrated) {
        // Equivalent nodal forces for a point load P at distance 'a' from i-end
        double b = L - a;
        P[base_i + 1] += q * b*b * (L + 2*a) / (L*L*L);
        P[base_i + 2] += q * a * b*b / (L*L);
        P[base_j + 1] += q * a*a * (L + 2*b) / (L*L*L);
        P[base_j + 2] -= q * a*a * b / (L*L);
    }
}

bool FrameSolver::forward_eliminate(std::vector<double>& K,
                                    std::vector<double>& P, int N)
{
    for (int i = 0; i < N - 1; ++i) {
        double pivot = K[i * N + i];
        if (std::abs(pivot) < 1e-30) return false;

        for (int j = i + 1; j < N; ++j) {
            double factor = K[j * N + i] / pivot;
            for (int k = i; k < N; ++k) {
                K[j * N + k] -= K[i * N + k] * factor;
            }
            P[j] -= P[i] * factor;
        }
    }
    return true;
}

void FrameSolver::back_substitute(const std::vector<double>& K,
                                  std::vector<double>& P, int N)
{
    P[N - 1] /= K[(N-1) * N + (N-1)];
    for (int i = N - 2; i >= 0; --i) {
        for (int j = i + 1; j < N; ++j) {
            P[i] -= K[i * N + j] * P[j];
        }
        P[i] /= K[i * N + i];
    }
}

ElementResult FrameSolver::recover_forces(const Section& sec, const ElemGeom& g,
                                          int gi, int gj,
                                          const std::vector<double>& d,
                                          int elem_id)
{
    double c   = g.cos_a;
    double s   = g.sin_a;
    double L   = g.L;
    double EAL = sec.E * sec.A / L;
    double EI  = sec.E * sec.I;

    // Shorthand for displacements
    double ui = d[gi],   vi = d[gi+1], ti = d[gi+2];
    double uj = d[gj],   vj = d[gj+1], tj = d[gj+2];

    ElementResult r;
    r.elem_id = elem_id;

    // Axial force at i-end (tension positive)
    r.Ni = EAL * ((ui - uj) * c + (vi - vj) * s);

    // Shear at i-end
    r.Qi = 12*EI/(L*L*L) * ((uj - ui)*s - (vj - vi)*c)
         +  6*EI/(L*L)   * (ti + tj);

    // Moment at i-end
    r.Mi = 6*EI/(L*L) * ((uj - ui)*s - (vj - vi)*c)
         + 2*EI/L     * (2*ti + tj);

    // Axial force at j-end
    r.Nj = EAL * ((vj - vi)*s + (uj - ui)*c);

    // Shear at j-end
    r.Qj = 12*EI/(L*L*L) * ((ui - uj)*s - (vi - vj)*c)
         -  6*EI/(L*L)   * (ti + tj);

    // Moment at j-end
    r.Mj = 6*EI/(L*L) * ((uj - ui)*s - (vj - vi)*c)
         + 2*EI/L     * (ti + 2*tj);

    return r;
}

} // namespace truss
