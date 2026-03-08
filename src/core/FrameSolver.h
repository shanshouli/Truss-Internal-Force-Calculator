#pragma once
// FrameSolver.h — 2D frame analysis using the direct stiffness method.
//
// Pure computation, no GUI or I/O. Takes a FrameModel, returns an AnalysisResult.

#include "Types.h"

namespace truss {

class FrameSolver {
public:
    /// Run the full analysis pipeline:
    ///   1. Assemble global stiffness matrix
    ///   2. Apply boundary conditions (penalty method)
    ///   3. Assemble load vector (nodal + equivalent nodal from member loads)
    ///   4. Solve K·d = P by Gaussian elimination
    ///   5. Recover element end-forces
    AnalysisResult solve(const FrameModel& model) const;

private:
    // Helpers -----------------------------------------------------------------

    /// Look up a node by its 1-based ID.  Returns nullptr if not found.
    static const Node* find_node(const FrameModel& model, int id);

    /// Compute element length and direction cosines.
    struct ElemGeom {
        double L, cos_a, sin_a;
    };
    static ElemGeom element_geometry(const Node& ni, const Node& nj);

    /// Scatter the 6×6 element stiffness into the global matrix.
    static void assemble_element(const Section& sec, const ElemGeom& g,
                                 int gi, int gj, int N,
                                 std::vector<double>& K);

    /// Apply penalty-method constraint to a single DOF.
    static void apply_penalty(std::vector<double>& K, int dof, int N);

    /// Add equivalent nodal loads for one member load.
    static void add_member_load(const FrameModel& model,
                                const MemberLoad& ml,
                                std::vector<double>& P);

    /// Gaussian elimination: forward sweep on K and P (K is modified in-place).
    static bool forward_eliminate(std::vector<double>& K,
                                  std::vector<double>& P, int N);

    /// Back-substitution (P becomes displacement vector).
    static void back_substitute(const std::vector<double>& K,
                                std::vector<double>& P, int N);

    /// Recover local end-forces for one element.
    static ElementResult recover_forces(const Section& sec, const ElemGeom& g,
                                        int gi, int gj,
                                        const std::vector<double>& d,
                                        int elem_id);
};

} // namespace truss
