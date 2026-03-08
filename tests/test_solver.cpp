// test_solver.cpp — GoogleTest suite for the FrameSolver.
//
// Tests use analytically verifiable beam/frame problems.

#include <gtest/gtest.h>
#include <cmath>
#include "../src/core/FrameSolver.h"
#include "../src/core/Types.h"
#include "../src/io/JsonIO.h"

using namespace truss;

static constexpr double TOL = 1e-3;  // tolerance for force/moment comparisons

// ============================================================================
// Test 1: Simply-supported beam with midspan point load
//
//         P = 10 kN
//           ↓
//    1 ======= 2 ======= 3
//    △                     ○
//    (pin)              (roller)
//
//  L_total = 4 m,  E = 200000,  A = 0.01,  I = 0.0001
//
//  Expected:
//    R1 = R3 = P/2 = 5 kN  (vertical reactions)
//    Element 1 (1→2): Q_i = 5, M_i = 0, M_j = PL/4 = 10
//    Element 2 (2→3): Q_i = -5, M_i = 10, M_j = 0
// ============================================================================

TEST(FrameSolver, SimplySupportedBeam_MidspanLoad)
{
    FrameModel model;
    model.section = { 200000.0, 0.01, 0.0001 };

    model.nodes = {
        { 1, 0.0, 0.0 },
        { 2, 2.0, 0.0 },
        { 3, 4.0, 0.0 },
    };

    model.elements = {
        { 1, 1, 2 },
        { 2, 2, 3 },
    };

    // Node 1: pin support (X + Y fixed)
    // Node 3: roller support (Y fixed only)
    model.bcs = {
        { 1, true, true, false },
        { 3, false, true, false },
    };

    // 10 kN downward at node 2
    model.nodal_loads = {
        { 2, 0.0, -10.0, 0.0 },
    };

    FrameSolver solver;
    AnalysisResult result = solver.solve(model);

    ASSERT_TRUE(result.ok) << result.error;
    ASSERT_EQ(result.element_forces.size(), 2u);

    // Element 1 (node 1 → node 2): shear = +5, moment from 0 to 10
    const auto& e1 = result.element_forces[0];
    EXPECT_NEAR(e1.Ni, 0.0,  TOL);        // No axial force
    EXPECT_NEAR(e1.Qi, 5.0,  TOL);        // Shear at i-end = R1
    EXPECT_NEAR(e1.Mi, 0.0,  TOL);        // Moment at pin = 0
    EXPECT_NEAR(e1.Mj, 10.0, TOL);        // Moment at midspan = PL/4

    // Element 2 (node 2 → node 3): shear = -5, moment from 10 to 0
    const auto& e2 = result.element_forces[1];
    EXPECT_NEAR(e2.Ni, 0.0,   TOL);
    EXPECT_NEAR(e2.Qi, -5.0,  TOL);       // Shear (downward region)
    EXPECT_NEAR(e2.Mi, 10.0,  TOL);       // Moment at midspan
    EXPECT_NEAR(e2.Mj, 0.0,   TOL);       // Moment at roller = 0
}

// ============================================================================
// Test 2: Cantilever beam with tip load
//
//    |===========> P = 5 kN (horizontal, at free end)
//    1            2
//  (fixed)     (free)
//
//  L = 3 m,  E = 100000,  A = 0.02,  I = 0.001
//
//  Expected:
//    Axial: N = -5 (compression from left)
//    Shear: Q = 0 (no transverse load)
//    Moment: M = 0 (no transverse load)
// ============================================================================

TEST(FrameSolver, Cantilever_AxialLoad)
{
    FrameModel model;
    model.section = { 100000.0, 0.02, 0.001 };

    model.nodes = {
        { 1, 0.0, 0.0 },
        { 2, 3.0, 0.0 },
    };
    model.elements = { { 1, 1, 2 } };

    // Node 1: fully fixed
    model.bcs = { { 1, true, true, true } };

    // 5 kN in +X at node 2
    model.nodal_loads = { { 2, 5.0, 0.0, 0.0 } };

    FrameSolver solver;
    AnalysisResult result = solver.solve(model);

    ASSERT_TRUE(result.ok) << result.error;

    const auto& e = result.element_forces[0];
    EXPECT_NEAR(e.Ni, -5.0, TOL);  // Axial compression at i-end
    EXPECT_NEAR(e.Qi, 0.0,  TOL);  // No shear
    EXPECT_NEAR(e.Mi, 0.0,  TOL);  // No moment
}

// ============================================================================
// Test 3: Cantilever with transverse tip load
//
//    Fixed |========== ↓ P = 6 kN
//          1          2
//    L = 2 m
//
//  Expected:
//    Q_i = 6, M_i = -PL = -12  (or +12 depending on sign convention)
// ============================================================================

TEST(FrameSolver, Cantilever_TransverseLoad)
{
    FrameModel model;
    model.section = { 200000.0, 0.01, 0.0001 };

    model.nodes = {
        { 1, 0.0, 0.0 },
        { 2, 2.0, 0.0 },
    };
    model.elements = { { 1, 1, 2 } };
    model.bcs = { { 1, true, true, true } };
    model.nodal_loads = { { 2, 0.0, -6.0, 0.0 } };

    FrameSolver solver;
    AnalysisResult result = solver.solve(model);

    ASSERT_TRUE(result.ok) << result.error;

    const auto& e = result.element_forces[0];
    EXPECT_NEAR(e.Qi, 6.0, TOL);            // Shear at fixed end
    EXPECT_NEAR(std::abs(e.Mi), 12.0, TOL);  // Moment magnitude = P*L
    EXPECT_NEAR(e.Qj, -6.0, TOL);           // Shear at free end
}

// ============================================================================
// Test 4: JSON round-trip (serialize + parse + solve)
// ============================================================================

TEST(JsonIO, RoundTrip)
{
    FrameModel model;
    model.section = { 200000.0, 0.01, 0.0001 };
    model.nodes = { { 1, 0, 0 }, { 2, 2, 0 }, { 3, 4, 0 } };
    model.elements = { { 1, 1, 2 }, { 2, 2, 3 } };
    model.bcs = { { 1, true, true, false }, { 3, false, true, false } };
    model.nodal_loads = { { 2, 0, -10, 0 } };

    // Solve original
    FrameSolver solver;
    AnalysisResult res1 = solver.solve(model);
    ASSERT_TRUE(res1.ok);

    // Serialize to JSON string
    std::string json_str = truss::io::result_to_json(model, res1);
    EXPECT_FALSE(json_str.empty());

    // Parse back
    FrameModel model2;
    std::string err;
    ASSERT_TRUE(truss::io::parse_model(json_str, model2, err)) << err;

    // Re-solve and verify same results
    AnalysisResult res2 = solver.solve(model2);
    ASSERT_TRUE(res2.ok);
    ASSERT_EQ(res2.element_forces.size(), res1.element_forces.size());

    for (size_t i = 0; i < res1.element_forces.size(); ++i) {
        EXPECT_NEAR(res2.element_forces[i].Qi, res1.element_forces[i].Qi, 1e-6);
        EXPECT_NEAR(res2.element_forces[i].Mi, res1.element_forces[i].Mi, 1e-6);
    }
}

// ============================================================================
// Test 5: Error handling — empty model
// ============================================================================

TEST(FrameSolver, EmptyModel)
{
    FrameModel model;
    FrameSolver solver;
    AnalysisResult result = solver.solve(model);
    EXPECT_FALSE(result.ok);
    EXPECT_FALSE(result.error.empty());
}

// ============================================================================
// Test 6: Error handling — invalid node reference
// ============================================================================

TEST(FrameSolver, InvalidNodeRef)
{
    FrameModel model;
    model.section = { 1, 1, 1 };
    model.nodes = { { 1, 0, 0 } };
    model.elements = { { 1, 1, 99 } };  // node 99 doesn't exist

    FrameSolver solver;
    AnalysisResult result = solver.solve(model);
    EXPECT_FALSE(result.ok);
}
