// main.cpp — TrussFrame GUI application using Dear ImGui + GLFW + OpenGL3.
//
// Usage:
//   TrussFrame                      (opens empty, use GUI to load JSON)
//   TrussFrame path/to/model.json   (pre-loads a model file)

#include "core/FrameSolver.h"
#include "core/Types.h"
#include "io/JsonIO.h"

#include "imgui.h"
#include "imgui_impl_glfw.h"
#include "imgui_impl_opengl3.h"

#include <GLFW/glfw3.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

// ============================================================================
// Application state
// ============================================================================

static truss::FrameModel    g_model;
static truss::AnalysisResult g_result;
static char g_filepath[512] = "";
static char g_savepath[512] = "result.json";
static std::string g_status = "Ready. Load a JSON model or enter data manually.";
static bool g_has_result = false;

// Manual-entry buffers
static char g_buf_E[32] = "200000";
static char g_buf_A[32] = "0.01";
static char g_buf_I[32] = "0.0001";
static char g_buf_nodes[2048]   = "";  // e.g. "1,0,0;2,2,0;3,4,0"
static char g_buf_elems[2048]   = "";  // e.g. "1,1,2;2,2,3"
static char g_buf_bcs[1024]     = "";  // e.g. "1,1,1,0;3,0,1,0"
static char g_buf_loads[1024]   = "";  // e.g. "2,0,-10,0"

// ============================================================================
// Helpers
// ============================================================================

static void load_from_file()
{
    std::string err;
    if (truss::io::load_model(g_filepath, g_model, err)) {
        g_status = "Loaded: " + std::string(g_filepath) +
                   " (" + std::to_string(g_model.nodes.size()) + " nodes, " +
                   std::to_string(g_model.elements.size()) + " elements)";
        g_has_result = false;

        // Sync buffers
        snprintf(g_buf_E, sizeof(g_buf_E), "%g", g_model.section.E);
        snprintf(g_buf_A, sizeof(g_buf_A), "%g", g_model.section.A);
        snprintf(g_buf_I, sizeof(g_buf_I), "%g", g_model.section.I);
    } else {
        g_status = "Error: " + err;
    }
}

// Parse a simple CSV text into FrameModel fields.
// Nodes:    "id,x,y; id,x,y; ..."
// Elements: "id,i,j; id,i,j; ..."
// BCs:      "node,fx,fy,ftheta; ..."  (0/1)
// Loads:    "node,Px,Py,M; ..."
static void parse_manual_input()
{
    g_model = truss::FrameModel{};
    g_model.section.E = std::atof(g_buf_E);
    g_model.section.A = std::atof(g_buf_A);
    g_model.section.I = std::atof(g_buf_I);

    // Helper lambda: split string by ';', then by ','
    auto split_rows = [](const char* buf) -> std::vector<std::vector<std::string>> {
        std::vector<std::vector<std::string>> rows;
        std::string s(buf);
        size_t pos = 0;
        while (pos < s.size()) {
            size_t end = s.find(';', pos);
            if (end == std::string::npos) end = s.size();
            std::string row = s.substr(pos, end - pos);
            pos = end + 1;

            // Trim and skip empty
            while (!row.empty() && (row.front() == ' ' || row.front() == '\n')) row.erase(row.begin());
            while (!row.empty() && (row.back()  == ' ' || row.back()  == '\n')) row.pop_back();
            if (row.empty()) continue;

            std::vector<std::string> cols;
            size_t cp = 0;
            while (cp < row.size()) {
                size_t ce = row.find(',', cp);
                if (ce == std::string::npos) ce = row.size();
                std::string tok = row.substr(cp, ce - cp);
                while (!tok.empty() && tok.front() == ' ') tok.erase(tok.begin());
                while (!tok.empty() && tok.back()  == ' ') tok.pop_back();
                cols.push_back(tok);
                cp = ce + 1;
            }
            rows.push_back(cols);
        }
        return rows;
    };

    for (const auto& r : split_rows(g_buf_nodes)) {
        if (r.size() >= 3) {
            g_model.nodes.push_back({ std::atoi(r[0].c_str()),
                                      std::atof(r[1].c_str()),
                                      std::atof(r[2].c_str()) });
        }
    }
    for (const auto& r : split_rows(g_buf_elems)) {
        if (r.size() >= 3) {
            g_model.elements.push_back({ std::atoi(r[0].c_str()),
                                         std::atoi(r[1].c_str()),
                                         std::atoi(r[2].c_str()) });
        }
    }
    for (const auto& r : split_rows(g_buf_bcs)) {
        if (r.size() >= 4) {
            truss::BoundaryCondition bc;
            bc.node_id   = std::atoi(r[0].c_str());
            bc.fix_x     = std::atoi(r[1].c_str()) != 0;
            bc.fix_y     = std::atoi(r[2].c_str()) != 0;
            bc.fix_theta = std::atoi(r[3].c_str()) != 0;
            g_model.bcs.push_back(bc);
        }
    }
    for (const auto& r : split_rows(g_buf_loads)) {
        if (r.size() >= 4) {
            truss::NodalLoad nl;
            nl.node_id = std::atoi(r[0].c_str());
            nl.Px      = std::atof(r[1].c_str());
            nl.Py      = std::atof(r[2].c_str());
            nl.M       = std::atof(r[3].c_str());
            g_model.nodal_loads.push_back(nl);
        }
    }
}

static void run_solver()
{
    if (g_model.nodes.empty()) {
        parse_manual_input();
    }

    truss::FrameSolver solver;
    g_result = solver.solve(g_model);
    g_has_result = true;

    if (g_result.ok) {
        g_status = "Solved! " + std::to_string(g_result.element_forces.size()) +
                   " element(s) processed.";
    } else {
        g_status = "Solver error: " + g_result.error;
    }
}

static void save_results()
{
    std::string err;
    if (truss::io::save_result(g_savepath, g_model, g_result, err)) {
        g_status = "Results saved to: " + std::string(g_savepath);
    } else {
        g_status = "Save error: " + err;
    }
}

// ============================================================================
// OpenGL frame rendering (in an ImGui child window via ImDrawList)
// ============================================================================

static void draw_frame_viewport()
{
    ImVec2 canvas_p0 = ImGui::GetCursorScreenPos();
    ImVec2 canvas_sz = ImGui::GetContentRegionAvail();
    if (canvas_sz.x < 50.0f) canvas_sz.x = 50.0f;
    if (canvas_sz.y < 50.0f) canvas_sz.y = 50.0f;
    ImVec2 canvas_p1(canvas_p0.x + canvas_sz.x, canvas_p0.y + canvas_sz.y);

    ImDrawList* dl = ImGui::GetWindowDrawList();
    dl->AddRectFilled(canvas_p0, canvas_p1, IM_COL32(30, 30, 40, 255));
    dl->AddRect(canvas_p0, canvas_p1, IM_COL32(100, 100, 120, 255));

    if (g_model.nodes.empty()) {
        dl->AddText(ImVec2(canvas_p0.x + 10, canvas_p0.y + 10),
                    IM_COL32(150, 150, 150, 255), "No model loaded.");
        ImGui::Dummy(canvas_sz);
        return;
    }

    // Compute bounding box
    double xmin = 1e30, xmax = -1e30, ymin = 1e30, ymax = -1e30;
    for (const auto& n : g_model.nodes) {
        xmin = std::min(xmin, n.x); xmax = std::max(xmax, n.x);
        ymin = std::min(ymin, n.y); ymax = std::max(ymax, n.y);
    }
    double dx = xmax - xmin;  if (dx < 1e-6) dx = 1.0;
    double dy = ymax - ymin;  if (dy < 1e-6) dy = 1.0;

    float margin = 40.0f;
    float draw_w = canvas_sz.x - 2 * margin;
    float draw_h = canvas_sz.y - 2 * margin;
    float scale  = static_cast<float>(std::min(draw_w / dx, draw_h / dy));

    // Transform: model coords → screen coords
    auto to_screen = [&](double mx, double my) -> ImVec2 {
        float sx = canvas_p0.x + margin + static_cast<float>((mx - xmin) * scale);
        float sy = canvas_p1.y - margin - static_cast<float>((my - ymin) * scale); // flip Y
        return ImVec2(sx, sy);
    };

    // Draw elements as lines
    for (const auto& elem : g_model.elements) {
        const truss::Node* ni = nullptr;
        const truss::Node* nj = nullptr;
        for (const auto& n : g_model.nodes) {
            if (n.id == elem.node_i) ni = &n;
            if (n.id == elem.node_j) nj = &n;
        }
        if (ni && nj) {
            dl->AddLine(to_screen(ni->x, ni->y), to_screen(nj->x, nj->y),
                        IM_COL32(100, 200, 255, 255), 2.5f);
        }
    }

    // Draw nodes as circles
    for (const auto& n : g_model.nodes) {
        ImVec2 p = to_screen(n.x, n.y);
        dl->AddCircleFilled(p, 5.0f, IM_COL32(255, 255, 100, 255));
        char label[16];
        snprintf(label, sizeof(label), "%d", n.id);
        dl->AddText(ImVec2(p.x + 8, p.y - 12), IM_COL32(200, 200, 200, 255), label);
    }

    // Draw BC symbols (triangles for pin, squares for fixed)
    for (const auto& bc : g_model.bcs) {
        for (const auto& n : g_model.nodes) {
            if (n.id == bc.node_id) {
                ImVec2 p = to_screen(n.x, n.y);
                if (bc.fix_x && bc.fix_y) {
                    // Fixed support: small triangle
                    dl->AddTriangleFilled(
                        ImVec2(p.x, p.y + 5),
                        ImVec2(p.x - 8, p.y + 18),
                        ImVec2(p.x + 8, p.y + 18),
                        IM_COL32(255, 100, 100, 200));
                } else if (bc.fix_y) {
                    // Roller: circle under
                    dl->AddCircle(ImVec2(p.x, p.y + 14), 6.0f,
                                  IM_COL32(100, 255, 100, 200), 12, 1.5f);
                }
                break;
            }
        }
    }

    // Draw load arrows
    for (const auto& nl : g_model.nodal_loads) {
        for (const auto& n : g_model.nodes) {
            if (n.id == nl.node_id) {
                ImVec2 p = to_screen(n.x, n.y);
                if (std::abs(nl.Py) > 1e-10) {
                    float dir = (nl.Py < 0) ? 1.0f : -1.0f;
                    ImVec2 tip = p;
                    ImVec2 tail(p.x, p.y - dir * 35);
                    dl->AddLine(tail, tip, IM_COL32(255, 50, 50, 255), 2.0f);
                    dl->AddTriangleFilled(
                        tip,
                        ImVec2(tip.x - 5, tip.y - dir * 10),
                        ImVec2(tip.x + 5, tip.y - dir * 10),
                        IM_COL32(255, 50, 50, 255));
                    char buf[32];
                    snprintf(buf, sizeof(buf), "%.1f", std::abs(nl.Py));
                    dl->AddText(ImVec2(tail.x + 6, tail.y - 5),
                                IM_COL32(255, 150, 150, 255), buf);
                }
                if (std::abs(nl.Px) > 1e-10) {
                    float dir = (nl.Px > 0) ? 1.0f : -1.0f;
                    ImVec2 tip = p;
                    ImVec2 tail(p.x - dir * 35, p.y);
                    dl->AddLine(tail, tip, IM_COL32(50, 255, 50, 255), 2.0f);
                    dl->AddTriangleFilled(
                        tip,
                        ImVec2(tip.x - dir * 10, tip.y - 5),
                        ImVec2(tip.x - dir * 10, tip.y + 5),
                        IM_COL32(50, 255, 50, 255));
                }
                break;
            }
        }
    }

    ImGui::Dummy(canvas_sz);
}

// ============================================================================
// Main
// ============================================================================

static void glfw_error_callback(int error, const char* description)
{
    fprintf(stderr, "GLFW Error %d: %s\n", error, description);
}

int main(int argc, char** argv)
{
    // Pre-load file from command line
    if (argc >= 2) {
        strncpy(g_filepath, argv[1], sizeof(g_filepath) - 1);
        load_from_file();
    }

    glfwSetErrorCallback(glfw_error_callback);
    if (!glfwInit()) return 1;

    // GL 3.3 + GLSL 330
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
#ifdef __APPLE__
    glfwWindowHint(GLFW_OPENGL_FORWARD_COMPAT, GL_TRUE);
#endif

    GLFWwindow* window = glfwCreateWindow(1280, 800, "TrussFrame v2.0 — 2D Frame Analysis", nullptr, nullptr);
    if (!window) { glfwTerminate(); return 1; }
    glfwMakeContextCurrent(window);
    glfwSwapInterval(1);

    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImGuiIO& io = ImGui::GetIO(); (void)io;
    io.ConfigFlags |= ImGuiConfigFlags_NavEnableKeyboard;

    ImGui::StyleColorsDark();
    ImGuiStyle& style = ImGui::GetStyle();
    style.WindowRounding   = 4.0f;
    style.FrameRounding    = 3.0f;
    style.GrabRounding     = 3.0f;
    style.FramePadding     = ImVec2(8, 4);

    ImGui_ImplGlfw_InitForOpenGL(window, true);
    ImGui_ImplOpenGL3_Init("#version 330");

    while (!glfwWindowShouldClose(window)) {
        glfwPollEvents();
        ImGui_ImplOpenGL3_NewFrame();
        ImGui_ImplGlfw_NewFrame();
        ImGui::NewFrame();

        // ------ Main dockspace-like layout: left panel + right viewport ------
        int display_w, display_h;
        glfwGetFramebufferSize(window, &display_w, &display_h);

        float panel_w = 400.0f;
        if (panel_w > display_w * 0.5f) panel_w = display_w * 0.5f;

        // ---- Left Panel: Controls ----
        ImGui::SetNextWindowPos(ImVec2(0, 0));
        ImGui::SetNextWindowSize(ImVec2(panel_w, (float)display_h));
        ImGui::Begin("Controls", nullptr,
                     ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove |
                     ImGuiWindowFlags_NoCollapse);

        // File I/O
        if (ImGui::CollapsingHeader("File I/O", ImGuiTreeNodeFlags_DefaultOpen)) {
            ImGui::InputText("JSON Path", g_filepath, sizeof(g_filepath));
            if (ImGui::Button("Load JSON")) load_from_file();
            ImGui::SameLine();
            if (ImGui::Button("Save Results")) {
                if (g_has_result) save_results();
                else g_status = "No results to save. Run solver first.";
            }
            ImGui::InputText("Save Path", g_savepath, sizeof(g_savepath));
        }

        ImGui::Separator();

        // Section properties
        if (ImGui::CollapsingHeader("Section Properties", ImGuiTreeNodeFlags_DefaultOpen)) {
            ImGui::InputText("E (Young's modulus)", g_buf_E, sizeof(g_buf_E));
            ImGui::InputText("A (Cross-section area)", g_buf_A, sizeof(g_buf_A));
            ImGui::InputText("I (Moment of inertia)", g_buf_I, sizeof(g_buf_I));
        }

        // Manual input
        if (ImGui::CollapsingHeader("Model Input (manual)")) {
            ImGui::TextWrapped("Format: id,x,y; ... (semicolon-separated rows)");
            ImGui::InputTextMultiline("Nodes##in", g_buf_nodes, sizeof(g_buf_nodes),
                                     ImVec2(-1, 60));
            ImGui::TextWrapped("Format: id,node_i,node_j; ...");
            ImGui::InputTextMultiline("Elements##in", g_buf_elems, sizeof(g_buf_elems),
                                     ImVec2(-1, 60));
            ImGui::TextWrapped("Format: node,fix_x,fix_y,fix_theta; ...");
            ImGui::InputTextMultiline("BCs##in", g_buf_bcs, sizeof(g_buf_bcs),
                                     ImVec2(-1, 50));
            ImGui::TextWrapped("Format: node,Px,Py,M; ...");
            ImGui::InputTextMultiline("Loads##in", g_buf_loads, sizeof(g_buf_loads),
                                     ImVec2(-1, 50));
            if (ImGui::Button("Apply Manual Input")) {
                parse_manual_input();
                g_has_result = false;
                g_status = "Manual input applied: " +
                           std::to_string(g_model.nodes.size()) + " nodes, " +
                           std::to_string(g_model.elements.size()) + " elements.";
            }
        }

        ImGui::Separator();

        // Solve button
        ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.2f, 0.6f, 0.2f, 1.0f));
        ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(0.3f, 0.8f, 0.3f, 1.0f));
        if (ImGui::Button("Solve", ImVec2(-1, 35))) {
            run_solver();
        }
        ImGui::PopStyleColor(2);

        ImGui::Separator();

        // Status
        ImGui::TextWrapped("Status: %s", g_status.c_str());

        ImGui::Separator();

        // Results
        if (g_has_result && g_result.ok &&
            ImGui::CollapsingHeader("Results", ImGuiTreeNodeFlags_DefaultOpen))
        {
            ImGui::BeginChild("ResultsScroll", ImVec2(0, 0), true);
            for (const auto& ef : g_result.element_forces) {
                ImGui::Text("--- Element %d ---", ef.elem_id);
                ImGui::Text("  i-end:  N=%8.3f  Q=%8.3f  M=%8.3f", ef.Ni, ef.Qi, ef.Mi);
                ImGui::Text("  j-end:  N=%8.3f  Q=%8.3f  M=%8.3f", ef.Nj, ef.Qj, ef.Mj);
                ImGui::Spacing();
            }

            if (ImGui::TreeNode("Displacements")) {
                for (size_t i = 0; i < g_model.nodes.size(); ++i) {
                    ImGui::Text("  Node %d:  u=%11.6f  v=%11.6f  theta=%11.6f",
                                g_model.nodes[i].id,
                                g_result.displacements[3*i],
                                g_result.displacements[3*i+1],
                                g_result.displacements[3*i+2]);
                }
                ImGui::TreePop();
            }
            ImGui::EndChild();
        }

        ImGui::End();

        // ---- Right Panel: Viewport ----
        ImGui::SetNextWindowPos(ImVec2(panel_w, 0));
        ImGui::SetNextWindowSize(ImVec2((float)display_w - panel_w, (float)display_h));
        ImGui::Begin("Viewport", nullptr,
                     ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove |
                     ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoTitleBar);

        ImGui::Text("Frame Model Visualization");
        ImGui::Separator();
        draw_frame_viewport();
        ImGui::End();

        // ---- Render ----
        ImGui::Render();
        glViewport(0, 0, display_w, display_h);
        glClearColor(0.1f, 0.1f, 0.12f, 1.0f);
        glClear(GL_COLOR_BUFFER_BIT);
        ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
        glfwSwapBuffers(window);
    }

    ImGui_ImplOpenGL3_Shutdown();
    ImGui_ImplGlfw_Shutdown();
    ImGui::DestroyContext();
    glfwDestroyWindow(window);
    glfwTerminate();
    return 0;
}
