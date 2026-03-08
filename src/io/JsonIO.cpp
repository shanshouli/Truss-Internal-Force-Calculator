// JsonIO.cpp — JSON serialization / deserialization for FrameModel & AnalysisResult.
//
// Example JSON input:
// {
//   "section": { "E": 200000, "A": 0.01, "I": 0.0001 },
//   "nodes": [ { "id": 1, "x": 0, "y": 0 }, ... ],
//   "elements": [ { "id": 1, "node_i": 1, "node_j": 2 }, ... ],
//   "boundary_conditions": [ { "node_id": 1, "fix_x": true, "fix_y": true, "fix_theta": false }, ... ],
//   "nodal_loads": [ { "node_id": 2, "Px": 0, "Py": -10, "M": 0 }, ... ],
//   "member_loads": []
// }

#include "JsonIO.h"
#include <nlohmann/json.hpp>
#include <fstream>
#include <sstream>

using json = nlohmann::json;

namespace truss { namespace io {

// ---------------------------------------------------------------------------
// Deserialization helpers
// ---------------------------------------------------------------------------

static Section parse_section(const json& j)
{
    Section s;
    s.E = j.value("E", 1.0);
    s.A = j.value("A", 1.0);
    s.I = j.value("I", 1.0);
    return s;
}

static Node parse_node(const json& j)
{
    return { j.at("id").get<int>(),
             j.at("x").get<double>(),
             j.at("y").get<double>() };
}

static Element parse_element(const json& j)
{
    return { j.at("id").get<int>(),
             j.at("node_i").get<int>(),
             j.at("node_j").get<int>() };
}

static BoundaryCondition parse_bc(const json& j)
{
    BoundaryCondition bc;
    bc.node_id   = j.at("node_id").get<int>();
    bc.fix_x     = j.value("fix_x", false);
    bc.fix_y     = j.value("fix_y", false);
    bc.fix_theta = j.value("fix_theta", false);
    return bc;
}

static NodalLoad parse_nodal_load(const json& j)
{
    NodalLoad nl;
    nl.node_id = j.at("node_id").get<int>();
    nl.Px      = j.value("Px", 0.0);
    nl.Py      = j.value("Py", 0.0);
    nl.M       = j.value("M",  0.0);
    return nl;
}

static MemberLoad parse_member_load(const json& j)
{
    MemberLoad ml;
    ml.elem_id   = j.at("elem_id").get<int>();
    int type_val  = j.at("type").get<int>();
    ml.type       = (type_val == 2) ? MemberLoadType::Concentrated
                                    : MemberLoadType::Uniform;
    ml.intensity  = j.at("intensity").get<double>();
    ml.distance   = j.at("distance").get<double>();
    return ml;
}

// ---------------------------------------------------------------------------
// Serialization helpers
// ---------------------------------------------------------------------------

static json section_to_json(const Section& s)
{
    return { {"E", s.E}, {"A", s.A}, {"I", s.I} };
}

static json node_to_json(const Node& n)
{
    return { {"id", n.id}, {"x", n.x}, {"y", n.y} };
}

static json element_to_json(const Element& e)
{
    return { {"id", e.id}, {"node_i", e.node_i}, {"node_j", e.node_j} };
}

static json bc_to_json(const BoundaryCondition& bc)
{
    return { {"node_id", bc.node_id},
             {"fix_x", bc.fix_x}, {"fix_y", bc.fix_y},
             {"fix_theta", bc.fix_theta} };
}

static json nodal_load_to_json(const NodalLoad& nl)
{
    return { {"node_id", nl.node_id}, {"Px", nl.Px}, {"Py", nl.Py}, {"M", nl.M} };
}

static json elem_result_to_json(const ElementResult& r)
{
    return { {"elem_id", r.elem_id},
             {"Ni", r.Ni}, {"Qi", r.Qi}, {"Mi", r.Mi},
             {"Nj", r.Nj}, {"Qj", r.Qj}, {"Mj", r.Mj} };
}

// ---------------------------------------------------------------------------
// Public API
// ---------------------------------------------------------------------------

bool parse_model(const std::string& json_str, FrameModel& model, std::string& error)
{
    try {
        json j = json::parse(json_str);

        model.section = parse_section(j.at("section"));

        model.nodes.clear();
        for (const auto& jn : j.at("nodes"))
            model.nodes.push_back(parse_node(jn));

        model.elements.clear();
        for (const auto& je : j.at("elements"))
            model.elements.push_back(parse_element(je));

        model.bcs.clear();
        if (j.contains("boundary_conditions"))
            for (const auto& jb : j["boundary_conditions"])
                model.bcs.push_back(parse_bc(jb));

        model.nodal_loads.clear();
        if (j.contains("nodal_loads"))
            for (const auto& jl : j["nodal_loads"])
                model.nodal_loads.push_back(parse_nodal_load(jl));

        model.member_loads.clear();
        if (j.contains("member_loads"))
            for (const auto& jm : j["member_loads"])
                model.member_loads.push_back(parse_member_load(jm));

        return true;
    }
    catch (const std::exception& e) {
        error = std::string("JSON parse error: ") + e.what();
        return false;
    }
}

bool load_model(const std::string& path, FrameModel& model, std::string& error)
{
    std::ifstream ifs(path);
    if (!ifs.is_open()) {
        error = "Cannot open file: " + path;
        return false;
    }
    std::ostringstream ss;
    ss << ifs.rdbuf();
    return parse_model(ss.str(), model, error);
}

std::string result_to_json(const FrameModel& model, const AnalysisResult& result)
{
    json j;

    // Echo input model
    j["section"] = section_to_json(model.section);
    j["nodes"]   = json::array();
    for (const auto& n : model.nodes) j["nodes"].push_back(node_to_json(n));
    j["elements"] = json::array();
    for (const auto& e : model.elements) j["elements"].push_back(element_to_json(e));
    j["boundary_conditions"] = json::array();
    for (const auto& b : model.bcs) j["boundary_conditions"].push_back(bc_to_json(b));
    j["nodal_loads"] = json::array();
    for (const auto& l : model.nodal_loads) j["nodal_loads"].push_back(nodal_load_to_json(l));

    // Results
    j["result"]["ok"]    = result.ok;
    j["result"]["error"] = result.error;

    if (result.ok) {
        j["result"]["displacements"] = result.displacements;
        j["result"]["element_forces"] = json::array();
        for (const auto& ef : result.element_forces)
            j["result"]["element_forces"].push_back(elem_result_to_json(ef));
    }

    return j.dump(2);
}

bool save_result(const std::string& path,
                 const FrameModel& model,
                 const AnalysisResult& result,
                 std::string& error)
{
    std::ofstream ofs(path);
    if (!ofs.is_open()) {
        error = "Cannot write to file: " + path;
        return false;
    }
    ofs << result_to_json(model, result);
    return true;
}

}} // namespace truss::io
