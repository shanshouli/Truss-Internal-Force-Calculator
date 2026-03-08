#pragma once
// JsonIO.h — Read/write FrameModel and AnalysisResult as JSON files.
// Uses nlohmann/json (fetched via CMake FetchContent).

#include "../core/Types.h"
#include <string>

namespace truss { namespace io {

/// Load a FrameModel from a JSON file.  Returns false and sets `error` on failure.
bool load_model(const std::string& path, FrameModel& model, std::string& error);

/// Parse a FrameModel from a JSON string.
bool parse_model(const std::string& json_str, FrameModel& model, std::string& error);

/// Write an AnalysisResult (and its input model) to a JSON file.
bool save_result(const std::string& path,
                 const FrameModel& model,
                 const AnalysisResult& result,
                 std::string& error);

/// Serialize an AnalysisResult to a JSON string.
std::string result_to_json(const FrameModel& model, const AnalysisResult& result);

}} // namespace truss::io
