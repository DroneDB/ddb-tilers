// SPDX-License-Identifier: MPL-2.0
// ddbtClipCopc: the points of a COPC inside (or outside) a set of boxes, as a plain LAZ file.
//
// optionsJson: {"keep": "inside" | "outside", "match": "any" | "all" (any), "boxes": [{"center": [x, y, z],
// "axes": [[x, y, z], [x, y, z], [x, y, z]]}, ...] (1 to 64 boxes, finite numbers, the edges full length),
// "maxBytes": n (optional: no limit), "threads": n (0: the shared pool)}. An unknown option is refused.
#include <algorithm>
#include <array>
#include <string>

#include "cog/tiler/json_lite.h"
#include "copc/build/copc_clip.h"
#include "api/api_common.h"
#include "ddbt/ddbt.h"

namespace {

namespace json = ddbt::cog::tiler::json;
using ddbt::copc::build::ClipBox;
using ddbt::copc::build::ClipMatch;
using ddbt::copc::build::ClipOptions;

using ddbt::api::Fail;
using ddbt::api::IsEmpty;

// Three numbers as the array `what` of a box.
bool ReadVector(const json::Value& v, std::array<double, 3>& out) {
    if (v.kind != json::Value::Kind::kArray || v.arr.size() != 3) return false;
    for (size_t i = 0; i < 3; ++i) {
        if (!v.arr[i].IsNumber()) return false;
        out[i] = v.arr[i].num;
    }
    return true;
}

std::string ParseBox(const json::Value& v, size_t index, ClipBox& box) {
    const std::string at = "boxes[" + std::to_string(index) + "]";
    if (!v.IsObject()) return "Invalid optionsJson: " + at + " must be an object";
    bool center = false, axes = false;
    for (const auto& [key, val] : v.obj) {
        if (key == "center") {
            if (!ReadVector(val, box.center)) return "Invalid optionsJson: " + at + ".center must be 3 numbers";
            center = true;
        } else if (key == "axes") {
            bool ok = val.kind == json::Value::Kind::kArray && val.arr.size() == 3;
            for (size_t i = 0; ok && i < 3; ++i) ok = ReadVector(val.arr[i], box.axes[i]);
            if (!ok) return "Invalid optionsJson: " + at + ".axes must be 3 arrays of 3 numbers";
            axes = true;
        } else {
            return "Invalid optionsJson: unknown option " + at + "." + key;
        }
    }
    if (!center) return "Invalid optionsJson: " + at + ".center is missing";
    if (!axes) return "Invalid optionsJson: " + at + ".axes is missing";
    return "";
}

// "" when the options are valid, else why not
std::string ParseOptions(const char* text, ClipOptions& o) {
    if (IsEmpty(text)) return "Invalid optionsJson: keep and boxes are required";
    const auto v = json::Parse(text);
    if (!v || !v->IsObject()) return "Invalid optionsJson: not a JSON object";
    bool keep = false, boxes = false;
    for (const auto& [key, val] : v->obj) {
        if (key == "keep") {
            if (val.kind != json::Value::Kind::kString || (val.str != "inside" && val.str != "outside"))
                return "Invalid optionsJson: keep must be \"inside\" or \"outside\"";
            o.keepInside = val.str == "inside";
            keep = true;
        } else if (key == "match") {
            if (val.kind != json::Value::Kind::kString || (val.str != "any" && val.str != "all"))
                return "Invalid optionsJson: match must be \"any\" or \"all\"";
            o.match = val.str == "any" ? ClipMatch::kAny : ClipMatch::kAll;
        } else if (key == "boxes") {
            if (val.kind != json::Value::Kind::kArray) return "Invalid optionsJson: boxes must be an array";
            for (size_t i = 0; i < val.arr.size(); ++i) {
                ClipBox box;
                if (const std::string err = ParseBox(val.arr[i], i, box); !err.empty()) return err;
                o.boxes.push_back(box);
            }
            boxes = true;
        } else if (key == "maxBytes") {
            if (!val.isUint) return "Invalid optionsJson: maxBytes must be a non-negative integer";
            o.maxBytes = val.u;
        } else if (key == "threads") {
            if (!val.isUint) return "Invalid optionsJson: threads must be a non-negative integer";
            o.threads = static_cast<size_t>(std::min<uint64_t>(val.u, 4096));
        } else {
            return "Invalid optionsJson: unknown option " + key;
        }
    }
    if (!keep) return "Invalid optionsJson: keep is required";
    if (!boxes) return "Invalid optionsJson: boxes is required";
    return "";
}

}  // namespace

extern "C" ddbtErr ddbtClipCopc(const char* inputPath, const char* outputPath, const char* optionsJson,
                                ddbtKeepGoingCallback progress, void* userData, char** outJson) {
    if (outJson == nullptr) return Fail(DDBT_ERR_INVALIDARGS, "Invalid outJson: NULL");
    *outJson = nullptr;
    return ddbt::api::GuardedCall([&]() -> ddbtErr {
        if (IsEmpty(inputPath)) return Fail(DDBT_ERR_INVALIDARGS, "Invalid inputPath: empty");
        if (IsEmpty(outputPath)) return Fail(DDBT_ERR_INVALIDARGS, "Invalid outputPath: empty");
        ClipOptions options;
        if (const std::string err = ParseOptions(optionsJson, options); !err.empty()) return Fail(DDBT_ERR_INVALIDARGS, err);
        ddbt::api::RequireLocal(inputPath);
        if (!ddbt::api::PathExists(inputPath)) return Fail(DDBT_ERR_NOTFOUND, std::string(inputPath) + " does not exist");
        if (progress != nullptr)
            options.keepGoing = [progress, userData](double fraction) { return progress(fraction, userData) == 0; };
        ddbt::copc::build::ClipResult result;
        const ddbt::Status s = ddbt::copc::build::ClipCopc(inputPath, outputPath, options, &result);
        if (!s.ok()) return Fail(ddbt::api::CodeOf(s), std::string(s.message()));
        json::Value o = json::Object();
        o.obj["points"] = json::Unsigned(result.points);
        o.obj["sourcePoints"] = json::Unsigned(result.sourcePoints);
        o.obj["bytes"] = json::Unsigned(result.bytes);
        return ddbt::api::CopyOut(json::Dump(o, 0), outJson);
    });
}
