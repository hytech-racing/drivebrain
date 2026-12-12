#pragma once

#include <nlohmann/json.hpp>

namespace core {

/**
 * Builds a JSON schema that describes the given JSON value.
 *
 * Used to give a JSON topic an explicit schema when its first message arrives, so
 * Foxglove can list the message's fields for plotting.
 *
 * @param obj the value to describe
 * @return a JSON schema for the value
 */
inline nlohmann::json json_schema(const nlohmann::json &obj) {
    nlohmann::json schema;

    if (obj.is_object()) {
        schema["type"] = "object";
        schema["properties"] = nlohmann::json::object();
        for (auto &[key, value] : obj.items()) {
            schema["properties"][key] = json_schema(value);
        }
    } else if (obj.is_array()) {
        schema["type"] = "array";
        if (!obj.empty()) {
            schema["items"] = json_schema(obj[0]);
        }
    } else if (obj.is_boolean()) {
        schema["type"] = "boolean";
    } else if (obj.is_number_integer()) {
        schema["type"] = "integer";
    } else if (obj.is_number_float()) {
        schema["type"] = "number";
    } else if (obj.is_string()) {
        schema["type"] = "string";
    } else if (obj.is_null()) {
        schema["type"] = "null";
    }

    return schema;
}

} // namespace core
