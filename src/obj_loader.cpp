#include "pathtracer/io/obj_loader.hpp"

#include <charconv>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <limits>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

namespace pt {
namespace {

[[noreturn]] void fail(std::string_view source,
                       std::size_t line,
                       const std::string& message) {
    throw ObjLoadError{std::string{source} + ':' + std::to_string(line) + ": " + message};
}

[[nodiscard]] double parse_number(std::string_view text,
                                  std::string_view source,
                                  std::size_t line,
                                  std::string_view field) {
    double value{};
    const auto [end, error] = std::from_chars(text.data(), text.data() + text.size(), value);
    if (error != std::errc{} || end != text.data() + text.size() ||
        !std::isfinite(value)) {
        fail(source, line, "Invalid finite number for " + std::string{field} + ": " +
                               std::string{text});
    }
    return value;
}

[[nodiscard]] std::int64_t parse_signed_index(std::string_view text,
                                              std::string_view source,
                                              std::size_t line) {
    std::int64_t value{};
    const auto [end, error] = std::from_chars(text.data(), text.data() + text.size(), value);
    if (text.empty() || error != std::errc{} || end != text.data() + text.size()) {
        fail(source, line, "Malformed OBJ face index: " + std::string{text});
    }
    if (value == 0) {
        fail(source, line, "OBJ index 0 is invalid");
    }
    return value;
}

[[nodiscard]] std::size_t resolve_index(std::string_view text,
                                        std::size_t available_count,
                                        std::string_view source,
                                        std::size_t line,
                                        std::string_view field) {
    const std::int64_t raw = parse_signed_index(text, source, line);
    if (available_count > static_cast<std::size_t>(
                              std::numeric_limits<std::int64_t>::max())) {
        fail(source, line, "OBJ index space is too large");
    }
    const std::int64_t count = static_cast<std::int64_t>(available_count);
    const std::int64_t resolved = raw > 0 ? raw - 1 : count + raw;
    if (resolved < 0 || resolved >= count) {
        fail(source, line, std::string{field} + " index is out of range: " +
                               std::string{text});
    }
    return static_cast<std::size_t>(resolved);
}

[[nodiscard]] std::vector<std::string> remaining_tokens(std::istringstream& stream) {
    std::vector<std::string> tokens;
    for (std::string token; stream >> token;) {
        tokens.push_back(std::move(token));
    }
    return tokens;
}

[[nodiscard]] std::vector<std::string_view> split_face_token(std::string_view token) {
    std::vector<std::string_view> parts;
    std::size_t begin = 0U;
    for (;;) {
        const std::size_t slash = token.find('/', begin);
        if (slash == std::string_view::npos) {
            parts.push_back(token.substr(begin));
            return parts;
        }
        parts.push_back(token.substr(begin, slash - begin));
        begin = slash + 1U;
    }
}

[[nodiscard]] MeshVertexReference parse_face_vertex(
    std::string_view token,
    std::size_t position_count,
    std::size_t texture_count,
    std::size_t normal_count,
    std::string_view source,
    std::size_t line) {
    const std::vector<std::string_view> parts = split_face_token(token);
    if (parts.empty() || parts.size() > 3U || parts[0].empty()) {
        fail(source, line, "Malformed OBJ face vertex: " + std::string{token});
    }

    MeshVertexReference reference{};
    reference.position =
        resolve_index(parts[0], position_count, source, line, "Position");

    if (parts.size() >= 2U && !parts[1].empty()) {
        reference.texture_coordinate =
            resolve_index(parts[1], texture_count, source, line, "Texture coordinate");
    }
    if (parts.size() == 3U && !parts[2].empty()) {
        reference.normal = resolve_index(parts[2], normal_count, source, line, "Normal");
    }

    if ((parts.size() == 2U && parts[1].empty()) ||
        (parts.size() == 3U && parts[2].empty()) ||
        (parts.size() == 3U && parts[1].empty() && !reference.normal)) {
        fail(source, line, "Malformed OBJ face vertex: " + std::string{token});
    }
    return reference;
}

}  // namespace

std::shared_ptr<const TriangleMeshData> load_obj(std::istream& input,
                                                 std::string_view source_name) {
    std::vector<Point3> positions;
    std::vector<Vec3> texture_coordinates;
    std::vector<Vec3> normals;
    std::vector<MeshTriangleIndices> triangles;

    std::string line_text;
    std::size_t line_number = 0U;
    while (std::getline(input, line_text)) {
        ++line_number;
        if (const std::size_t comment = line_text.find('#');
            comment != std::string::npos) {
            line_text.erase(comment);
        }

        std::istringstream line{line_text};
        std::string statement;
        if (!(line >> statement)) {
            continue;
        }
        const std::vector<std::string> tokens = remaining_tokens(line);

        if (statement == "v") {
            if (tokens.size() != 3U) {
                fail(source_name, line_number, "Vertex statement requires exactly 3 values");
            }
            positions.emplace_back(parse_number(tokens[0], source_name, line_number, "x"),
                                   parse_number(tokens[1], source_name, line_number, "y"),
                                   parse_number(tokens[2], source_name, line_number, "z"));
        } else if (statement == "vt") {
            if (tokens.empty() || tokens.size() > 3U) {
                fail(source_name, line_number,
                     "Texture coordinate requires between 1 and 3 values");
            }
            const double u = parse_number(tokens[0], source_name, line_number, "u");
            const double v = tokens.size() >= 2U
                                 ? parse_number(tokens[1], source_name, line_number, "v")
                                 : 0.0;
            const double w = tokens.size() == 3U
                                 ? parse_number(tokens[2], source_name, line_number, "w")
                                 : 0.0;
            texture_coordinates.emplace_back(u, v, w);
        } else if (statement == "vn") {
            if (tokens.size() != 3U) {
                fail(source_name, line_number, "Normal statement requires exactly 3 values");
            }
            const Vec3 normal{parse_number(tokens[0], source_name, line_number, "nx"),
                              parse_number(tokens[1], source_name, line_number, "ny"),
                              parse_number(tokens[2], source_name, line_number, "nz")};
            if (normal.near_zero()) {
                fail(source_name, line_number, "OBJ normal must not be zero");
            }
            normals.push_back(normal.normalized());
        } else if (statement == "f") {
            if (tokens.size() < 3U) {
                fail(source_name, line_number, "Face requires at least 3 vertices");
            }
            std::vector<MeshVertexReference> polygon;
            polygon.reserve(tokens.size());
            for (const std::string& token : tokens) {
                polygon.push_back(parse_face_vertex(token, positions.size(),
                                                    texture_coordinates.size(), normals.size(),
                                                    source_name, line_number));
            }
            for (std::size_t index = 1U; index + 1U < polygon.size(); ++index) {
                triangles.push_back({{polygon[0], polygon[index], polygon[index + 1U]}});
            }
        } else if (statement == "o" || statement == "g" || statement == "s" ||
                   statement == "l" || statement == "p") {
            continue;
        } else if (statement == "mtllib" || statement == "usemtl") {
            fail(source_name, line_number,
                 "OBJ material libraries are outside the supported subset");
        } else {
            fail(source_name, line_number, "Unsupported OBJ statement: " + statement);
        }
    }

    if (!input.eof() && input.fail()) {
        throw ObjLoadError{std::string{source_name} + ": failed while reading OBJ data"};
    }

    try {
        return std::make_shared<TriangleMeshData>(std::move(positions),
                                                  std::move(texture_coordinates),
                                                  std::move(normals),
                                                  std::move(triangles));
    } catch (const std::invalid_argument& error) {
        throw ObjLoadError{std::string{source_name} + ": " + error.what()};
    }
}

std::shared_ptr<const TriangleMeshData> load_obj_file(const std::filesystem::path& path) {
    std::ifstream input{path};
    if (!input) {
        throw ObjLoadError{"Unable to open OBJ file: " + path.string()};
    }
    return load_obj(input, path.string());
}

}  // namespace pt
