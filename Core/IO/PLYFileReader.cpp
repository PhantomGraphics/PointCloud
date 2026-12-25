#include "PLYFileReader.h"
#include "CGLib/File/Core/PlyStream.h"

#include <algorithm>
#include <cctype>
#include <fstream>

namespace Phantom::PC {
namespace {
using namespace Phantom::File;

constexpr size_t missing = static_cast<size_t>(-1);

size_t findField(const PlyElement& element, std::string_view name, std::string_view alias = {})
{
    for (size_t i = 0; i < element.fields.size(); ++i) {
        const auto& field = element.fields[i];
        if (field.countType) continue;
        std::string lower = field.name;
        std::transform(lower.begin(), lower.end(), lower.begin(),
            [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
        if (lower == name || (!alias.empty() && lower == alias)) return i;
    }
    return missing;
}

float colorScale(PLYType type)
{
    switch (type) {
    case PLYType::CHAR: case PLYType::UCHAR: return 1.f / 255.f;
    case PLYType::SHORT: case PLYType::USHORT: return 1.f / 65535.f;
    default: return 1.f;
    }
}
}

bool PLYFileReader::read(const std::filesystem::path& filename)
{
    file.clear();
    lastError_.clear();
    std::ifstream stream(filename, std::ios::binary);
    if (!stream) {
        lastError_ = "Failed to open file: " + filename.string();
        return false;
    }

    PlyHeader header;
    if (!readPlyHeader(stream, header)) {
        lastError_ = "Failed to parse PLY header.";
        return false;
    }

    const auto vertex = std::find_if(header.elements.begin(), header.elements.end(),
        [](const PlyElement& element) { return element.name == "vertex"; });
    if (vertex == header.elements.end()) {
        lastError_ = "Vertex element with x/y/z properties was not found.";
        return false;
    }

    const auto x = findField(*vertex, "x"), y = findField(*vertex, "y"), z = findField(*vertex, "z");
    if (x == missing || y == missing || z == missing) {
        lastError_ = "Vertex element with x/y/z properties was not found.";
        return false;
    }

    const auto r = findField(*vertex, "red", "r"), g = findField(*vertex, "green", "g"), b = findField(*vertex, "blue", "b");
    const auto nx = findField(*vertex, "nx"), ny = findField(*vertex, "ny"), nz = findField(*vertex, "nz");
    const auto radius = findField(*vertex, "radius");
    const bool wantColor = r != missing && g != missing && b != missing;
    const bool wantNormal = nx != missing && ny != missing && nz != missing;
    const float rScale = wantColor ? colorScale(vertex->fields[r].type) : 1.f;
    const float gScale = wantColor ? colorScale(vertex->fields[g].type) : 1.f;
    const float bScale = wantColor ? colorScale(vertex->fields[b].type) : 1.f;

    for (auto preceding = header.elements.begin(); preceding != vertex; ++preceding) {
        if (!readPlyRows(stream, header.encoding, *preceding)) {
            lastError_ = "Invalid PLY data before the vertex element.";
            return false;
        }
    }

    PLYFile next;
    if (!readPlyRows(stream, header.encoding, *vertex, [&](const PlyRow& row) {
        const auto get = [&](size_t i) { return static_cast<float>(row.scalars[i]); };
        next.getPoints().emplace_back(get(x), get(y), get(z));
        if (wantColor) next.getColors().emplace_back(get(r) * rScale, get(g) * gScale, get(b) * bScale);
        if (wantNormal) next.getNormals().emplace_back(get(nx), get(ny), get(nz));
        if (radius != missing) next.getRadii().push_back(get(radius));
        return true;
    })) {
        lastError_ = "Invalid or truncated PLY vertex data.";
        return false;
    }
    file = std::move(next);
    return true;
}
}
