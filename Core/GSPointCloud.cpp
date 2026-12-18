#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <array>
#include <unordered_map>
#include <vector>

#include "GSPointCloud.h"
#include "CGLib/File/Core/PlyStream.h"

using namespace Phantom::PointCloud;

namespace {

// Process-global data-generation counter. Every successful GSPointCloud load gets
// a fresh value so downstream GPU caches can detect a content change even when the
// splat count is unchanged.
static std::uint64_t nextGeneration()
{
    static std::atomic<std::uint64_t> counter{0};
    return counter.fetch_add(1, std::memory_order_relaxed) + 1;
}

using Phantom::File::PLYType;
using Phantom::File::PlyElement;
using Phantom::File::PlyHeader;
using Phantom::File::PlyRow;
using Phantom::File::readPlyRows;

static float lerpf(float a, float b, float t) { return a + (b - a) * t; }

static constexpr float kSqrt2 = 1.41421356237f;

static bool readCompressed(std::istream& file,
                           const PlyHeader& header,
                           std::vector<GSPoint>& out)
{
    const PlyElement* chunkElem  = nullptr;
    const PlyElement* vertexElem = nullptr;
    for (const auto& e : header.elements) {
        if      (e.name == "chunk")  chunkElem  = &e;
        else if (e.name == "vertex") vertexElem = &e;
    }
    if (!chunkElem || !vertexElem) return false;

    const size_t chunkStride  = chunkElem->fields.size();
    const size_t vertexCount  = vertexElem->count;

    std::unordered_map<std::string, size_t> chunkProp;
    for (size_t i = 0; i < chunkStride; ++i)
        chunkProp[chunkElem->fields[i].name] = i;

    if (vertexCount / 256 + (vertexCount % 256 != 0) > chunkElem->count) return false;

    constexpr std::array packedNames{"packed_position", "packed_rotation", "packed_scale", "packed_color"};
    std::array<size_t, packedNames.size()> packedIndices{};
    for (size_t i = 0; i < packedNames.size(); ++i) {
        const auto field = std::find_if(vertexElem->fields.begin(), vertexElem->fields.end(),
            [&](const auto& item) { return item.name == packedNames[i]; });
        if (field == vertexElem->fields.end() || field->countType || field->type != PLYType::UINT) return false;
        packedIndices[i] = static_cast<size_t>(field - vertexElem->fields.begin());
    }
    if (std::any_of(chunkElem->fields.begin(), chunkElem->fields.end(),
        [](const auto& field) { return field.countType.has_value(); })) return false;

    std::vector<float> chunkBuf;
    std::vector<std::array<uint32_t, packedNames.size()>> vertexBuf;

    for (const auto& element : header.elements) {
        if (&element == chunkElem) {
            if (!readPlyRows(file, header.encoding, element, [&](const PlyRow& row) {
                for (const auto value : row.scalars) chunkBuf.push_back(static_cast<float>(value));
                return true;
            })) return false;
        } else if (&element == vertexElem) {
            if (!readPlyRows(file, header.encoding, element, [&](const PlyRow& row) {
                auto& packed = vertexBuf.emplace_back();
                for (size_t i = 0; i < packed.size(); ++i)
                    packed[i] = static_cast<uint32_t>(row.scalars[packedIndices[i]]);
                return true;
            })) return false;
        } else if (!readPlyRows(file, header.encoding, element)) {
            return false;
        }
    }

    auto chunkGet = [&](size_t ci, const char* name) -> float {
        const auto it = chunkProp.find(name);
        if (it == chunkProp.end()) return 0.0f;
        return chunkBuf[ci * chunkStride + it->second];
    };

    out.reserve(vertexBuf.size());

    for (size_t i = 0; i < vertexCount; ++i) {
        const size_t   ci = i / 256;
        const uint32_t pp = vertexBuf[i][0];
        const uint32_t pr = vertexBuf[i][1];
        const uint32_t ps = vertexBuf[i][2];
        const uint32_t pc = vertexBuf[i][3];

        GSPoint g{};

        // position (11+10+11 bit)
        const float nz = static_cast<float>( pp        & 0x7FFu) / 2047.0f;
        const float ny = static_cast<float>((pp >> 11) & 0x3FFu) / 1023.0f;
        const float nx = static_cast<float>( pp >> 21           ) / 2047.0f;
        g.x = lerpf(chunkGet(ci, "min_x"), chunkGet(ci, "max_x"), nx);
        g.y = lerpf(chunkGet(ci, "min_y"), chunkGet(ci, "max_y"), ny);
        g.z = lerpf(chunkGet(ci, "min_z"), chunkGet(ci, "max_z"), nz);

        // rotation (2+10+10+10 bit, smallest-3 quaternion)
        const int idx = static_cast<int>(pr >> 30);
        float a = static_cast<float>((pr >> 20) & 0x3FFu) / 1023.0f;
        float b = static_cast<float>((pr >> 10) & 0x3FFu) / 1023.0f;
        float c = static_cast<float>( pr        & 0x3FFu) / 1023.0f;
        a = (a - 0.5f) * kSqrt2;
        b = (b - 0.5f) * kSqrt2;
        c = (c - 0.5f) * kSqrt2;
        const float m2 = 1.0f - a * a - b * b - c * c;
        const float m  = m2 > 0.0f ? std::sqrt(m2) : 0.0f;
        // (x,y,z,w) assignment → rot[0]=w, rot[1]=x, rot[2]=y, rot[3]=z
        switch (idx) {
        case 0: g.rot[0] = m; g.rot[1] = a; g.rot[2] = b; g.rot[3] = c; break; // (x,y,z,w)=(a,b,c,m)
        case 1: g.rot[0] = a; g.rot[1] = m; g.rot[2] = b; g.rot[3] = c; break; // (x,y,z,w)=(m,b,c,a)
        case 2: g.rot[0] = a; g.rot[1] = b; g.rot[2] = m; g.rot[3] = c; break; // (x,y,z,w)=(b,m,c,a)
        default:g.rot[0] = a; g.rot[1] = b; g.rot[2] = c; g.rot[3] = m; break; // (x,y,z,w)=(b,c,m,a)
        }

        // scale (11+10+11 bit, same layout as position)
        const float sz = static_cast<float>( ps        & 0x7FFu) / 2047.0f;
        const float sy = static_cast<float>((ps >> 11) & 0x3FFu) / 1023.0f;
        const float sx = static_cast<float>( ps >> 21           ) / 2047.0f;
        g.scale[0] = lerpf(chunkGet(ci, "min_scale_x"), chunkGet(ci, "max_scale_x"), sx);
        g.scale[1] = lerpf(chunkGet(ci, "min_scale_y"), chunkGet(ci, "max_scale_y"), sy);
        g.scale[2] = lerpf(chunkGet(ci, "min_scale_z"), chunkGet(ci, "max_scale_z"), sz);

        // color + opacity (8+8+8+8 bit: R/G/B/alpha in high-to-low byte order)
        const float r_n  = static_cast<float>( pc >> 24         ) / 255.0f;
        const float g_n  = static_cast<float>((pc >> 16) & 0xFFu) / 255.0f;
        const float b_n  = static_cast<float>((pc >>  8) & 0xFFu) / 255.0f;
        const float op_n = static_cast<float>( pc        & 0xFFu) / 255.0f;
        g.f_dc[0] = lerpf(chunkGet(ci, "min_r"), chunkGet(ci, "max_r"), r_n);
        g.f_dc[1] = lerpf(chunkGet(ci, "min_g"), chunkGet(ci, "max_g"), g_n);
        g.f_dc[2] = lerpf(chunkGet(ci, "min_b"), chunkGet(ci, "max_b"), b_n);
        // Compressed format stores sigmoid(opacity); invert to get raw logit
        if      (op_n <= 0.0f) g.opacity = -40.0f;
        else if (op_n >= 1.0f) g.opacity =  40.0f;
        else                   g.opacity = std::log(op_n / (1.0f - op_n));

        out.push_back(g);
    }

    return true;
}

// Highest fully-populated SH band given a count of f_rest_* properties (3 per
// coefficient). 9 -> deg 1, 24 -> deg 2, 45 -> deg 3; anything else -> 0.
static int shDegreeFromRestCount(size_t restProps)
{
    for (int d = 3; d >= 1; --d)
        if (restProps == static_cast<size_t>(3 * ((d + 1) * (d + 1) - 1))) return d;
    return 0;
}

static bool readStandard(std::istream& file,
                         const PlyHeader& header,
                         std::vector<GSPoint>& out,
                         int& outShDegree,
                         std::vector<float>& outShRest)
{
    const PlyElement* vertexElem = nullptr;
    for (const auto& e : header.elements) {
        if (e.name == "vertex") { vertexElem = &e; break; }
    }
    if (!vertexElem) return false;

    std::unordered_map<std::string, size_t> propIndex;
    for (size_t i = 0; i < vertexElem->fields.size(); ++i)
        if (!vertexElem->fields[i].countType) propIndex[vertexElem->fields[i].name] = i;

    // Collect f_rest_* properties in numeric order.
    std::vector<size_t> restIdx;
    for (int i = 0; ; ++i) {
        const auto it = propIndex.find("f_rest_" + std::to_string(i));
        if (it == propIndex.end()) break;
        restIdx.push_back(it->second);
    }
    outShDegree = shDegreeFromRestCount(restIdx.size());
    if (outShDegree == 0) restIdx.clear();
    const size_t restPerPoint = restIdx.size();

    static const char* const kRequired[] = {
        "x", "y", "z",
        "f_dc_0", "f_dc_1", "f_dc_2",
        "opacity",
        "scale_0", "scale_1", "scale_2",
        "rot_0", "rot_1", "rot_2", "rot_3"
    };
    for (const char* p : kRequired)
        if (!propIndex.count(p)) return false;

    for (const auto& element : header.elements) {
        if (&element == vertexElem) break;
        if (!readPlyRows(file, header.encoding, element)) return false;
    }

    return readPlyRows(file, header.encoding, *vertexElem, [&](const PlyRow& row) {
        const auto get = [&](const char* name) {
            const auto it = propIndex.find(name);
            return it != propIndex.end() ? static_cast<float>(row.scalars[it->second]) : 0.0f;
        };
        for (size_t k = 0; k < restPerPoint; ++k)
            outShRest.push_back(static_cast<float>(row.scalars[restIdx[k]]));

        GSPoint g{};
        g.x = get("x");
        g.y = get("y");
        g.z = get("z");
        if (propIndex.count("nx")) {
            g.nx = get("nx");
            g.ny = get("ny");
            g.nz = get("nz");
        }
        g.f_dc[0]  = get("f_dc_0");
        g.f_dc[1]  = get("f_dc_1");
        g.f_dc[2]  = get("f_dc_2");
        g.opacity  = get("opacity");
        g.scale[0] = get("scale_0");
        g.scale[1] = get("scale_1");
        g.scale[2] = get("scale_2");
        g.rot[0]   = get("rot_0");
        g.rot[1]   = get("rot_1");
        g.rot[2]   = get("rot_2");
        g.rot[3]   = get("rot_3");
        out.push_back(g);
        return true;
    });
}

// .splat (antimatter15-style flat binary) layout: 32 bytes per splat.
//   offset  0: float x, y, z        (position, world space)
//   offset 12: float sx, sy, sz     (already-exponentiated scale, not log)
//   offset 24: uint8 r, g, b, a     (r/g/b = sigmoid(f_dc*C0+0.5)*255, a = sigmoid(opacity)*255)
//   offset 28: uint8 rot[4]         (unit quaternion w,x,y,z, each byte = round(v*128+128))
static constexpr size_t kSplatRecordSize = 32;
static constexpr float  kShC0 = 0.28209479177387814f;

static bool readSplatFile(std::istream& file, std::vector<GSPoint>& out)
{
    file.seekg(0, std::ios::end);
    const auto fileSize = file.tellg();
    file.seekg(0, std::ios::beg);
    if (fileSize < 0 || static_cast<uint64_t>(fileSize) % kSplatRecordSize != 0)
        return false;

    const size_t count = static_cast<size_t>(fileSize) / kSplatRecordSize;
    out.reserve(count);

    for (size_t i = 0; i < count; ++i) {
        uint8_t record[kSplatRecordSize];
        file.read(reinterpret_cast<char*>(record), static_cast<std::streamsize>(kSplatRecordSize));
        if (!file) return false;

        float pos[3];
        float scale[3];
        std::memcpy(pos, record, sizeof(pos));
        std::memcpy(scale, record + 12, sizeof(scale));
        const uint8_t* color = record + 24;
        const uint8_t* rot   = record + 28;

        GSPoint g{};
        g.x = pos[0]; g.y = pos[1]; g.z = pos[2];

        for (int k = 0; k < 3; ++k)
            g.scale[k] = std::log(std::max(scale[k], 1e-6f));

        for (int k = 0; k < 3; ++k) {
            const float n = static_cast<float>(color[k]) / 255.0f;
            g.f_dc[k] = (n - 0.5f) / kShC0;
        }

        const float a = static_cast<float>(color[3]) / 255.0f;
        if      (a <= 0.0f) g.opacity = -40.0f;
        else if (a >= 1.0f) g.opacity =  40.0f;
        else                g.opacity = std::log(a / (1.0f - a));

        for (int k = 0; k < 4; ++k)
            g.rot[k] = (static_cast<float>(rot[k]) - 128.0f) / 128.0f;

        out.push_back(g);
    }

    return true;
}

} // namespace

bool GSPointCloud::readFromFile(const std::string& filename)
{
    return readFromPath(filename);
}

bool GSPointCloud::readFromPath(const std::filesystem::path& path)
{
    std::ifstream file(path, std::ios::binary);
    if (!file) return false;

    auto ext = path.extension().u8string();
    std::transform(ext.begin(), ext.end(), ext.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });

    std::vector<GSPoint> result;
    int shDeg = 0;
    std::vector<float> shRestData;
    if (ext == u8".splat") {
        if (!readSplatFile(file, result)) return false;
    } else {
        PlyHeader header;
        if (!Phantom::File::readPlyHeader(file, header)) return false;

        bool compressed = false;
        for (const auto& e : header.elements)
            if (e.name == "chunk") { compressed = true; break; }

        if (compressed) {
            if (!readCompressed(file, header, result)) return false;
        } else {
            if (!readStandard(file, header, result, shDeg, shRestData)) return false;
        }
    }

    this->points = std::move(result);
    this->shDegree = shDeg;
    this->shRest = std::move(shRestData);
    this->generation = nextGeneration();
    return true;
}
