#pragma once

#include "../../../CGLib/Math/Core/Vector3d.h"
#include "../../../CGLib/Math/Core/Box3d.h"
#include <cmath>
#include <span>
#include <string>
#include <utility>
#include <vector>

namespace Phantom::PC {

/// Read-only, non-owning input. The owner must outlive the view; mutations may invalidate it.
struct PointPositionsView {
    std::span<const Math::Vector3df> positions;
    size_t size() const { return positions.size(); }
    bool empty() const { return positions.empty(); }
    Math::Box3df getBoundingBox() const {
        auto bounds = Math::Box3df::createDegeneratedBox();
        for (const auto& p : positions) bounds.add(p);
        return bounds;
    }
};

/// Optional attributes are absent or have exactly one entry per position.
/// RGB values retain the caller's interpretation; this view performs no color conversion.
struct PointAttributesView {
    std::span<const Math::Vector3df> positions;
    std::span<const Math::Vector3df> colors;
    std::span<const Math::Vector3df> normals;
    std::span<const float> scalars;
    std::span<const float> radii;

    PointPositionsView positionsView() const { return { positions }; }
    size_t size() const { return positions.size(); }
    bool empty() const { return positions.empty(); }
    bool hasColors() const { return !colors.empty() && colors.size() == size(); }
    bool hasNormals() const { return !normals.empty() && normals.size() == size(); }
    bool hasScalars() const { return !scalars.empty() && scalars.size() == size(); }
    bool hasRadii() const { return !radii.empty() && radii.size() == size(); }

    /// Empty diagnostic means valid. Editing sets additionally require colors and radii.
    std::string validate(bool editingSet = false) const {
        const size_t n = size();
        const auto countError = [n](size_t count, const char* name, bool required) -> std::string {
            if (count != n && (required || count != 0))
                return std::string(name) + " count " + std::to_string(count) + " does not match point count " + std::to_string(n);
            return {};
        };
        for (const auto& error : { countError(colors.size(), "color", editingSet),
                                  countError(radii.size(), "radius", editingSet),
                                  countError(normals.size(), "normal", false),
                                  countError(scalars.size(), "scalar", false) })
            if (!error.empty()) return error;
        const auto finite = [](const Math::Vector3df& v) {
            return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
        };
        for (size_t i = 0; i < n; ++i) {
            const auto problem = [i](const char* message) { return "point " + std::to_string(i) + message; };
            if (!finite(positions[i])) return problem(" has a non-finite coordinate");
            if (!colors.empty() && !finite(colors[i])) return problem(" has a non-finite color");
            if (!radii.empty() && (!std::isfinite(radii[i]) || !(radii[i] > 0.f)))
                return problem(" has an invalid radius (must be finite and > 0)");
            if (!normals.empty() && !finite(normals[i])) return problem(" has a non-finite normal");
            if (!scalars.empty() && !std::isfinite(scalars[i])) return problem(" has a non-finite scalar");
        }
        return {};
    }
};

/// Owning SoA data. Public arrays remain available for legacy builders; validate at boundaries.
struct PointAttributes {
    std::vector<Math::Vector3df> positions;
    std::vector<Math::Vector3df> colors;
    std::vector<Math::Vector3df> normals;
    std::vector<float> scalars;
    std::vector<float> radii;

    PointAttributesView view() const & { return { positions, colors, normals, scalars, radii }; }
    PointAttributesView view() const && = delete;
    PointPositionsView positionsView() const & { return { positions }; }
    PointPositionsView positionsView() const && = delete;
    bool empty() const { return positions.empty(); }
    size_t size() const { return positions.size(); }
    bool hasColors() const { return view().hasColors(); }
    bool hasNormals() const { return view().hasNormals(); }
    bool hasScalars() const { return view().hasScalars(); }
    bool hasRadii() const { return view().hasRadii(); }
    Math::Box3df getBoundingBox() const { return positionsView().getBoundingBox(); }
    std::string validate() const { return view().validate(); }

    /// Validate the proposed state before touching any owned array. No attributes are dropped.
    bool trySetPositions(std::vector<Math::Vector3df> replacement, std::string* error = nullptr) {
        auto candidate = view();
        candidate.positions = replacement;
        auto problem = candidate.validate();
        if (error) *error = problem;
        if (!problem.empty()) return false;
        positions = std::move(replacement);
        return true;
    }
    bool tryAddPosition(const Math::Vector3df& position, std::string* error = nullptr) {
        // A position-only append cannot extend an existing parallel attribute.
        std::string problem;
        if (!colors.empty() || !normals.empty() || !scalars.empty() || !radii.empty())
            problem = "appending a position would mismatch attribute counts";
        else
            problem = PointAttributesView{ std::span<const Math::Vector3df>(&position, 1) }.validate();
        if (error) *error = problem;
        if (!problem.empty()) return false;
        positions.push_back(position);
        return true;
    }
};

/// Compatibility name, independent of file IO; retain its identity for existing C++ APIs.
struct PointCloudColoredData : PointAttributes {};

} // namespace Phantom::PC
