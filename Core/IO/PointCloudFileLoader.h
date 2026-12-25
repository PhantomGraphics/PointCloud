#pragma once
#include "../Data/PointAttributes.h"
#include <string>
#include <vector>

namespace Phantom { namespace PC {

// Load from file; dispatches by extension (.pcd, .ply, .txt).
// Returns false and sets errorMessage on failure.
bool loadPointCloud(const std::string& path, PointCloudColoredData& out, std::string& errorMessage);

// Save to file; dispatches by extension (.pcd, .ply, .txt).
// Returns false and sets errorMessage on failure.
bool savePointCloud(const std::string& path, const PointCloudColoredData& data, std::string& errorMessage);

}} // namespace Phantom::PC
