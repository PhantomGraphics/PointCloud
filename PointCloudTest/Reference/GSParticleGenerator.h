#pragma once

// -----------------------------------------------------------------------------
// CPU reference implementation of an opacity-proportional "3D Gaussian ->
// world-space particles" generation. This is NOT on the GSView render path --
// the production path is the GPU compute shader gps_pbvr3d.comp (Phase 4).
//
// It is kept as a deterministic, dependency-light reference so PointCloudTest can
// pin the particle-count formula and the covariance / Cholesky sampling maths.
// Self-contained: depends only on glm and GSPointCloud.
// -----------------------------------------------------------------------------

#include "../../Core/Gaussian/GSPointCloud.h"

#define GLM_FORCE_RADIANS
#define GLM_FORCE_DEPTH_ZERO_TO_ONE
#include <glm/glm.hpp>

#include <cstdint>
#include <random>
#include <vector>

namespace Phantom::GSView::reference {

struct CpuParticle {
	glm::vec3 pos{};
	glm::vec3 color{};   // baseColor * (opacity / particleCount), straight (not premultiplied by gaussian)
};

struct CpuParticleSet {
	std::vector<CpuParticle> particles;
	std::size_t count() const { return particles.size(); }
};

class GSParticleGenerator {
public:
	void setPixelDensityScale(float s) { pixelDensityScale_ = s; }
	void setDensityScale(float s) { densityScale_ = s; }
	void setMaxParticlesPerSplat(int n) { maxParticlesPerSplat_ = n; }
	void setSeed(std::uint32_t seed) { seed_ = seed; }

	// Deterministic: reseeds its RNG at the start of every call, so repeated calls
	// with the same inputs produce byte-identical output.
	CpuParticleSet generate(const Phantom::PointCloud::GSPointCloud& gs) const;

	// Per-splat particle count: clamp(round(densityScale * sigmoid(opacity) * maxPPS), 0, maxPPS).
	int particleCountForSplat(const Phantom::PointCloud::GSPoint& p) const;

private:
	glm::mat3 computeCovariance(const Phantom::PointCloud::GSPoint& p) const;
	glm::mat3 cholesky(const glm::mat3& A) const;

	float densityScale_ = 1.0f;
	float pixelDensityScale_ = 1.0f;
	int maxParticlesPerSplat_ = 8;
	std::uint32_t seed_ = 42u;
	mutable std::mt19937 rng_{ 42u };
};

} // namespace Phantom::GSView::reference
