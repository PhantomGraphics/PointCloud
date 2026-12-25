#include "DensityBasedFilter.h"

#include "../Estimation/DensityEstimator.h"

#include "../../../CGLib/Math/Core/Statistics.h"

#include <limits>

using namespace Phantom::Math;
using namespace Phantom::PC;

void DensityBasedFilter::execute(const double searchRadius)
{
	inlierIndices.clear();
	outlierIndices.clear();

	DensityEstimator estimator;
	for (const auto& point : pointCloud) {
		estimator.add(point);
	}
	estimator.estimate(searchRadius);
	const auto densities = estimator.getDensities();

	Statistics<double> stat(densities);
	double average = 0.0;
	double sd = 0.0;
	if (!stat.tryGetAverage(average) || !stat.tryGetStandardDeviation(sd)) {
		// Empty or non-finite densities: no statistics, so nothing can be classified
		// as an inlier (same outcome as the former NaN comparison).
		for (size_t i = 0; i < pointCloud.size(); ++i) {
			outlierIndices.push_back(static_cast<int>(i));
		}
		return;
	}
	const auto threshold = (sd > 0.0) ? 2.0 * sd : std::numeric_limits<double>::max();

	// See SORFilter::execute for why classification goes through a mask (char, not
	// vector<bool>) instead of push_back'ing directly from the parallel loop.
	const int n = static_cast<int>(pointCloud.size());
	std::vector<char> isInlier(static_cast<size_t>(n));
#pragma omp parallel for
	for (int i = 0; i < n; ++i) {
		const auto d = densities[i];
		isInlier[static_cast<size_t>(i)] = (::fabs(d - average) <= threshold) ? 1 : 0;
	}

	for (int i = 0; i < n; ++i) {
		if (isInlier[static_cast<size_t>(i)]) {
			inlierIndices.push_back(i);
		}
		else {
			outlierIndices.push_back(i);
		}
	}
}
