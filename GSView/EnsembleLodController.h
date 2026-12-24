#pragma once

// EnsembleLodController moved to CGLib/Graphics/EnsembleLodController.h
// (header-only, Phantom::Graphics) so PhysicsView's Flame PBVR can reuse it.
// This alias keeps
// GSView's and PointCloudTest's existing `Phantom::GSView::EnsembleLodController`
// spelling working unchanged.

#include "../../CGLib/Graphics/Core/EnsembleLodController.h"

namespace Phantom::GSView {
using EnsembleLodController = Phantom::Graphics::EnsembleLodController;
}
