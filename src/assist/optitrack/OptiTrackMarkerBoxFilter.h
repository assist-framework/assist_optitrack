#pragma once
#include <assist/core/model/nodes/SimpleTaskNode.h>
#include <assist/core/model/links/DataLinks.h>
#include <assist/core/model/links/Params.h>
#include <assist/core/type/Vec.h>
#include <vector>
#include <cmath>

namespace assist::optitrack {

// Native replacement for the historical MarkerBoxFilter: preserve the
// measured coordinates and split tracked markers by a world-space AABB.
// No hardware access or synthetic marker generation occurs here.
class OptiTrackMarkerBoxFilter final : public core::SimpleTaskNode,
                                     public core::TaskInput_OnModification,
                                     public core::TaskInput_OnTaskValidation {
public:
    core::DataLinkIn<std::vector<Vec3d>> l_markers;
    core::Params<Vec3d> p_min;
    core::Params<Vec3d> p_max;
    core::DataOut<std::vector<Vec3d>> d_positions;

    OptiTrackMarkerBoxFilter()
        : l_markers(_init("markers", "Unfiltered measured OptiTrack marker positions"))
        , p_min(_init(Vec3d(-1.0, -1.0, -1.0), "bbox_min", "Inclusive minimum XYZ"))
        , p_max(_init(Vec3d(1.0, 1.0, 1.0), "bbox_max", "Inclusive maximum XYZ"))
        , d_positions(_init(std::vector<Vec3d>{}, "positions", "Markers inside the specified bounding box"))
    {
        addInputModification({&l_markers, &p_min, &p_max});
    }

    ~OptiTrackMarkerBoxFilter() override {
        auto &policy = get_modification_policy();
        policy.delInput(&l_markers);
        policy.delInput(&p_min);
        policy.delInput(&p_max);
    }

    void on_modification(core::TaskEvent_Modification*) override { update(); }
    void on_validation(core::TaskEvent_TaskValidation*) override { update(); }

    void update() {
        std::vector<Vec3d> selected;
        const Vec3d lo = p_min.getValue();
        const Vec3d hi = p_max.getValue();
        if (l_markers.isConnected()) {
            const auto &markers = l_markers.getValue();
            selected.reserve(markers.size());
            for (const auto &point : markers) {
                bool inside = true;
                for (unsigned axis = 0; axis < 3; ++axis) {
                    if (!std::isfinite(point[axis]) || !std::isfinite(lo[axis]) ||
                        !std::isfinite(hi[axis]) || point[axis] < lo[axis] ||
                        point[axis] > hi[axis]) { inside = false; break; }
                }
                if (inside) selected.push_back(point);
            }
        }
        d_positions.setValue(selected);
    }
};

} // namespace assist::optitrack
