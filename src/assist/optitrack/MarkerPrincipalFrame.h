#pragma once

#include <assist/core/model/nodes/SimpleTaskNode.h>
#include <assist/core/model/links/DataLinks.h>
#include <assist/core/type/RigidTypes.h>
#include <assist/core/type/Vec.h>

#include <vector>

namespace assist::optitrack {

// Compute a rigid PCA frame from an unordered cloud of tracked markers.
// This is independent of SOFA and of any application-specific anatomy.
class MarkerPrincipalFrame final : public core::SimpleTaskNode,
                                   public core::TaskInput_OnModification,
                                   public core::TaskInput_OnTaskValidation {
public:
    using Rigid = core::Rigid<3, double>::Coord;

    core::DataLinkIn<std::vector<Vec3d>> d_points{_init("points", "Tracked marker positions")};
    core::DataOut<std::vector<Rigid>> d_frames{
        _init(std::vector<Rigid>{}, "frames", "The principal marker frame, or empty when degenerate")};

    MarkerPrincipalFrame();
    ~MarkerPrincipalFrame() override;

    void on_modification(core::TaskEvent_Modification*) override;
    void on_validation(core::TaskEvent_TaskValidation*) override;

private:
    void compute();
};

} // namespace assist::optitrack
