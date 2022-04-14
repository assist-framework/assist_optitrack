#include <ros2/flow/gl/VisualModel.h>
#include <ros2/flow/gl/VisualFactory.h>
#include <ros2_optitrack/Optitrack_viewer.h>

namespace ros2::optitrack {

int visual_Optitrack = flow::gl::VisualFactory::RegisterClass()
.add<OptitrackViewer>();

}
