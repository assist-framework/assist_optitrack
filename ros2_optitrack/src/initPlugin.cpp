#include <ros2/flow/helper/Scheduler.h>
#include <ros2/flow/helper/PluginRepository.h>

namespace ros2::optitrack {

static void initPlugin(void) __attribute__((constructor));
static void initPlugin(void) {
    ros2::flow::helper::PluginRepository::registerPlugin("libros2_optitrack");

}

}
