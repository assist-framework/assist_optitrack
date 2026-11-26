#include <assist/core/helper/Scheduler.h>
#include <assist/core/helper/PluginRepository.h>

namespace assist::optitrack {

static const bool initPluginAtLoad = []() {
    return true;
}();

}
