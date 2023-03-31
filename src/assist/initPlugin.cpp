#include <assist/core/helper/Scheduler.h>
#include <assist/core/helper/PluginRepository.h>

namespace assist::optitrack {

static void initPlugin(void) __attribute__((constructor));
static void initPlugin(void) {
}

}
