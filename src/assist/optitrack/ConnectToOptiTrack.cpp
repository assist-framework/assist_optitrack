#include <assist/optitrack/ConnectToOptiTrack.inl>
#include <assist/core/ObjectFactory.h>

namespace assist::optitrack {

int ConnectToOptiTrackClass = core::RegisterObject("ConnectToOptiTrack")
.add_task<ConnectToOptiTrack>();
}


