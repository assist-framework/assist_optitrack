#include <assist/optitrack/ConnectToOptiTrack.inl>
#include <assist/core/ObjectFactory.h>

namespace assist::optitrack {

int ConnectToOptiTrackClass = core::RegisterObject()
.add_task<ConnectToOptiTrack>("ConnectToOptiTrack");
}


