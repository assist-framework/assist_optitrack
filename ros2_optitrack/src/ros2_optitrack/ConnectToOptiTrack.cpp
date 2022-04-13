#include "ConnectToOptiTrack.inl"
#include <ros2/flow/ObjectFactory.h>

namespace ros2::optitrack {

int ConnectToOptiTrackClass = flow::RegisterObject("ConnectToOptiTrack")
.add<ConnectToOptiTrack>();
}


