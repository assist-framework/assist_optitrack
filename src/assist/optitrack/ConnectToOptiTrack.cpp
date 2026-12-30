#include <assist/optitrack/ConnectToOptiTrack.inl>
#include <assist/optitrack/OptiTrackMarkerBoxFilter.h>
#include <assist/core/ObjectFactory.h>

namespace assist::optitrack {



int ConnectToOptiTrackClass = core::ObjectFactory::RegisterObject()
.add<ConnectToOptiTrack>("ConnectToOptiTrack");

int OptiTrackMarkerBoxFilterClass = core::ObjectFactory::RegisterObject()
.add<OptiTrackMarkerBoxFilter>("Filter measured markers by a historical world-space bounding box");
}

