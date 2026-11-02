#include <assist/optitrack/ConnectToOptiTrack.inl>
#include <assist/optitrack/OptiTrackSceneStreamer.h>
#include <assist/core/ObjectFactory.h>

namespace assist::optitrack {

int OptiTrackSceneStreamerClass = core::ObjectFactory::RegisterObject()
    .add<OptiTrackSceneStreamer>("OptiTrackSceneStreamer");


int ConnectToOptiTrackClass = core::ObjectFactory::RegisterObject()
.add<ConnectToOptiTrack>("ConnectToOptiTrack");
}


