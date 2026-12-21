# Assist OptiTrack

Assist OptiTrack brings real-time rigid-body and marker tracking data into ASSIST. Tracking samples become typed graph data that can feed visualisation, robotics, registration or simulation components.

The module is useful for laboratory experiments that need to combine OptiTrack measurements with other scientific libraries while keeping acquisition and downstream processing decoupled. Example scenes are provided in `scenes/`.

An OptiTrack installation and compatible network configuration remain external system requirements. Assist Manager handles the ASSIST-side module selection for a published release.

## Migrating historical marker boxes

Keep acquisition in `ConnectToOptiTrack`. For each historical `MarkerBoxFilter`, connect `ConnectToOptiTrack.trackedMarkers` to a separate `OptiTrackMarkerBoxFilter.markers`, set `bbox_min` and `bbox_max` from the old six-coordinate box, and reconnect every consumer to `OptiTrackMarkerBoxFilter.positions`. Use one filter per independently named region (for example, robot and gel); do not put these bounds on the acquisition component. A disconnected OptiTrack system yields an empty marker list, not synthetic measurements.

Some historical scenes put `bboxRobot` and `bboxGel` directly on `ConnectToOptiTrack`. The historical SOFA class does not declare those fields, so they cannot be treated as a working filter. Inspect their actual downstream marker links before replacing them.

## License

This public ASSIST module is distributed under the MIT License.
