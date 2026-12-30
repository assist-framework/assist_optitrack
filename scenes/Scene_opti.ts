// Receive OptiTrack markers and expose their positions to the historical SOFA view.

@plugins:
    assist_sofa, assist_optitrack
@assist:
    Clock : RTScheduler

    ConnectMarkerPositions : std::vector<assist::core::Vec<3,double>,std::allocator<assist::core::Vec<3,double>>>

    Connect : ConnectToOptiTrack
        .signal ~ Clock.signal
        .trackedMarkers ~ ConnectMarkerPositions.value

    SofaRoot0 : SofaRoot
        @xml [
            <?xml version="1.0" ?>
             	
             	<Node name="root" dt="0.01" gravity="0 0 -9.81">
             		 
             	
             		<MechanicalObject template="Vec3" name="Markers" /> 		
             	
             	</Node>
        ]
        ./Markers.position < tracked_markers
        .tracked_markers ~ ConnectMarkerPositions.value
