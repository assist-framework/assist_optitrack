// Receive OptiTrack markers and expose their positions to the historical SOFA view.

@plugins:
    assist_sofa, assist_optitrack
@assist:
    Clock : RTScheduler

    Connect : ConnectToOptiTrack
        .signal ~ Clock.signal
        .trackedMarkers ~ SofaRoot0.tracked_markers

    SofaRoot0 : SofaRoot
        @xml [
            <?xml version="1.0" ?>
             	
             	<Node name="root" dt="0.01" gravity="0 0 -9.81">
             		 
             	
             		<MechanicalObject template="Vec3" name="Markers" /> 		
             	
             	</Node>
        ]
        ./Markers.position < tracked_markers
