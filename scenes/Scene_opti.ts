@plugins:
    assist_sofa, ConnectToOptiTrack
@assist:
    SofaRoot0 : SofaRoot
        @xml [
            <?xml version="1.0" ?>
             	
             	<Node name="root" dt="0.01" gravity="0 0 -9.81">
             		 
             	
             		<ConnectToOptiTrack  name="Connect" drawMarkers="0.01" drawTrackedMarkersColor="1 0 1 1" />
             		<MechanicalObject template="Vec3" name="Markers" position="@Connect.TrackedMarkers" /> 		
             	
             	</Node>
        ]
