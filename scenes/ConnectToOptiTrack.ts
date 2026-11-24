// Receive OptiTrack marker and rigid-body measurements on the current ASSIST scheduler.

@plugins:
    assist_sofa, assist_optitrack
@assist:
    Clock : RTScheduler

    Optitrack : ConnectToOptiTrack
        .signal ~ Clock.signal

    SofaRoot0 : SofaRoot
        @xml [
            <?xml version="1.0"?>
            <Node 	name="Root" gravity="0 0 0" time="0" animate="0"   >
                <VisualStyle displayFlags="hideVisualModels showBehaviorModels showMappings showForceFields" />
            
                
            
            </Node>
        ]
