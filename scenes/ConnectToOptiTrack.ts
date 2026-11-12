@plugins:
    assist_sofa, OptiTrackPlugin
@assist:
    SofaRoot0 : SofaRoot
        @xml [
            <?xml version="1.0"?>
            <Node 	name="Root" gravity="0 0 0" time="0" animate="0"   >
                <VisualStyle displayFlags="hideVisualModels showBehaviorModels showMappings showForceFields" />
            
                
            
                <ConnectToOptiTrack name="optitrack" drawScale="0.001" />
            
            </Node>
        ]
