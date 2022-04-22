#pragma once

#include <GL/gl.h>
#include <ros2/flow/gl/VisualModel.h>
#include <ros2/flow/type/RigidTypes.h>
#include <ros2/flow/DataCallback.h>
#include <ros2/flow/gl/VisualModel.h>
#include <GL/gl.h>
#include <Eigen/Core>
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <ros2_optitrack/ConnectToOptiTrack.h>

namespace ros2::optitrack {

class OptitrackViewer : public flow::gl::VisualModel<ConnectToOptiTrack> {
public:
    
    Data<bool> d_active;
    Data<flow::vector<Vector3>>               d_trackedMarkers;
    Data<flow::vector<flow::vector<Vector3>>> d_markersComposingRigid;
    Data<flow::vector<Rigid>>                 d_trackedRigidMarkers;

    Data<bool> d_drawRigid;
    Data<bool> d_drawMarkers;

    Data<double> d_scale;
    Data<double> d_drawScaleMarkers;
    Data<Vector3> d_drawColor;

    OptitrackViewer(ConnectToOptiTrack *opti) : flow::gl::VisualModel<ConnectToOptiTrack>(opti)
    , d_active(initData(&d_drawMarkers,true,"Active","Active"))
    , d_drawMarkers(initData(&d_drawMarkers,true,"Draw Markers","Draw Markers"))
    , d_drawRigid(initData(&d_drawMarkers,true,"Draw Rigids","Draw Rigids"))
    , d_drawScaleMarkers(initData(&d_drawScaleMarkers,1.0,"Scale Markers","Scale Markers"))
    , d_drawColor(initData(&d_drawColor,Vector3(255,255,255),"Draw Colors","Draw Colors"))
    {}

    void draw(ConnectToOptiTrack *opti, const flow::gl::VisualParams *vparams);

    virtual void computeBBox(ConnectToOptiTrack *, flow::gl::BoundingBox *) override {

       }


};

}
