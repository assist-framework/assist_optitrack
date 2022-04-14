#pragma once

#include <GL/gl.h>
#include <ros2/flow/gl/VisualModel.h>
#include <ros2/flow/type/RigidTypes.h>
#include <ros2/flow/DataCallback.h>
#include <ros2/sofaplugin/SofaSimulation.h>
#include <Eigen/Core>
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <ros2_optitrack/ConnectToOptiTrack.h>

namespace ros2::optitrack {

class OptitrackViewer : public flow::gl::VisualModel<ros2::sofaplugin::SofaSimulation> {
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

    OptitrackViewer();

    void draw(const flow::gl::VisualParams *vparams) {
        if (d_drawScaleMarkers.getValue() == 0.0) return;

        if (d_drawMarkers.getValue()) {
            for (unsigned i = 0; i < d_trackedMarkers.getValue().size(); i++) {
                glDisable(GL_LIGHTING);
                glColor3f(d_drawColor.getValue()[0], d_drawColor.getValue()[1], d_drawColor.getValue()[2]);
                vparams->drawTool()->drawSphere(d_trackedMarkers.getValue()[i], d_drawScaleMarkers.getValue());
                std::ostringstream convert;  // stream used for the conversion
                convert << i;                // insert the textual representation of 'Number' in the characters in the stream
                vparams->drawTool()->draw3DText(d_trackedMarkers.getValue()[i], d_drawScaleMarkers.getValue() * 5,
                                                Vec4f(d_drawColor.getValue()[0], d_drawColor.getValue()[1], d_drawColor.getValue()[2], 1), convert.str().c_str());
            }
        }

        if (d_drawRigid.getValue()) {
            for (unsigned i = 0; i < d_trackedRigidMarkers.getValue().size(); i++) {
                glDisable(GL_LIGHTING);
                glColor3f(d_drawColor.getValue()[0], d_drawColor.getValue()[1], d_drawColor.getValue()[2]);
                Vector3 C = d_trackedRigidMarkers.getValue()[i].getCenter();
                Quatd Q    = d_trackedRigidMarkers.getValue()[i].getOrientation();

                Vector3 pX = Q.rotate(Vector3(1, 0, 0));
                Vector3 pY = Q.rotate(Vector3(0, 1, 0));
                Vector3 pZ = Q.rotate(Vector3(0, 0, 1));

                vparams->drawTool()->drawArrow(C, C + pX * d_drawScaleMarkers.getValue() * 10, d_drawScaleMarkers.getValue(), Vec4f(1.0f, 0.0f, 0.0f, 1.0f));
                vparams->drawTool()->drawArrow(C, C + pY * d_drawScaleMarkers.getValue() * 10, d_drawScaleMarkers.getValue(), Vec4f(0.0f, 1.0f, 0.0f, 1.0f));
                vparams->drawTool()->drawArrow(C, C + pZ * d_drawScaleMarkers.getValue() * 10, d_drawScaleMarkers.getValue(), Vec4f(0.0f, 0.0f, 1.0f, 1.0f));
            }

            for (unsigned i = 0; i < d_markersComposingRigid.getValue().size(); i++) {
                for (unsigned j = 0; j < d_markersComposingRigid.getValue()[i].size(); j++) {
                    glDisable(GL_LIGHTING);
                    glColor3f(d_drawColor.getValue()[1], d_drawColor.getValue()[0], d_drawColor.getValue()[2]);
                    vparams->drawTool()->drawSphere(d_markersComposingRigid.getValue()[i][j], d_drawScaleMarkers.getValue());
                    std::ostringstream convert;  // stream used for the conversion
                    convert << (j);              // insert the textual representation of 'Number' in the characters in the stream
                    vparams->drawTool()->draw3DText(d_markersComposingRigid.getValue()[i][j], d_drawScaleMarkers.getValue() * 5,
                                                    Vec4f(d_drawColor.getValue()[1], d_drawColor.getValue()[0], d_drawColor.getValue()[2], 1), convert.str().c_str());
                }
            }
        }
    }


};

}
