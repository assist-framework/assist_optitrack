#include <ros2/flow/gl/VisualFactory.h>
#include <ros2_optitrack/Optitrack_viewer.h>

namespace ros2::optitrack {

    int visual_Optitrack = flow::gl::VisualFactory::RegisterClass()
    .add<ConnectToOptiTrack,OptitrackViewer>();

    void OptitrackViewer::draw(ConnectToOptiTrack *opti, const flow::gl::VisualParams *vparams) {
        if (d_drawScaleMarkers.getValue() == 0.0) return;
        else std::cout << "d_drawScaleMarkers" << std::endl;

        if (d_drawMarkers.getValue()) {
            std::cout << "d_drawMarkers:" << std::endl;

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
            std::cout << "d_drawRigid:" << std::endl;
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
}



