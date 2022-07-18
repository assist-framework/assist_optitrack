#include <ros2/flow/gl/VisualFactory.h>
#include <ros2_optitrack/Optitrack_viewer.h>

namespace ros2::optitrack {

    int visual_Optitrack = flow::gl::VisualFactory::RegisterClass()
    .add<ConnectToOptiTrack,OptitrackViewer>();

    void OptitrackViewer::draw(ConnectToOptiTrack *opti) {
        if (opti->d_drawScaleMarkers.getValue() == 0.0) return;

        if (d_drawMarkers.getValue()) {
            std::cout << "d_trackedMarkers.getValue.size:" <<  opti->d_trackedMarkers.getValue().size() << std::endl;

            for (unsigned i = 0; i < opti->d_trackedMarkers.getValue().size(); i++) {
                glDisable(GL_LIGHTING);
                glColor3f(opti->d_drawColor.getValue()[0], opti->d_drawColor.getValue()[1], opti->d_drawColor.getValue()[2]);
                ros2::flow::gl::DrawTool::drawTool()->drawSphere(opti->d_trackedMarkers.getValue()[i], opti->d_drawScaleMarkers.getValue());
                std::ostringstream convert;  // stream used for the conversion
                convert << i;                // insert the textual representation of 'Number' in the characters in the stream
                ros2::flow::gl::DrawTool::drawTool()->draw3DText(opti->d_trackedMarkers.getValue()[i],
                                                opti->d_drawScaleMarkers.getValue() * 5,
                                                Vec4f(opti->d_drawColor.getValue()[0],
                                                      opti->d_drawColor.getValue()[1],
                                                      opti->d_drawColor.getValue()[2], 1),
                                                convert.str().c_str());
            }
        }

        if (opti->d_drawRigid.getValue()) {
//            std::cout << "d_trackedRigidMarkers.getValue:" <<  opti->d_trackedRigidMarkers.getValue() << std::endl;
            for (unsigned i = 0; i < opti->d_trackedRigidMarkers.getValue().size(); i++) {
                glDisable(GL_LIGHTING);
                glColor3f(opti->d_drawColor.getValue()[0], opti->d_drawColor.getValue()[1], opti->d_drawColor.getValue()[2]);
                Vector3 C = opti->d_trackedRigidMarkers.getValue()[i].getCenter();
                Quatd Q    = opti->d_trackedRigidMarkers.getValue()[i].getOrientation();

                Vector3 pX = Q.rotate(Vector3(1, 0, 0));
                Vector3 pY = Q.rotate(Vector3(0, 1, 0));
                Vector3 pZ = Q.rotate(Vector3(0, 0, 1));

                ros2::flow::gl::DrawTool::drawTool()->drawArrow(C, C + pX * opti->d_drawScaleMarkers.getValue() * 10, opti->d_drawScaleMarkers.getValue(), Vec4f(1.0f, 0.0f, 0.0f, 1.0f));
                ros2::flow::gl::DrawTool::drawTool()->drawArrow(C, C + pY * opti->d_drawScaleMarkers.getValue() * 10, opti->d_drawScaleMarkers.getValue(), Vec4f(0.0f, 1.0f, 0.0f, 1.0f));
                ros2::flow::gl::DrawTool::drawTool()->drawArrow(C, C + pZ * opti->d_drawScaleMarkers.getValue() * 10, opti->d_drawScaleMarkers.getValue(), Vec4f(0.0f, 0.0f, 1.0f, 1.0f));
            }

//              std::cout << "d_markersComposingRigid.getValue:" <<  opti->d_markersComposingRigid.getValue() << std::endl;
            for (unsigned i = 0; i < opti->d_markersComposingRigid.getValue().size(); i++) {
                std::cout << "opti->d_markersComposingRigid.getValue()[i].size() :"
                          <<  opti->d_markersComposingRigid.getValue()[i].size() << std::endl;
                for (unsigned j = 0; j < opti->d_markersComposingRigid.getValue()[i].size(); j++) {
                    glDisable(GL_LIGHTING);
                    glColor3f(opti->d_drawColor.getValue()[1], opti->d_drawColor.getValue()[0], opti->d_drawColor.getValue()[2]);
//                    vparams->drawTool()->drawSphere(opti->d_markersComposingRigid.getValue()[i][j], opti->d_drawScaleMarkers.getValue());
                    std::ostringstream convert;  // stream used for the conversion
                    convert << (j);              // insert the textual representation of 'Number' in the characters in the stream
                    ros2::flow::gl::DrawTool::drawTool()->draw3DText(opti->d_markersComposingRigid.getValue()[i][j],
                                                    opti->d_drawScaleMarkers.getValue() * 5,
                                                    Vec4f(opti->d_drawColor.getValue()[1],
                                                          opti->d_drawColor.getValue()[0],
                                                          opti->d_drawColor.getValue()[2], 1),
                                                    convert.str().c_str());
                }
            }
        }
    }
}



