#pragma once

#include <arpa/inet.h>
#include <ros2/flow/BaseObject.h>
#include <ros2/flow/DataCallback.h>
#include <ros2/flow/type/Mat.h>
#include <vector>
#include <ros2/flow/type/RigidTypes.h>
#include <ros2/flow/helper/Messaging.h>
#include <stdio.h>
#include <sys/socket.h>
#include <exception>
#include <stdexcept>
#include <GL/gl.h>
#include "ConnectToOptiTrack.h"

int NatNetVersion[4] = {0, 0, 0, 0};
int ServerVersion[4] = {2, 9, 0, 0};

namespace ros2::optitrack {

ConnectToOptiTrack::ConnectToOptiTrack()
    : d_scheduler(initData(&d_scheduler, "scheduler", "Scheduler"))
    , d_addr(initData(&d_addr, std::string("239.255.42.99"), "Multicast address", "Multicast address"))
    , d_port(initData(&d_port, 1511, "data port", "data port"))
    , d_trackedMarkers(initData(&d_trackedMarkers, "trackedMarkers", "Output: Tracked Markers sent via Motive"))
    , d_markersComposingRigid(initData(&d_markersComposingRigid, "markersComposingRigid", "Output: Point which compose the rigid bodys"))
    , d_trackedRigidMarkers(initData(&d_trackedRigidMarkers, "trackedRigidMarkers", "Output: Tracked Rigid body Markers sent via Motive"))
    , d_scale(initData(&d_scale, 1.0, "scale", "scale markers"))
    , d_drawRigid(initData(&d_drawRigid, true, "drawRigid", "If true, draws rigid objects"))
    , d_drawMarkers(initData(&d_drawMarkers, true, "drawMarkers", "If true draws each detected markers"))
    , d_drawScaleMarkers(initData(&d_drawScaleMarkers, 0.5, "drawScale", "draw markers color"))
    , d_drawColor(initData(&d_drawColor, Vector3(1, 0, 0), "drawColor", "draw markers color")) {
    thread     = NULL;
    run_thread = false;
}

ConnectToOptiTrack::~ConnectToOptiTrack() {
    //(*outfile).close();
    if (thread) {
        std::cout << "Waiting to destroy the thread";
        thread->interrupt();
        delete thread;
    }
}

void ConnectToOptiTrack::init() { getData(); }

void ConnectToOptiTrack::getData() {
    if (d_port.getValue() == 0) return;

    if (!run_thread) {
        if (thread != NULL) delete thread;
        ready_thread = 1;  // sleep
        thread       = new boost::thread(OptiTrack_thread(this, d_addr.getValue(), d_port.getValue()));
        while (ready_thread == 1)
            ;  // sleep
    }

    while ((run_thread) && (ready_thread == 1))
        ;  // sleep

    d_trackedMarkers.setValue(m_trackedMarkers);

    if (!m_trackedRigidMarkers.empty()) d_trackedRigidMarkers.setValue(m_trackedRigidMarkers);
    if (!m_otherMarkers.empty()) d_markersComposingRigid.setValue(m_otherMarkers);
}

void ConnectToOptiTrack::draw(const flow::gl::VisualParams *vparams) {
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

////
////Thread functions
void OptiTrack_thread::init(const char *addr, int port) {
    int retval;
    in_addr MultiCastAddress;

    MultiCastAddress.s_addr = inet_addr(addr);

    // Creation du socket m_DataSocket
    d_DataSocket = socket(AF_INET, SOCK_DGRAM, 0);
    if (d_DataSocket == INVALID_SOCKET) {
        std::cerr << "ERROR: socket unsuccessful" << std::endl;
        close(d_DataSocket);
        return;
    }

    // allow multiple clients on same machine to use address/port
    int value = 1;
    retval    = setsockopt(d_DataSocket, SOL_SOCKET, SO_REUSEADDR, (char *)&value, sizeof(value));
    if (retval == SOCKET_ERROR) {
        std::cerr << "ERROR: Socket Creation Failed" << std::endl;
        close(d_DataSocket);
        return;
    }

    memset(&m_MySocketAddr, 0, sizeof(m_MySocketAddr));
    m_MySocketAddr.sin_family      = AF_INET;
    m_MySocketAddr.sin_port        = htons(port);
    m_MySocketAddr.sin_addr.s_addr = htonl(INADDR_ANY);
    if (bind(d_DataSocket, (struct sockaddr *)&m_MySocketAddr, sizeof(struct sockaddr)) == SOCKET_ERROR) {
        std::cerr << "ERROR: Bind Failed" << std::endl;
        close(d_DataSocket);
        return;
    }

    // join multicast group
    struct ip_mreq Mreq;
    Mreq.imr_multiaddr        = MultiCastAddress;
    Mreq.imr_interface.s_addr = htonl(INADDR_ANY);
    retval                    = setsockopt(d_DataSocket, IPPROTO_IP, IP_ADD_MEMBERSHIP, (char *)&Mreq, sizeof(Mreq));
    if (retval == SOCKET_ERROR) {
        std::cerr << "ERROR: join multicast group Failed " << addr << std::endl;
        close(d_DataSocket);
        return;
    }

    struct timeval tv;
    tv.tv_sec  = 0;
    tv.tv_usec = 100000;
    if (int err = setsockopt(d_DataSocket, SOL_SOCKET, SO_RCVTIMEO, (char *)&tv, sizeof(tv))) {
        std::cerr << "ERROR: setsockopt unsuccessful " << err << std::endl;
        close(d_DataSocket);
        return;
    }

    simu->run_thread = true;
}

void OptiTrack_thread::threadReceiveFunction() {
    int status = recvfrom(d_DataSocket, m_threadData, OPTITRACK_MAXBUFLEN, 0, NULL, NULL);

    //    int status = recv(d_DataSocket, m_threadData, OPTITRACK_MAXBUFLEN, 0);
    if (status == SOCKET_ERROR) {
        std::cerr << "ERROR: recvfrom unsuccessful OptiTrack_thread  !" << std::endl;
        close(d_DataSocket);
        return;
    }
    else{
      std::cout << "threadReceiveFunction::status: Success "  << std::endl;
    }


    // wait that the copy is finiseh by the thread
    simu->ready_thread = 1;
    unpack(m_threadData);
    simu->ready_thread = 0;
}

void OptiTrack_thread::unpack(char *ptr) {
    simu->m_trackedMarkers.clear();
    simu->m_trackedRigidMarkers.clear();
    simu->m_otherMarkers.clear();

    // message ID
    int MessageID = 0;
    memcpy(&MessageID, ptr, 2);
    ptr += 2;

    // size
    int nBytes = 0;
    memcpy(&nBytes, ptr, 2);
    ptr += 2;

    if (MessageID != 7) {
        printf("Unrecognized Packet Type.\n");
        return;
    }

    // frame number
    int frameNumber = 0;
    memcpy(&frameNumber, ptr, 4);
    ptr += 4;

    // number of data sets (markersets, rigidbodies, etc)
    int nMarkerSets = 0;
    memcpy(&nMarkerSets, ptr, 4);

    ptr += 4;
    for (int i = 0; i < nMarkerSets; i++) {
        // Markerset name
        char szName[256];
        strcpy(szName, ptr);
        int nDataBytes = (int)strlen(szName) + 1;
        ptr += nDataBytes;
        simu->m_otherMarkers.push_back(flow::vector<Vector3>());
        // marker data
        int nMarkers = 0;
        memcpy(&nMarkers, ptr, 4);
        ptr += 4;
        if ((nMarkers < 999) && (nMarkers >= 0)) {
            for (int j = 0; j < nMarkers; j++) {
                float x = 0;
                memcpy(&x, ptr, 4);
                ptr += 4;
                float y = 0;
                memcpy(&y, ptr, 4);
                ptr += 4;
                float z = 0;
                memcpy(&z, ptr, 4);
                ptr += 4;
                simu->m_otherMarkers[i].push_back(Vector3(x, y, z) * simu->d_scale.getValue());
            }
        }
    }
    //pop back cause last set is a set containing all the markers from all rigid bodies
    simu->m_otherMarkers.pop_back();

    // unidentified markers
    int nOtherMarkers = 0;
    memcpy(&nOtherMarkers, ptr, 4);
    ptr += 4;
    if ((nOtherMarkers < 999) && (nOtherMarkers >= 0)) {
        for (int j = 0; j < nOtherMarkers; j++) {
            float x = 0.0f;
            memcpy(&x, ptr, 4);
            ptr += 4;
            float y = 0.0f;
            memcpy(&y, ptr, 4);
            ptr += 4;
            float z = 0.0f;
            memcpy(&z, ptr, 4);
            ptr += 4;
            simu->m_trackedMarkers.push_back(Vector3(x, y, z) * simu->d_scale.getValue());
        }
    }

    // rigid bodies
    int nRigidBodies = 0;
    memcpy(&nRigidBodies, ptr, 4);
    ptr += 4;
    if ((nRigidBodies < 999) || (nRigidBodies >= 0)) {
        for (int j = 0; j < nRigidBodies; j++) {
            // rigid body pos/ori
            int ID = 0;
            memcpy(&ID, ptr, 4);
            ptr += 4;
            float x = 0.0f;
            memcpy(&x, ptr, 4);
            ptr += 4;
            float y = 0.0f;
            memcpy(&y, ptr, 4);
            ptr += 4;
            float z = 0.0f;
            memcpy(&z, ptr, 4);
            ptr += 4;
            float qx = 0;
            memcpy(&qx, ptr, 4);
            ptr += 4;
            float qy = 0;
            memcpy(&qy, ptr, 4);
            ptr += 4;
            float qz = 0;
            memcpy(&qz, ptr, 4);
            ptr += 4;
            float qw = 0;
            memcpy(&qw, ptr, 4);
            ptr += 4;

            simu->m_trackedRigidMarkers.push_back(Rigid(Vector3(x, y, z) * simu->d_scale.getValue(), Quatd(qx, qy, qz, qw)));
        }
    }
}

}  // end namespace ros2::optitrack
