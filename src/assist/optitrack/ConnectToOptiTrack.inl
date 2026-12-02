#pragma once

#include <assist/optitrack/ConnectToOptiTrack.h>
#include <assist/core/model/tasks/LocalTask.h>
#include <stdio.h>
#include <string.h>
#include <errno.h>

int NatNetVersion[4] = {2, 9, 0, 0};
int ServerVersion[4] = {2, 9, 0, 0};

namespace assist::optitrack {

ConnectToOptiTrack::ConnectToOptiTrack()
: core::TaskInput_OnAnySignal("signal", "signal executing the task")
, d_addr(_init(std::string("239.255.42.99"), "multicastAddress", "MulticastAddress"))
, d_port(_init(1511, "dataPort", "DataPort"))
, d_trackedMarkers(_init("trackedMarkers", "Output: Tracked Markers sent via Motive"))
, d_markersComposingRigid(_init("markersComposingRigid", "Output: Point which compose the rigid bodys"))
, d_trackedRigidMarkers(_init("trackedRigidMarkers", "Output: Tracked Rigid body Markers sent via Motive"))
, d_scale(_init(1.0, "scale", "scale markers"))
{
    m_thread = NULL;
    m_runThread = false;
}

ConnectToOptiTrack::~ConnectToOptiTrack() {
    //(*outfile).close();
    if (m_thread) {
        std::cout << "Waiting to destroy them_thread";
        m_runThread = false;
        m_thread->join();
        delete m_thread;
    }
}

void ConnectToOptiTrack::getData() {
    if (d_port.getValue() == 0) return;

    if (!m_runThread)
    {
        if (m_thread != NULL)
        {
                m_thread->join();
                delete m_thread;
        }

        acquire();  // sleep
        m_thread = new std::thread(OptiTrack_thread(this, d_addr.getValue(), d_port.getValue()));
    }

    while(acquired())
        ;  // sleep

    if(d_trackedMarkers.isConnected())
        d_trackedMarkers.setValue(m_trackedMarkers);
    if (d_trackedRigidMarkers.isConnected())
        d_trackedRigidMarkers.setValue(m_trackedRigidMarkers);
    if (d_markersComposingRigid.isConnected())
        d_markersComposingRigid.setValue(m_otherMarkers);
}

void ConnectToOptiTrack::acquire()
{
    m_readyThread.store(1,std::memory_order_release);
}

bool ConnectToOptiTrack::tryAcquire()
{
    if(acquired())
        return false;
    else
        acquire();
    return true;
}


void ConnectToOptiTrack::release()
{
    m_readyThread.store(0,std::memory_order_release);
}

bool ConnectToOptiTrack::acquired()
{
    return m_readyThread.load(std::memory_order_acquire)==1;
}


////
////Thread functions
void OptiTrack_thread::init(const char *addr, int port) {
    int retval;
    if (!socket_detail::initialize()) {
        std::cerr << "ERROR: socket initialization failed" << std::endl;
        return;
    }
    in_addr MultiCastAddress{};
    if (inet_pton(AF_INET, addr, &MultiCastAddress) != 1) {
        std::cerr << "ERROR: invalid OptiTrack IPv4 address: " << addr << std::endl;
        return;
    }

    // Creation du socket m_DataSocket
    m_dataSocket = socket(AF_INET, SOCK_DGRAM, 0);
    if (m_dataSocket == socket_detail::invalid) {
        std::cerr << "ERROR: socket unsuccessful" << std::endl;
        return;
    }

    // allow multiple clients on same machine to use address/port
    int value = 1;
    retval    = setsockopt(m_dataSocket, SOL_SOCKET, SO_REUSEADDR, (char *)&value, sizeof(value));
    if (retval < 0) {
        std::cerr << "ERROR: Socket Creation Failed" << std::endl;
        closeSocket();
        return;
    }

    memset(&m_mySocketAddr, 0, sizeof(m_mySocketAddr));
    m_mySocketAddr.sin_family      = AF_INET;
    m_mySocketAddr.sin_port        = htons(static_cast<unsigned short>(port));
    m_mySocketAddr.sin_addr.s_addr = htonl(INADDR_ANY);
    if (bind(m_dataSocket, (struct sockaddr *)&m_mySocketAddr, sizeof(struct sockaddr)) < 0) {
        std::cerr << "ERROR: Bind Failed" << std::endl;
        closeSocket();
        return;
    }

    // join multicast group
    struct ip_mreq Mreq;
    Mreq.imr_multiaddr        = MultiCastAddress;
    Mreq.imr_interface.s_addr = htonl(INADDR_ANY);
    retval                    = setsockopt(m_dataSocket, IPPROTO_IP, IP_ADD_MEMBERSHIP, (char *)&Mreq, sizeof(Mreq));
    if (retval < 0) {
        std::cerr << "ERROR: join multicast group Failed " << addr << std::endl;
        closeSocket();
        return;
    }

//    std::cout << "Mreq:" << Mreq.imr_interface.s_addr << std::endl;

#ifdef _WIN32
    const DWORD timeout = 100;
#else
    const timeval timeout{0, 100000};
#endif
    if (int err = setsockopt(m_dataSocket, SOL_SOCKET, SO_RCVTIMEO, reinterpret_cast<const char*>(&timeout), sizeof(timeout))) {
        std::cerr << "ERROR: setsockopt unsuccessful " << err << std::endl;
        closeSocket();
        return;
    }

    simu->m_runThread = true;
}

void OptiTrack_thread::closeSocket() {
    if (m_dataSocket == socket_detail::invalid)
        return;
    socket_detail::closeSocket(m_dataSocket);
    m_dataSocket = socket_detail::invalid;
}

void OptiTrack_thread::threadReceiveFunction() {
    int status = recvfrom(m_dataSocket, m_threadData, OPTITRACK_MAXBUFLEN, 0, NULL, NULL);

    //    int status = recv(m_dataSocket, m_threadData, OPTITRACK_MAXBUFLEN, 0);
    if (status < 0) {
#ifdef _WIN32
        const int socketError = WSAGetLastError();
        // A receive timeout means that Motive has not sent a frame yet. Keep
        // the multicast socket alive and retry on the next receive.
        if (socketError == WSAETIMEDOUT || socketError == WSAEWOULDBLOCK)
            return;
        std::cerr << "Winsock error: " << socketError << std::endl;
#else
        if (errno == EAGAIN || errno == EWOULDBLOCK || errno == ETIMEDOUT)
            return;
        std::cout << "error: " << strerror(errno) << std::endl;
#endif
        std::cerr << "ERROR(OptiTrack_thread): recvfrom unsuccessful !" << std::endl;
        closeSocket();
        simu->m_runThread = false;
        return;
    }   

    // wait that the copy is finiseh by the thread
    simu->acquire();
    unpack(m_threadData);
    simu->release();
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
        simu->m_otherMarkers.push_back(std::vector<Vec3d>());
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
                simu->m_otherMarkers[i].push_back(Vec3d(x, y, z) * simu->d_scale.getValue());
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
            simu->m_trackedMarkers.push_back(Vec3d(x, y, z) * simu->d_scale.getValue());
        }
    }

    // rigid bodies
    int nRigidBodies = 0;
    memcpy(&nRigidBodies, ptr, 4);
    ptr += 4;
    if ((nRigidBodies < 999) && (nRigidBodies >= 0)) {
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

            int nMarkers = 0;
            memcpy(&nMarkers, ptr, 4);
            ptr += 4;

            //I'm not sure why i need to do the skips you see in the lines under. But if i don't it doesn't work
            //Feel free to remove them if you have a better comprehension about what's sent by optitrack
            //(or using a different motive version which doesn't send the same data)
            //It was apparently not needed in previous versions so it could break later
            ptr += (nMarkers*4*4);   //skipping markers positions and what looks like marker ids
            ptr += ((nMarkers+1)*4); //skipping mean errors?
            ptr += 2;                //skipping params flag ?

            simu->m_trackedRigidMarkers.push_back(Rigid(Vec3d(x, y, z) * simu->d_scale.getValue(), Quatd(qx, qy, qz, qw)));
        }
//            for (int i=0; i<simu->m_trackedRigidMarkers.size();i++){

//                std::cout << simu->m_trackedRigidMarkers[i] << std::endl;
//                double x = simu->m_trackedRigidMarkers[i][0];
//                std::cout << "x: " << x << std::endl;
//            }
    }
}

}  // end namespace assist::optitrack
