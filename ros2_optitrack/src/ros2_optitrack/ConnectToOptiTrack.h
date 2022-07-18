#pragma once

#include <stdio.h>
#include <sys/socket.h>
#include <string>
#include <netdb.h>

#include <ros2/flow/BaseObject.h>
#include <ros2/flow/data/DataCallback.h>
#include <ros2/flow/type/Mat.h>
#include <vector>
#include <ros2/flow/type/RigidTypes.h>
#include <atomic>
#include <boost/thread.hpp>
#include <boost/bind.hpp>
//#include <ros2/flow/gl/VisualParams.h>



//File writing
#include <iostream>
#include <fstream>

typedef int SOCKET;
#define SOCKET_ERROR                -1
#define max_Size    1000
#define OPTITRACK_MAXBUFLEN 1000
#define INVALID_SOCKET -1

namespace ros2::optitrack {

//using namespace ros2;
using flow::Data;

class ConnectToOptiTrack : public flow::BaseObject
{
public:
    typedef flow::Rigid<3,double> Rigid3dTypes;
    typedef Rigid3dTypes::Coord Rigid;

    DataCallback c_scheduler;
    Data<unsigned> d_scheduler;

    Data<std::string> d_addr;
    Data<int> d_port;
    Data<double> d_scale;

    Data<flow::vector<Vector3>>               d_trackedMarkers;
    Data<flow::vector<flow::vector<Vector3>>> d_markersComposingRigid;
    Data<flow::vector<Rigid>>                 d_trackedRigidMarkers;

    Data<bool>    d_drawRigid;
    Data<bool>    d_drawMarkers;
    Data<double>  d_drawScaleMarkers;
    Data<Vector3> d_drawColor;

    ConnectToOptiTrack();
    virtual ~ConnectToOptiTrack();

    void init();
    void getData();

    void acquire();
    void release();
    bool acquired();
    bool tryAcquire();

public:
    flow::vector<Vector3> m_trackedMarkers;
    flow::vector<flow::vector<Vector3> > m_otherMarkers;
    flow::vector<Rigid>  m_trackedRigidMarkers;

    std::atomic<int> m_readyThread;
    boost::thread * m_thread;
    bool m_runThread;
};

class OptiTrack_thread{
public:
    SOCKET m_dataSocket;
    typedef flow::Rigid<3,double> Rigid3dTypes;
    typedef Rigid3dTypes::Coord Rigid;


    void init(const char * addr,int port);
    void threadReceiveFunction();
    void unpack(char* pData);

    struct sockaddr_in m_mySocketAddr;
    char m_threadData[OPTITRACK_MAXBUFLEN];

    OptiTrack_thread(ConnectToOptiTrack *Opti_Classe, const std::string & addr, int port)
        :m_dataSocket(INVALID_SOCKET)
    {
        this->simu = Opti_Classe;
        init(addr.c_str(),port);
        threadReceiveFunction();
        simu->release();
    }

    void operator()(){
        while(simu->m_runThread)
        {
            threadReceiveFunction() ;
        }

        if (m_dataSocket != INVALID_SOCKET) close(m_dataSocket);
    }

    ConnectToOptiTrack *simu;
};


} //end namespace ros2::optitrack

