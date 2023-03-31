#pragma once

#include <stdio.h>
#include <sys/socket.h>
#include <string>
#include <netdb.h>

#include <assist/core/model/TaskNode.h>
#include <assist/core/model/Base.h>
#include <assist/core/components/RTScheduler.h>
#include <assist/core/type/Mat.h>
#include <vector>
#include <assist/core/type/RigidTypes.h>
#include <atomic>
#include <boost/thread.hpp>
#include <boost/bind.hpp>
//#include <assist/core/gl/VisualParams.h>



//File writing
#include <iostream>
#include <fstream>

typedef int SOCKET;
#define SOCKET_ERROR                -1
#define max_Size    1000
#define OPTITRACK_MAXBUFLEN 1000
#define INVALID_SOCKET -1

namespace assist::optitrack {

//using namespace ros2;

class ConnectToOptiTrack : public core::TaskNode
{
public:
    typedef core::Rigid<3,double> Rigid3dTypes;
    typedef Rigid3dTypes::Coord Rigid;

    core::DataLinkInOut<core::DataRTScheduler> d_scheduler;

    core::Params<std::string> d_addr;
    core::Params<int> d_port;
    core::Params<double> d_scale;

    core::DataLinkOut<std::vector<Vector3>>               d_trackedMarkers;
    core::DataLinkOut<std::vector<std::vector<Vector3>>> d_markersComposingRigid;
    core::DataLinkOut<std::vector<Rigid>>                 d_trackedRigidMarkers;

    ConnectToOptiTrack();
    virtual ~ConnectToOptiTrack();

    void init();
    void getData();

    void acquire();
    void release();
    bool acquired();
    bool tryAcquire();

    virtual void execute() override
    {
        getData();
    }

public:
    std::vector<Vector3> m_trackedMarkers;
    std::vector<std::vector<Vector3> > m_otherMarkers;
    std::vector<Rigid>  m_trackedRigidMarkers;

    std::atomic<int> m_readyThread;
    boost::thread * m_thread;
    bool m_runThread;
};

class OptiTrack_thread{
public:
    SOCKET m_dataSocket;
    typedef core::Rigid<3,double> Rigid3dTypes;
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


} //end namespace assist::optitrack

