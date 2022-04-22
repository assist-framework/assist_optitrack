#pragma once

#include <stdio.h>
#include <sys/socket.h>
#include <string>
#include <netdb.h>

#include <ros2/flow/BaseObject.h>
#include <ros2/flow/DataCallback.h>
#include <ros2/flow/type/Mat.h>
#include <vector>
#include <ros2/flow/type/RigidTypes.h>
#include <ros2/flow/helper/Messaging.h>
#include <atomic>
#include <boost/thread.hpp>
#include <boost/bind.hpp>
#include <ros2/flow/DataCallback.h>
#include <ros2/flow/gl/VisualParams.h>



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
//    SOFA_CLASS(ConnectToOptiTrack,flow::BaseObject);
//    typedef flow::Rigid::Coord VecCoord;
    Data<unsigned> d_scheduler;

    typedef flow::Rigid<3,double> Rigid3dTypes;
    typedef Rigid3dTypes::Coord Rigid;

    ConnectToOptiTrack();

    virtual ~ConnectToOptiTrack();

    DataCallback c_scheduler;
    Data<std::string> d_addr;
//    Data<std::string> server_addr;
//    Data<std::string> local_addr;
    Data<int> d_port;

    Data<flow::vector<Vector3>>               d_trackedMarkers;
    Data<flow::vector<flow::vector<Vector3>>> d_markersComposingRigid;
    Data<flow::vector<Rigid>>                 d_trackedRigidMarkers;

    Data<bool> d_drawRigid;

    Data<bool> d_drawMarkers;

    Data<double> d_scale;
    Data<double> d_drawScaleMarkers;
    Data<Vector3> d_drawColor;

    void init();

    void getData();

    std::atomic<int> ready_thread;

    boost::thread * thread;

    bool run_thread;

    flow::vector<Vector3> m_trackedMarkers;
    flow::vector<flow::vector<Vector3> > m_otherMarkers;
    flow::vector<Rigid>  m_trackedRigidMarkers;

};

class OptiTrack_thread{
public:
    SOCKET d_DataSocket;
    typedef flow::Rigid<3,double> Rigid3dTypes;
    typedef Rigid3dTypes::Coord Rigid;


    void init(const char * addr,int port);
    void threadReceiveFunction();
    void unpack(char* pData);

    struct sockaddr_in m_MySocketAddr;
    char m_threadData[OPTITRACK_MAXBUFLEN];

    OptiTrack_thread(ConnectToOptiTrack *Opti_Classe, const std::string & addr, int port)
        :d_DataSocket(INVALID_SOCKET)

    {
        this->simu = Opti_Classe;
        init(addr.c_str(),port);
//        std::cout << "OptiTrack_thread constructor" << std::endl;
        threadReceiveFunction();
        simu->ready_thread = 0;
    }

    void operator()(){
        while(simu->run_thread) {
            //Receive data from motive and unpack it
//            std::cout << "OptiTrack_thread operator" << std::endl;
            threadReceiveFunction() ;
        }
        simu->run_thread = 0;

        if (d_DataSocket != INVALID_SOCKET) close(d_DataSocket);
    }

    ConnectToOptiTrack *simu;
};


} //end namespace ros2::optitrack

