#pragma once

#include <assist/optitrack/OptiTrackSocket.h>
#include <string>

#include <assist/core/model/nodes/SimpleTaskNode.h>
#include <assist/core/model/Base.h>
#include <assist/core/type/Mat.h>
#include <vector>
#include <assist/core/type/RigidTypes.h>
#include <atomic>
#include <thread>

namespace assist::optitrack {

constexpr int OPTITRACK_MAXBUFLEN = 1000;

//using namespace ros2;

class ConnectToOptiTrack : public core::SimpleTaskNode
                         , public core::TaskInput_OnAnySignal {
public:
    typedef core::Rigid<3,double> Rigid3dTypes;
    typedef Rigid3dTypes::Coord Rigid;

    core::Params<std::string> d_addr;
    core::Params<int> d_port;

    core::DataLinkOut<std::vector<Vec3d>>                 d_trackedMarkers;
    core::DataLinkOut<std::vector<std::vector<Vec3d>>>    d_markersComposingRigid;
    core::DataLinkOut<std::vector<Rigid>>                 d_trackedRigidMarkers;
    core::Params<double> d_scale;

    ConnectToOptiTrack();

    ~ConnectToOptiTrack() override;

    void getData();

    void acquire();
    void release();
    bool acquired();
    bool tryAcquire();

    void on_any_signal() override {
        getData();
    }

public:
    std::vector<Vec3d> m_trackedMarkers;
    std::vector<std::vector<Vec3d> > m_otherMarkers;
    std::vector<Rigid>  m_trackedRigidMarkers;

    std::atomic<int> m_readyThread;
    std::thread * m_thread;
    std::atomic<bool> m_runThread{false};
};

class OptiTrack_thread{
public:
    socket_detail::Socket m_dataSocket;
    typedef core::Rigid<3,double> Rigid3dTypes;
    typedef Rigid3dTypes::Coord Rigid;


    void init(const char * addr,int port);
    void closeSocket();
    void threadReceiveFunction();
    void unpack(char* pData);

    struct sockaddr_in m_mySocketAddr;
    char m_threadData[OPTITRACK_MAXBUFLEN];

    OptiTrack_thread(ConnectToOptiTrack *Opti_Classe, const std::string & addr, int port)
        :m_dataSocket(socket_detail::invalid)
    {
        this->simu = Opti_Classe;
        init(addr.c_str(),port);
        if (m_dataSocket != socket_detail::invalid)
            threadReceiveFunction();
        simu->release();
    }

    void operator()(){
        while(simu->m_runThread)
        {
            threadReceiveFunction() ;
        }

        closeSocket();
    }

    ConnectToOptiTrack *simu;
};


} //end namespace assist::optitrack

