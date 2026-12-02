/* 
Copyright 2021 The Johns Hopkins University Applied Physics Laboratory

Licensed under the Apache License, Version 2.0 (the "License");
you may not use this file except in compliance with the License.
You may obtain a copy of the License at

http://www.apache.org/licenses/LICENSE-2.0

Unless required by applicable law or agreed to in writing, software
distributed under the License is distributed on an "AS IS" BASIS,
WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
See the License for the specific language governing permissions and
limitations under the License. */


/*

client.cpp

A ROS2 natnet client. A large amount of this code was directly modified from the Natnet SampleClient included in the SDK distribution. 

*/
#include "natnet_client/client.h"

#include <cctype>
#include <string>
#include <vector>
#include <map>
using namespace std::chrono_literals;


// I hate this, but callbacks need to be function pointers, so this is my temp solution
// Global pointer to node
std::shared_ptr<NatNetRosClient> node;



// GLOBAL METHODS


// The code snippet below is licensed under CC0 1.0. see https://stackoverflow.com/questions/2342162/stdstring-formatting-like-sprintf
template<typename ... Args>
std::string string_format( const std::string& format, Args ... args )
{
    int size_s = std::snprintf( nullptr, 0, format.c_str(), args ... ) + 1; // Extra space for '\0'
    if( size_s <= 0 ){ throw std::runtime_error( "Error during formatting." ); }
    auto size = static_cast<size_t>( size_s );
    auto buf = std::make_unique<char[]>( size );
    std::snprintf( buf.get(), size, format.c_str(), args ... );
    return std::string( buf.get(), buf.get() + size - 1 ); // We don't want the '\0' inside
}
// Replaces spaces with underscores
std::string sanitize_spaces(std::string s)
{
    std::replace(s.begin(), s.end(), ' ', '_');
    return s;
}



// End licensed code

// Receives NatNet error/debug messages
void NATNET_CALLCONV MessageHandler(Verbosity msgType, const char* msg )
{
    rclcpp::Logger logger = node->get_logger();
    switch ( msgType )
    {
        case Verbosity_Debug:
            RCLCPP_DEBUG(logger, "%s", msg);
            break;
        case Verbosity_Info:
            RCLCPP_INFO(logger, "%s", msg);
            break;
        case Verbosity_Warning:
            RCLCPP_WARN(logger, "%s", msg);
            break;
        case Verbosity_Error:
            RCLCPP_ERROR(logger, "%s", msg);
            break;
        default:
            RCLCPP_ERROR(logger, "??? %s", msg);
            break;
    }

    
}
// Callback for discovering a server
void NATNET_CALLCONV ServerDiscoveredCallback( const sNatNetDiscoveredServer* pDiscoveredServer, void* )
{
    rclcpp::Logger logger = node->get_logger();
    std::stringstream debug_msg;
    if ( node->g_discoveredServers.size() < 9 ) {
        debug_msg << " " << string_format("Found [%s] at %s ",
        pDiscoveredServer->serverDescription.szHostApp,
        pDiscoveredServer->serverAddress );
    }
    if ( pDiscoveredServer->serverDescription.bConnectionInfoValid )
    {
        debug_msg << " " << string_format("(%s)", pDiscoveredServer->serverDescription.ConnectionMulticast ? "multicast" : "unicast" );
    }
    else
    {
        RCLCPP_WARN(logger, "Legacy server, could not autodetect settings. Auto-connect may not work reliably.)" );
    }
    RCLCPP_DEBUG(logger, "%s", debug_msg.str().c_str());
    node->g_discoveredServers.push_back( *pDiscoveredServer );
}
// Receives data from the server
// This function is called by NatNet when a frame of mocap data is available
void NATNET_CALLCONV DataHandler(sFrameOfMocapData* data, void* pUserData)
{
    
    rclcpp::Logger logger = node->get_logger();
    rclcpp::Clock clock = *node->get_clock();
    NatNetClient* pClient = (NatNetClient*) pUserData;

    // Software latency here is defined as the span of time between:
    //   a) The reception of a complete group of 2D frames from the camera system (CameraDataReceivedTimestamp)
    // and
    //   b) The time immediately prior to the NatNet frame being transmitted over the network (TransmitTimestamp)
    
    // This figure may appear slightly higher than the "software latency" reported in the Motive user interface,
    // because it additionally includes the time spent preparing to stream the data via NatNet.
    const uint64_t softwareLatencyHostTicks = data->TransmitTimestamp - data->CameraDataReceivedTimestamp;
    const double softwareLatencyMillisec = (softwareLatencyHostTicks * 1000) / static_cast<double>(node->g_serverDescription.HighResClockFrequency);

    // Transit latency is defined as the span of time between Motive transmitting the frame of data, and its reception by the client (now).
    // The SecondsSinceHostTimestamp method relies on NatNetClient's internal clock synchronization with the server using Cristian's algorithm.
    const double transitLatencyMillisec = pClient->SecondsSinceHostTimestamp( data->TransmitTimestamp ) * 1000.0;

    std::stringstream debug_msg;
    int i=0;

    debug_msg << " " << string_format("FrameID : %d\n", data->iFrame);
    debug_msg << " " << string_format("Timestamp : %3.2lf\n", data->fTimestamp);
    debug_msg << " " << string_format("Software latency : %.2lf milliseconds\n", softwareLatencyMillisec);

    // Only recent versions of the Motive software in combination with ethernet camera systems support system latency measurement.
    // If it's unavailable (for example, with USB camera systems, or during playback), this field will be zero.
    const bool bSystemLatencyAvailable = data->CameraMidExposureTimestamp != 0;

    if ( bSystemLatencyAvailable )
    {
        // System latency here is defined as the span of time between:
        //   a) The midpoint of the camera exposure window, and therefore the average age of the photons (CameraMidExposureTimestamp)
        // and
        //   b) The time immediately prior to the NatNet frame being transmitted over the network (TransmitTimestamp)
        const uint64_t systemLatencyHostTicks = data->TransmitTimestamp - data->CameraMidExposureTimestamp;
        const double systemLatencyMillisec = (systemLatencyHostTicks * 1000) / static_cast<double>(node->g_serverDescription.HighResClockFrequency);

        // Client latency is defined as the sum of system latency and the transit time taken to relay the data to the NatNet client.
        // This is the all-inclusive measurement (photons to client processing).
        const double clientLatencyMillisec = pClient->SecondsSinceHostTimestamp( data->CameraMidExposureTimestamp ) * 1000.0;

        debug_msg << " " << string_format("System latency : %.2lf milliseconds\n", systemLatencyMillisec );
        debug_msg << " " << string_format("Total client latency : %.2lf milliseconds (transit time +%.2lf ms)\n", clientLatencyMillisec, transitLatencyMillisec );
    }
    else
    {
        debug_msg << " " << string_format("Transit latency : %.2lf milliseconds\n", transitLatencyMillisec );
    }

    // FrameOfMocapData params
    bool bIsRecording = ((data->params & 0x01)!=0);
    bool bTrackedModelsChanged = ((data->params & 0x02)!=0);
    if(bIsRecording)
        RCLCPP_DEBUG(logger,"RECORDING");
    if(bTrackedModelsChanged)
        RCLCPP_DEBUG(logger,"Models Changed.");

    // timecode - for systems with an eSync and SMPTE timecode generator - decode to values
    int hour, minute, second, frame, subframe;
    NatNet_DecodeTimecode( data->Timecode, data->TimecodeSubframe, &hour, &minute, &second, &frame, &subframe );
    // decode to friendly string
    char szTimecode[128] = "";
    NatNet_TimecodeStringify( data->Timecode, data->TimecodeSubframe, szTimecode, 128 );
    debug_msg << " " << string_format("Timecode : %s\n", szTimecode);

    // Rigid Bodies
    debug_msg << " " << string_format("Rigid Bodies [Count=%d]\n", data->nRigidBodies);
    for(i=0; i < data->nRigidBodies; i++)
    {
        // params
        // 0x01 : bool, rigid body was successfully tracked in this frame
        bool bTrackingValid = data->RigidBodies[i].params & 0x01;
        u_int32_t ID = data->RigidBodies[i].ID;
        if (!bTrackingValid){
            continue;
        }
        if (node->markernames.find(ID) != node->markernames.end()){

        
            posemsg_t msg = node->data_[ID];
            sRigidBodyData dat = data->RigidBodies[i];
            
            msg.position.x = dat.x;
            msg.position.y = dat.y;
            msg.position.z = dat.z;
            msg.orientation.x = dat.qx;
            msg.orientation.y = dat.qy;
            msg.orientation.z = dat.qz;
            msg.orientation.w = dat.qw;
            if (node->parameter_use_timestamps_){
                sposemsg_t stamped_msg = node->sdata_[ID];
                stamped_msg.pose = msg;
                stamped_msg.header.frame_id = node->parameter_world_frame_id_;
                // uint32_t secs = (uint32_t) floor(data->fTimestamp);
                // stamped_msg.header.stamp.sec = secs;
                // stamped_msg.header.stamp.nanosec = secs - (uint32_t) floor(data->fTimestamp * 1000000000.0);
                stamped_msg.header.stamp = node->now();
                node->spublishers_[ID]->publish(stamped_msg);
            }
            else
            {
                node->publishers_[ID]->publish(msg);
            }
        }
        else
        {

            RCLCPP_WARN_THROTTLE(logger, clock, 1, "Rigidbody %d does not have a publisher: ", ID);
        }
    }

    // Skeletons
    debug_msg << " " << string_format("Skeletons [Count=%d]\n", data->nSkeletons);

    debug_msg << " " << string_format("Markers [Count=%d]\n", data->nLabeledMarkers);

    // force plates
    debug_msg << " " << string_format("Force Plate [Count=%d]\n", data->nForcePlates);

    // devices
    debug_msg << " " << string_format("Device [Count=%d]\n", data->nDevices);
    RCLCPP_DEBUG_THROTTLE(logger,clock, 0.1, "%s", debug_msg.str().c_str());
}

NatNetRosClient::NatNetRosClient() : Node("natnet_client")
    {

        this->declare_parameter<std::string>("server_address", "");
        this->declare_parameter<std::string>("local_address", "");
        this->declare_parameter<float>("discovery_timeout", 30.0f);
        this->declare_parameter<bool>("use_timestamps", true);
        this->declare_parameter<std::string>("world_frame_id", "world");
    }
int NatNetRosClient::DiscoverRigidBodies(){
    if (g_pClient == NULL){
        return 1;
    }
    sDataDescriptions* pDataDefs = NULL;
    parameter_world_frame_id_ = this->get_parameter("world_frame_id").as_string();
    int iResult = g_pClient->GetDataDescriptionList(&pDataDefs);
    if (iResult != ErrorCode_OK || pDataDefs == NULL)
    {
        RCLCPP_ERROR(this->get_logger()," Unable to retrieve Data Descriptions.");
        return 1;
    }
    else
    {
        RCLCPP_DEBUG(this->get_logger(),"Received %d Data Descriptions:", pDataDefs->nDataDescriptions );
        for(int i=0; i < pDataDefs->nDataDescriptions; i++)
        {
            if(pDataDefs->arrDataDescriptions[i].type == Descriptor_MarkerSet)
            {
                continue;
            }
            else if(pDataDefs->arrDataDescriptions[i].type == Descriptor_RigidBody)
            {

                

                // RigidBody
                sRigidBodyDescription* pRB = pDataDefs->arrDataDescriptions[i].Data.RigidBodyDescription;
                int32_t ID = pRB->ID;
                bool newRB = false;
                markernames[ID]= pRB->szName;
                // 防御(2026-09-05 移植调试新增): 刚体名若含 ROS 话题非法字符
                // (如 . - ( ) 等), create_publisher 会抛异常把整个节点打崩;
                // 这里校验生成的话题名, 非法的跳过并告警, 方便在 Motive 改名。
                auto topic_ok = [](const std::string& t) {
                    for (char c : t)
                        if (!(std::isalnum(static_cast<unsigned char>(c)) || c == '_' ||
                              c == '/' || c == '~' || c == '{' || c == '}'))
                            return false;
                    return true;
                };
                if (parameter_use_timestamps_)
                {
                    // Find existing publishers
                    std::map<uint32_t, sposepub_t>::iterator it = spublishers_.find(ID);
                    // If not found, add it
                    if ( spublishers_.end() == it ) {
                        std::string topicname = sanitize_spaces(string_format("%s/pose_stamped", pRB->szName));
                        if (!topic_ok(topicname)) {
                            RCLCPP_WARN(this->get_logger(),
                                        "Skipping rigid body: topic '%s' has invalid chars (ID %d). Rename it in Motive if needed.",
                                        topicname.c_str(), ID);
                            continue;
                        }
                        spublishers_[ID] = this->create_publisher<sposemsg_t>(topicname, 10);
                        newRB = true;
                    }
                }
                else
                {
                    // Find existing publishers
                    std::map<uint32_t, posepub_t>::iterator it = publishers_.find(ID);
                    // If not found, add it
                    if ( publishers_.end() == it ) {
                        std::string topicname = sanitize_spaces(string_format("%s/pose", pRB->szName));
                        if (!topic_ok(topicname)) {
                            RCLCPP_WARN(this->get_logger(),
                                        "Skipping rigid body: topic '%s' has invalid chars (ID %d). Rename it in Motive if needed.",
                                        topicname.c_str(), ID);
                            continue;
                        }
                        publishers_[ID] = this->create_publisher<posemsg_t>(topicname, 10);
                        newRB = true;
                    }
                }
                if(newRB){
                    // 移植调试: 升为 INFO, 便于核对 刚体ID <-> 话题名 映射
                    RCLCPP_INFO(this->get_logger(),"RigidBody ID : %d  Name : %s", pRB->ID, pRB->szName);
                    RCLCPP_DEBUG(this->get_logger(),"RigidBody Parent ID : %d", pRB->parentID);
                    RCLCPP_DEBUG(this->get_logger(),"Parent Offset : %3.2f,%3.2f,%3.2f", pRB->offsetx, pRB->offsety, pRB->offsetz);
                    if ( pRB->MarkerPositions != NULL && pRB->MarkerRequiredLabels != NULL )
                    {
                        for ( int markerIdx = 0; markerIdx < pRB->nMarkers; ++markerIdx )
                        {
                            const MarkerData& markerPosition = pRB->MarkerPositions[markerIdx];
                            const int markerRequiredLabel = pRB->MarkerRequiredLabels[markerIdx];

                            RCLCPP_DEBUG(this->get_logger(), "\tMarker #%d:", markerIdx );
                            RCLCPP_DEBUG(this->get_logger(), "\t\tPosition: %.2f, %.2f, %.2f", markerPosition[0], markerPosition[1], markerPosition[2] );

                            if ( markerRequiredLabel != 0 )
                            {
                                RCLCPP_DEBUG(this->get_logger(), "\t\tRequired active label: %d", markerRequiredLabel );
                            }
                        }
                    }
                }
                

                
            }
            else if(pDataDefs->arrDataDescriptions[i].type == Descriptor_Skeleton)
            {
                // Skeleton
                sSkeletonDescription* pSK = pDataDefs->arrDataDescriptions[i].Data.SkeletonDescription;
                RCLCPP_DEBUG(this->get_logger(),"Skeleton Name : %s", pSK->szName);
                RCLCPP_DEBUG(this->get_logger(),"Skeleton ID : %d", pSK->skeletonID);
                RCLCPP_DEBUG(this->get_logger(),"RigidBody (Bone) Count : %d", pSK->nRigidBodies);
                for(int j=0; j < pSK->nRigidBodies; j++)
                {
                    sRigidBodyDescription* pRB = &pSK->RigidBodies[j];
                    RCLCPP_DEBUG(this->get_logger(),"  RigidBody Name : %s", pRB->szName);
                    RCLCPP_DEBUG(this->get_logger(),"  RigidBody ID : %d", pRB->ID);
                    RCLCPP_DEBUG(this->get_logger(),"  RigidBody Parent ID : %d", pRB->parentID);
                    RCLCPP_DEBUG(this->get_logger(),"  Parent Offset : %3.2f,%3.2f,%3.2f", pRB->offsetx, pRB->offsety, pRB->offsetz);
                }
            }
            else if(pDataDefs->arrDataDescriptions[i].type == Descriptor_ForcePlate)
            {
                // Force Plate
                sForcePlateDescription* pFP = pDataDefs->arrDataDescriptions[i].Data.ForcePlateDescription;
                RCLCPP_DEBUG(this->get_logger(),"Force Plate ID : %d", pFP->ID);
                RCLCPP_DEBUG(this->get_logger(),"Force Plate Serial : %s", pFP->strSerialNo);
                RCLCPP_DEBUG(this->get_logger(),"Force Plate Width : %3.2f", pFP->fWidth);
                RCLCPP_DEBUG(this->get_logger(),"Force Plate Length : %3.2f", pFP->fLength);
                RCLCPP_DEBUG(this->get_logger(),"Force Plate Electrical Center Offset (%3.3f, %3.3f, %3.3f)", pFP->fOriginX,pFP->fOriginY, pFP->fOriginZ);
                for(int iCorner=0; iCorner<4; iCorner++)
                    RCLCPP_DEBUG(this->get_logger(),"Force Plate Corner %d : (%3.4f, %3.4f, %3.4f)", iCorner, pFP->fCorners[iCorner][0],pFP->fCorners[iCorner][1],pFP->fCorners[iCorner][2]);
                RCLCPP_DEBUG(this->get_logger(),"Force Plate Type : %d", pFP->iPlateType);
                RCLCPP_DEBUG(this->get_logger(),"Force Plate Data Type : %d", pFP->iChannelDataType);
                RCLCPP_DEBUG(this->get_logger(),"Force Plate Channel Count : %d", pFP->nChannels);
                for(int iChannel=0; iChannel<pFP->nChannels; iChannel++)
                    RCLCPP_DEBUG(this->get_logger(),"\tChannel %d : %s", iChannel, pFP->szChannelNames[iChannel]);
            }
            else if (pDataDefs->arrDataDescriptions[i].type == Descriptor_Device)
            {
                // Peripheral Device
                sDeviceDescription* pDevice = pDataDefs->arrDataDescriptions[i].Data.DeviceDescription;
                RCLCPP_DEBUG(this->get_logger(),"Device Name : %s", pDevice->strName);
                RCLCPP_DEBUG(this->get_logger(),"Device Serial : %s", pDevice->strSerialNo);
                RCLCPP_DEBUG(this->get_logger(),"Device ID : %d", pDevice->ID);
                RCLCPP_DEBUG(this->get_logger(),"Device Channel Count : %d", pDevice->nChannels);
                for (int iChannel = 0; iChannel < pDevice->nChannels; iChannel++)
                    RCLCPP_DEBUG(this->get_logger(),"\tChannel %d : %s", iChannel, pDevice->szChannelNames[iChannel]);
            }
            else if (pDataDefs->arrDataDescriptions[i].type == Descriptor_Camera)
            {
                // Camera
                // sCameraDescription* pCamera = pDataDefs->arrDataDescriptions[i].Data.CameraDescription;
            }
            else
            {
                RCLCPP_DEBUG(this->get_logger(),"Unknown data type.");
                // Unknown
            }
        }
        return 0;      
    }

}
void NatNetRosClient::Init(){
        // print version info
        unsigned char ver[4];
        NatNet_GetVersion( ver );
        RCLCPP_INFO(this->get_logger(), "NatNet ROS Client (NatNet ver. %d.%d.%d.%d)", ver[0], ver[1], ver[2], ver[3] );

        // Install logging callback using global node
        

        // create NatNet client
        g_pClient = new NatNetClient();

        

        // If no arguments were specified on the command line,
        // attempt to discover servers on the local network.
        std::string server_address = this->get_parameter("server_address").as_string();
        std::string local_address = this->get_parameter("local_address").as_string();
        parameter_use_timestamps_ = this->get_parameter("use_timestamps").as_bool();
        if ( server_address.empty() && local_address.empty())
        {
            // Do asynchronous server discovery.

            autoDiscoverServer();
            this->set_parameter( rclcpp::Parameter("server_address", g_connectParams.serverAddress));
            this->set_parameter( rclcpp::Parameter("local_address", g_connectParams.localAddress));
        }
        else
        {

            g_connectParams.serverAddress = server_address.c_str();
            g_connectParams.localAddress = local_address.c_str();
            
            
        }

        int iResult;

        // Connect to Motive
        iResult = ConnectClient();
        if (iResult != ErrorCode_OK)
        {
            RCLCPP_ERROR(this->get_logger(),"Error initializing client. See log for details. Exiting.");
            
        }
        else
        {
            RCLCPP_INFO(this->get_logger(),"Client initialized and ready.");
        }
        

        // Retrieve Data Descriptions from Motive
        RCLCPP_DEBUG(this->get_logger(),"Requesting Data Descriptions...");
        iResult = DiscoverRigidBodies();
        if (iResult != ErrorCode_OK)
        {
            RCLCPP_ERROR(this->get_logger(),"Failed to properly discover bodies. Is client initialized?");
        }
        std::stringstream markerlist;
        markerlist << "Markers:";
        std::map<uint32_t, std::string>::iterator itr;
        for (itr=markernames.begin(); itr!=markernames.end(); ++itr){
            markerlist << " " << itr->second;
        }
        RCLCPP_INFO(this->get_logger(), "Found %zu markers",markernames.size());
        RCLCPP_INFO(this->get_logger(), "%s", markerlist.str().c_str());
        // Start handling messages after everything is done
        NatNet_SetLogCallback(MessageHandler);
        // set the frame callback handler after initialization has been done.
        iResult = g_pClient->SetFrameReceivedCallback( DataHandler, g_pClient );	// this function will receive data from the server
        if (iResult != ErrorCode_OK)
        {
            RCLCPP_ERROR(this->get_logger(),"Failed to set callback");
        }
        // Ready to receive marker stream!
        RCLCPP_INFO(this->get_logger(),"Client is connected to server at %s and listening for data...",g_connectParams.serverAddress);
        timer_ = this->create_wall_timer(500ms, std::bind(&NatNetRosClient::DiscoverRigidBodies, this));
    }

NatNetRosClient::~NatNetRosClient()
{
    // Done - clean up.
    if (g_pClient)
    {
        g_pClient->Disconnect();
        delete g_pClient;
        g_pClient = NULL;
    }
}

NatNetDiscoveryHandle NatNetRosClient::autoDiscoverServer()
{
    NatNetDiscoveryHandle discovery;
    NatNet_CreateAsyncServerDiscovery( &discovery, ServerDiscoveredCallback );
    double parameter_timeout_ = this->get_parameter("discovery_timeout").as_double();
    rclcpp::Duration elapsed = rclcpp::Duration(0,0);
    rclcpp::Time start = this->get_clock()->now();
    rclcpp::Time end;
    RCLCPP_DEBUG(this->get_logger(), "Looking for servers...");
    while (rclcpp::ok())
    {
        
        end = this->get_clock()->now();
        elapsed = end - start;
        if ( elapsed.seconds() < parameter_timeout_)
        {
            // Use first server found
            const size_t serverIndex = 0;
            if ( serverIndex < g_discoveredServers.size() )
            {
                const sNatNetDiscoveredServer& discoveredServer = g_discoveredServers[serverIndex];

                if ( discoveredServer.serverDescription.bConnectionInfoValid )
                {
                    // Build the connection parameters.

                    RCLCPP_DEBUG(this->get_logger(),

                        g_discoveredMulticastGroupAddr, sizeof g_discoveredMulticastGroupAddr,
                        "%" PRIu8 ".%" PRIu8".%" PRIu8".%" PRIu8"",
                        discoveredServer.serverDescription.ConnectionMulticastAddress[0],
                        discoveredServer.serverDescription.ConnectionMulticastAddress[1],
                        discoveredServer.serverDescription.ConnectionMulticastAddress[2],
                        discoveredServer.serverDescription.ConnectionMulticastAddress[3]
                    );

                    g_connectParams.connectionType = discoveredServer.serverDescription.ConnectionMulticast ? ConnectionType_Multicast : ConnectionType_Unicast;
                    g_connectParams.serverCommandPort = discoveredServer.serverCommandPort;
                    g_connectParams.serverDataPort = discoveredServer.serverDescription.ConnectionDataPort;
                    g_connectParams.serverAddress = discoveredServer.serverAddress;
                    g_connectParams.localAddress = discoveredServer.localAddress;
                    g_connectParams.multicastAddress = g_discoveredMulticastGroupAddr;
                }
                else
                {
                    RCLCPP_WARN_ONCE(this->get_logger(),"Found legacy server");
                    // We're missing some info because it's a legacy server.
                    // Guess the defaults and make a best effort attempt to connect.
                    g_connectParams.connectionType = kDefaultConnectionType;
                    g_connectParams.serverCommandPort = discoveredServer.serverCommandPort;
                    g_connectParams.serverDataPort = 0;
                    g_connectParams.serverAddress = discoveredServer.serverAddress;
                    g_connectParams.localAddress = discoveredServer.localAddress;
                    g_connectParams.multicastAddress = NULL;
                }

                break;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
        else
        {   
            RCLCPP_ERROR(this->get_logger(), "Timed out while trying to discover server");
            break;
        }
        
    }
    NatNet_FreeAsyncServerDiscovery( discovery );
    return discovery;
    }

// Establish a NatNet Client connection
int NatNetRosClient::ConnectClient()
{
    // Release previous server
    g_pClient->Disconnect();
    std::stringstream debug_msg;
    // Init Client and connect to NatNet server
    int retCode = g_pClient->Connect( g_connectParams );
    if (retCode != ErrorCode_OK)
    {
        RCLCPP_ERROR(this->get_logger(),"Unable to connect to server.  Error code: %d. Exiting.", retCode);
        return ErrorCode_Internal;
    }
    else
    {
        // connection succeeded

        void* pResult;
        int nBytes = 0;
        ErrorCode ret = ErrorCode_OK;

        // print server info
        memset( &g_serverDescription, 0, sizeof( g_serverDescription ) );
        ret = g_pClient->GetServerDescription( &g_serverDescription );
        if ( ret != ErrorCode_OK || ! g_serverDescription.HostPresent )
        {
            RCLCPP_ERROR(this->get_logger(),"Unable to connect to server. Host not present. Exiting.");
            return 1;
        }
        
        debug_msg << " " << "Server application info:";
        debug_msg << " " << string_format("\n\t Application: %s (ver. %d.%d.%d.%d)", g_serverDescription.szHostApp, g_serverDescription.HostAppVersion[0],
            g_serverDescription.HostAppVersion[1], g_serverDescription.HostAppVersion[2], g_serverDescription.HostAppVersion[3]);
        debug_msg << " " << string_format("\n\t NatNet Version: %d.%d.%d.%d", g_serverDescription.NatNetVersion[0], g_serverDescription.NatNetVersion[1],
            g_serverDescription.NatNetVersion[2], g_serverDescription.NatNetVersion[3]);
        debug_msg << " " << string_format("\n\t Client IP:%s", g_connectParams.localAddress );
        debug_msg << " " << string_format("\n\t Server IP:%s", g_connectParams.serverAddress );
        debug_msg << " " << string_format("\n\t Server Name:%s", g_serverDescription.szHostComputerName);

        // get mocap frame rate
        ret = g_pClient->SendMessageAndWait("FrameRate", &pResult, &nBytes);
        if (ret == ErrorCode_OK)
        {
            float fRate = *((float*)pResult);
            debug_msg << " " << string_format("\n\t Mocap Framerate : %3.2f", fRate);
        }
        else
            RCLCPP_ERROR(this->get_logger(),"Error getting frame rate.");

        // get # of analog samples per mocap frame of data
        ret = g_pClient->SendMessageAndWait("AnalogSamplesPerMocapFrame", &pResult, &nBytes);
        if (ret == ErrorCode_OK)
        {
            g_analogSamplesPerMocapFrame = *((int*)pResult);
            debug_msg << " " << string_format("\n\t Analog Samples Per Mocap Frame : %d", g_analogSamplesPerMocapFrame);
        }
        else
            RCLCPP_WARN(this->get_logger(),"Error getting Analog frame rate.");
    }
    RCLCPP_INFO(this->get_logger(),"%s", debug_msg.str().c_str());
    return ErrorCode_OK;
}

void NatNetRosClient::resetClient()
    {
        int iSuccess;

        RCLCPP_DEBUG(this->get_logger(),"\n\nre-setting Client\n\n.");

        iSuccess = g_pClient->Disconnect();
        if(iSuccess != 0)
            RCLCPP_DEBUG(this->get_logger(),"error un-initting Client");

        iSuccess = g_pClient->Connect( g_connectParams );
        if(iSuccess != 0)
            RCLCPP_DEBUG(this->get_logger(),"error re-initting Client");
    }



int main( int argc, char** argv )
{   
    rclcpp::init(argc, argv);
    node = std::make_shared<NatNetRosClient>();
    node->Init();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}



