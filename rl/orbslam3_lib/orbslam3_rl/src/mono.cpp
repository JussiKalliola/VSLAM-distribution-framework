// Here, define mono class where ROS2 nodes are created
// The ndefine start/stop/reset functions
//    start : start the nodes
//    stop : stop the nodes
//    reset : reset the environment
//
// Take the code fomr orbslam3/orbslam3_ros2/src/monocular/mono.cpp and convert it into a class

#include<orbslam3_rl/mono.h>
//#include "../slam/Distributor.hpp"


//void signalHandler(int signum) {
//    if (signum == SIGINT) {
//      slam_node->publishEndMsg();
//      //keepRunning = false;
//      rclcpp::shutdown(); // Ensure proper shutdown of ROS nodes
//    }
//}



namespace orbslam3 {
  Mono::Mono(const std::string vocabulary_path,
             const std::string config_path,
             const std::string result_file_path,
             const std::string result_file_name, 
             const std::string systemId,
             const std::string camera_topic_name, 
             const bool visualization, 
             const bool sub_to_slam, 
             const bool bMain_system,
             const bool omnetpp_enabled)
  {
//    std::string strSystemId = systemId;
//    std::transform(strSystemId.begin(), strSystemId.end(), strSystemId.begin(), ::toupper);
//
//    string strResultFileName = result_file_name;
//    string strCameraTopic = camera_topic_name;
//
//    const bool mbVisualization = visualization;
//    const bool mbSubscribe_to_slam = sub_to_slam;
//    main_system = bMain_system;
//    const bool mbOmnetppEnabled = omnetpp_enabled;
//
//
//    const bool mbOnlyTrack = false;
//    if(main_system)
//      mbOnlyTrack=false;
//
//    
//    
//
//    string strSaveToPath = result_file_path; 
//    strSaveToPath += "monocular/";
//
//
//    std::string strDatasetName="EuRoC";
//
//    if (strSaveToPath.find("TUM") != std::string::npos) {
//        strDatasetName="TUM";
//    }
//
//
//    
//    std::cout << "\n===================" << std::endl; 
//    std::cout << "Given parameters" << std::endl; 
//    std::cout << " - Results path=" + strSaveToPath + strResultFileName << std::endl;
//    std::cout << " - Visualization=" << visualization << std::endl;
//    std::cout << " - Subscribe to SLAM=" << subscribe_to_slam << std::endl;
//    std::cout << " - Voc path=" << vocabulary_path << std::endl; 
//    std::cout << " - Settings path=" << config_path << std::endl;
//    std::cout << " - Main system=" << main_system << std::endl;
//    std::cout << " - SLAM_SYSTEM_ID=" << strSystemId << std::endl;
//    std::cout << "===================\n" << std::endl;
//
//
//    //std::signal(SIGINT, signalHandler);
//    rclcpp::init(argc, argv); 
//
//    std::string mStatSavePath=strSaveToPath+strSystemId+"/"; 
//    mpDistSystem= std::make_shared<System>(mStatSavePath, mbOmnetppEnabled);
//    std::shared_ptr<Observer> mpDistObserver = mpDistSystem->GetObserver();
//
//    // Create SLAM system. It initializes all system threads and gets ready to process frames.
//    SLAM(vocabulary_path, 
//         config_path, 
//         ORB_SLAM3::System::MONOCULAR, 
//         visualization, 
//         strSaveToPath, 
//         mpDistObserver, 
//         mbOnlyTrack);
//
//    // Init node here since clock needs to be published before creating this
//    // Tracking node defines the simulation clock for other nodes (and omnet++)
//    rclcpp::NodeOptions slamNodeOptions;
//    slamNodeOptions.parameter_overrides({rclcpp::Parameter("use_sim_time", true)});
//    
//    slam_node = std::make_shared<SlamWrapperNode>(&SLAM, 
//                                                  mpDistSystem, 
//                                                  subscribe_to_slam, 
//                                                  strSaveToPath, 
//                                                  strResultFileName, 
//                                                  slamNodeOptions, 
//                                                  mbOmnetppEnabled); 
//
//

  }

  Mono::~Mono()
  {

  }


  void Mono::start()
  {
    //if(mpDistSystem)
    //{
    //    mpDistSystem->AttachORBSLAMSystem(&SLAM);
    //    mpDistSystem->AttachSLAMNode(slam_node);
    //    mpDistSystem->LaunchThreads();
    //}

    //// If this system needs to subscribe to sensor data stream.
    //if(main_system) {
    //  // Here implement a functionality to inser images to ORB SLAM3. do not use the ros2 node
    //  
    //  rclcpp::spin(slam_node);
    //  
    //} else {
    //  rclcpp::spin(slam_node);
    //}

  }

  void Mono::stop()
  {
    // Stop all threads
    // Save camera trajectory
    //std::cout << "Saving data to the path=" << strSaveToPath  << strResultFileName << std::endl;
    //SLAM.SaveKeyFrameTrajectoryTUM(strSaveToPath + strResultFileName);
    //SLAM.SaveTrajectoryEuRoC(strSaveToPath + "Trajectory-" + systemId + ".txt");
    //std::cout << "Shutdown SLAM System" << std::endl;
    //SLAM.Shutdown();
    //mpDistSystem->ShutDown();
  }

  void Mono::reset()
  {

  }
}
