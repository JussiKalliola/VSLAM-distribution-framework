
#pragma once
#include <iostream>
#include <algorithm>
#include <fstream>
#include <chrono>
#include <stdlib.h>

//#include <rclcpp/rclcpp.hpp>
//#include "monocular-slam-node.hpp"

#include<System.h>

//#include"Observer.hpp"
//#include<Distributor/System.hpp>


//#include<orbslam3/slam-wrapper-node.hpp>//"../slam/slam-wrapper-node.hpp"



namespace orbslam3 {
  
  class Mono {
    public:
      Mono(const std::string vocabulary_path,
               const std::string config_path,
               const std::string result_file_path,
               const std::string result_file_name, 
               const std::string systemId,
               const std::string camera_topic_name, 
               const bool visualization, 
               const bool sub_to_slam, 
               const bool bMain_system,
               const bool omnetpp_enabled);
      ~Mono();

      void start();
      void stop();
      void reset();

    protected:
    private:
      std::unique_ptr<ORB_SLAM3::System> slam_; 

  };
}

