#include <cstdlib>
#include <iostream>
#include <set>
#include <stdexcept>
#include <string>

#include "../src/Distributor/Observer.hpp"

class TestKeyFramePublisher : public KeyFramePublisher {
 public:
  void Queue(ORB_SLAM3::KeyFrame *keyframe, const std::string &map_point) {
    std::lock_guard<std::mutex> lock(new_key_frame_mutex_);
    key_frame_queue_.push_back(keyframe);
    updated_map_points_.insert(map_point);
  }

  bool Take(ORB_SLAM3::KeyFrame *&keyframe,
            std::set<std::string> &map_points) {
    return TakeNextKeyFrame(keyframe, map_points);
  }
};

int main() {
  TestKeyFramePublisher publisher;
  ORB_SLAM3::KeyFrame first;
  ORB_SLAM3::KeyFrame second;
  ORB_SLAM3::KeyFrame *taken = nullptr;
  std::set<std::string> map_points;
  first.mnNextTarget = 2;
  second.mnNextTarget = 2;
  publisher.Queue(&first, "first");
  if (!publisher.Take(taken, map_points) || taken != &first ||
      map_points != std::set<std::string>{"first"}) {
    std::cerr << "The first keyframe did not get its map-point snapshot\n";
    return 1;
  }
  publisher.Queue(&second, "second");
  if (map_points != std::set<std::string>{"first"}) {
    std::cerr << "A later keyframe changed the first snapshot\n";
    return 1;
  }
  map_points.clear();
  if (!publisher.Take(taken, map_points) || taken != &second ||
      map_points != std::set<std::string>{"second"} ||
      publisher.Take(taken, map_points)) {
    std::cerr << "The later keyframe lost its map-point update\n";
    return 1;
  }
  first.mnNextTarget = 3;
  publisher.Queue(&first, "update");
  map_points.clear();
  if (!publisher.Take(taken, map_points) ||
      map_points != std::set<std::string>{"update"}) {
    std::cerr << "The update keyframe lost its map-point snapshot\n";
    return 1;
  }
  publisher.Queue(&second, "next");
  map_points.clear();
  if (!publisher.Take(taken, map_points) ||
      map_points != std::set<std::string>({"update", "next"})) {
    std::cerr << "The update keyframe cleared staged map points\n";
    return 1;
  }

  setenv("SLAM_SYSTEM_ID", "TR", 1);
  setenv("DSLAM_RL_FRAME_ACK", "1", 1);
  Observer observer(nullptr, nullptr, nullptr);
  observer.AddNewWorker(1);

  ORB_SLAM3::KeyFrame keyframe;
  keyframe.mnId = 1;
  for (const unsigned int target : {2u, 3u}) {
    keyframe.mnNextTarget = target;
    for (const bool with_map_points : {false, true}) {
      try {
        if (with_map_points) {
          observer.OnKeyframeAdded(&keyframe, {});
        } else {
          observer.OnKeyframeAdded(&keyframe);
        }
        std::cerr << "A handoff without a remote worker was accepted\n";
        return 1;
      } catch (const std::runtime_error& error) {
        if (std::string(error.what()) !=
            "RL handoff requires the remote worker") {
          throw;
        }
      }
      if (ORB_SLAM3::ShouldSimulateWorkerLoss(&observer, false, 500, 500)) {
        std::cerr << "RL playback simulated worker loss\n";
        return 1;
      }
      unsetenv("DSLAM_RL_FRAME_ACK");
      Observer legacy(nullptr, nullptr, nullptr);
      if (ORB_SLAM3::ShouldSimulateWorkerLoss(&legacy, false, 500, 499) ||
          !ORB_SLAM3::ShouldSimulateWorkerLoss(&legacy, false, 500, 500) ||
          ORB_SLAM3::ShouldSimulateWorkerLoss(&legacy, true, 500, 501) ||
          ORB_SLAM3::ShouldSimulateWorkerLoss(nullptr, false, 500, 500)) {
        std::cerr << "Worker-loss simulation did not follow its conditions\n";
        return 1;
      }
    }
  }
}
