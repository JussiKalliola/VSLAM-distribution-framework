#include <iostream>
#include <stdexcept>

#include "System.h"

class RejectingDistributor : public ORB_SLAM3::Distributor {
 public:
  void OnKeyframeAdded(ORB_SLAM3::KeyFrame*) override {}
  void OnKeyframeAdded(ORB_SLAM3::KeyFrame*,
                       std::set<std::string>) override {}
  void OnNewMap(ORB_SLAM3::Map*) override {}
  void OnNewKeyFrame(ORB_SLAM3::KeyFrame*) override {}
  void OnNewMapPoint(ORB_SLAM3::MapPoint*) override {}
  void OnLocalMapUpdated(ORB_SLAM3::Map*, int) override {}
  void OnGlobalMapUpdated(bool, bool, std::vector<unsigned long>) override {}
  void OnInterruptBA(bool) override {}
  void OnLocaLmappingIsBusy(bool) override {}
  void OnLMResetRequested() override {}
  void OnLMStopRequest(bool) override {}
  void OnActiveMapReset(unsigned long) override {}
  void BeforeActiveMapReset(unsigned long) override {
    throw std::runtime_error("Reset rejected by distributor");
  }
  int KeyFramesInQueue() override { return 0; }
  int MapsInQueue() override { return 0; }
  double GetCurrentTime() override { return 0; }
  int GetTaskModule() override { return 0; }
  int GetWorkerNumber() override { return 0; }
  void RemoveWorker(unsigned int) override {}
};

class RecordingDistributor : public RejectingDistributor {
 public:
  void BeforeActiveMapReset(unsigned long) override { events.push_back(1); }
  void OnActiveMapResetQuiesced(unsigned long) override {
    events.push_back(2);
  }
  void AfterActiveMapReset(unsigned long) override { events.push_back(3); }

  std::vector<int> events;
};

int main(int argc, char** argv) {
  if (argc != 3) {
    std::cerr << "Expected vocabulary and settings paths\n";
    return 1;
  }

  ORB_SLAM3::System system(argv[1], argv[2], ORB_SLAM3::System::MONOCULAR,
                           false, "/tmp/");
  ORB_SLAM3::Map* active_map = system.GetAtlas()->GetCurrentMap();
  active_map->AddUpdatedKFId(42);
  bool rejected = false;
  try {
    system.GetTrackerPtr()->ResetActiveMap(
        false, static_cast<long>(active_map->GetId()) + 1);
  } catch (const std::runtime_error&) {
    rejected = true;
  }
  bool unchanged = system.GetAtlas()->GetCurrentMap() == active_map &&
                   active_map->GetUpdatedKFIds().count(42) == 1;
  system.GetTrackerPtr()->attachDistributor(
      std::make_shared<RejectingDistributor>());
  bool distributor_rejected = false;
  try {
    system.GetTrackerPtr()->ResetActiveMap(
        false, static_cast<long>(active_map->GetId()));
  } catch (const std::runtime_error& error) {
    distributor_rejected =
        std::string(error.what()) == "Reset rejected by distributor";
  }
  unchanged = unchanged && system.GetAtlas()->GetCurrentMap() == active_map &&
              active_map->GetUpdatedKFIds().count(42) == 1;
  auto recording_distributor = std::make_shared<RecordingDistributor>();
  system.GetTrackerPtr()->attachDistributor(recording_distributor);
  system.GetTrackerPtr()->ResetActiveMap(
      false, static_cast<long>(active_map->GetId()));
  const bool hooks_ordered =
      recording_distributor->events == std::vector<int>{1, 2, 3};
  system.ShutdownAndWait();
  if (!rejected || !distributor_rejected || !unchanged || !hooks_ordered) {
    std::cerr << "Reset did not reject the map safely\n";
    return 1;
  }
}
