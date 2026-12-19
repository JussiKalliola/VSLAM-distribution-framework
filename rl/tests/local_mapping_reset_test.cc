#include <chrono>
#include <future>
#include <iostream>
#include <mutex>
#include <stdexcept>
#include <thread>

#include "Atlas.h"
#include "LocalMapping.h"

namespace {

class TestLocalMapping : public ORB_SLAM3::LocalMapping {
 public:
  explicit TestLocalMapping(ORB_SLAM3::Atlas* atlas)
      : ORB_SLAM3::LocalMapping(nullptr, atlas, true, false) {}

  void ClearTestQueue() {
    std::lock_guard<std::mutex> lock(mMutexNewKFs);
    mlNewKeyFrames.clear();
  }
};

class TestLoopClosing : public ORB_SLAM3::LoopClosing {
 public:
  explicit TestLoopClosing(ORB_SLAM3::Atlas* atlas)
      : ORB_SLAM3::LoopClosing(atlas, nullptr, nullptr, true, true) {}

  void AddTestKeyFrame() {
    std::lock_guard<std::mutex> lock(mMutexLoopQueue);
    mlpLoopKeyFrameQueue.push_back(nullptr);
  }

  size_t TestQueueSize() {
    std::lock_guard<std::mutex> lock(mMutexLoopQueue);
    return mlpLoopKeyFrameQueue.size();
  }

  void ClearTestQueue() {
    std::lock_guard<std::mutex> lock(mMutexLoopQueue);
    mlpLoopKeyFrameQueue.clear();
  }

  void StartTestGba(std::shared_future<void> release) {
    std::lock_guard<std::mutex> thread_lock(mMutexGBAThread);
    std::lock_guard<std::mutex> lock(mMutexGBA);
    mbRunningGBA = true;
    mbFinishedGBA = false;
    mbStopGBA = false;
    mpThreadGBA = new std::thread([release] { release.wait(); });
  }

  bool GbaStopRequested() {
    std::lock_guard<std::mutex> lock(mMutexGBA);
    return mbStopGBA.load();
  }
};

}  // namespace

int main() {
  ORB_SLAM3::Atlas atlas(0);
  ORB_SLAM3::Map* first_map = atlas.GetCurrentMap();
  atlas.CreateNewMap();
  ORB_SLAM3::Map* current_map = atlas.GetCurrentMap();
  current_map->AddUpdatedKFId(42);
  try {
    atlas.clearMap(first_map);
    std::cerr << "A reset cleared a different map\n";
    return 1;
  } catch (const std::runtime_error&) {
  }
  try {
    atlas.clearMap(nullptr);
    std::cerr << "A reset accepted a null map\n";
    return 1;
  } catch (const std::runtime_error&) {
  }
  if (current_map->GetUpdatedKFIds().count(42) != 1) {
    std::cerr << "A reset changed the current map on failure\n";
    return 1;
  }
  atlas.clearMap(current_map);
  if (!current_map->GetUpdatedKFIds().empty()) {
    std::cerr << "The active map was not cleared\n";
    return 1;
  }

  TestLocalMapping mapper(&atlas);
  TestLoopClosing loop_closer(&atlas);
  std::thread worker(&ORB_SLAM3::LocalMapping::Run, &mapper);
  std::thread loop_worker(&ORB_SLAM3::LoopClosing::Run, &loop_closer);

  for (int i = 0; i < 10; ++i) {
    loop_closer.RequestResetActiveMap(atlas.GetCurrentMap());
    mapper.RequestResetActiveMap(atlas.GetCurrentMap());
    loop_closer.AddTestKeyFrame();
    mapper.InsertKeyFrame(nullptr);
    std::this_thread::sleep_for(std::chrono::milliseconds(30));
    if (mapper.KeyframesInQueue() != 1 || loop_closer.TestQueueSize() != 1) {
      std::cerr << "A worker ran during an active map reset\n";
      std::terminate();
    }
    mapper.ClearTestQueue();
    loop_closer.ClearTestQueue();
    mapper.FinishResetActiveMap();
    loop_closer.FinishResetActiveMap();
  }

  mapper.RequestResetActiveMap(atlas.GetCurrentMap());
  auto next_reset = std::async(std::launch::async, [&] {
    mapper.RequestResetActiveMap(atlas.GetCurrentMap());
    mapper.FinishResetActiveMap();
  });
  if (next_reset.wait_for(std::chrono::milliseconds(30)) !=
      std::future_status::timeout) {
    std::cerr << "A second reset entered before the first finished\n";
    std::terminate();
  }
  mapper.FinishResetActiveMap();
  if (next_reset.wait_for(std::chrono::seconds(3)) !=
      std::future_status::ready) {
    std::cerr << "A second reset did not complete\n";
    std::terminate();
  }
  next_reset.get();

  std::promise<void> release_gba;
  loop_closer.StartTestGba(release_gba.get_future().share());
  auto stop_gba = std::async(std::launch::async, [&] { loop_closer.StopGBA(); });
  auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
  while (!loop_closer.GbaStopRequested() &&
         std::chrono::steady_clock::now() < deadline) {
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  if (!loop_closer.GbaStopRequested()) {
    std::cerr << "Global bundle adjustment was not asked to stop\n";
    std::terminate();
  }
  auto second_stop =
      std::async(std::launch::async, [&] { loop_closer.StopGBA(); });
  if (stop_gba.wait_for(std::chrono::milliseconds(30)) !=
          std::future_status::timeout ||
      second_stop.wait_for(std::chrono::milliseconds(30)) !=
          std::future_status::timeout) {
    std::cerr << "Global bundle adjustment was not joined\n";
    std::terminate();
  }
  release_gba.set_value();
  if (stop_gba.wait_for(std::chrono::seconds(3)) != std::future_status::ready ||
      second_stop.wait_for(std::chrono::seconds(3)) !=
          std::future_status::ready) {
    std::cerr << "Global bundle adjustment did not stop\n";
    std::terminate();
  }
  stop_gba.get();
  second_stop.get();

  mapper.RequestFinish();
  loop_closer.RequestFinish();
  worker.join();
  loop_worker.join();
}
