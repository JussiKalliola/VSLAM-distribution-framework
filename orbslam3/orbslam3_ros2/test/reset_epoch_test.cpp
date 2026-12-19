#include <atomic>
#include <chrono>
#include <cstdlib>
#include <future>
#include <iostream>
#include <thread>

#include "../src/Distributor/Observer.hpp"
#include "../src/Distributor/System.hpp"
#include "../src/slam/slam-wrapper-node.hpp"

using namespace std::chrono_literals;

template <typename Predicate>
bool WaitFor(Predicate predicate, std::chrono::seconds timeout) {
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  while (std::chrono::steady_clock::now() < deadline) {
    if (predicate())
      return true;
    std::this_thread::sleep_for(10ms);
  }
  return predicate();
}

int main(int argc, char **argv) {
  const char *vocabulary = std::getenv("RL_TEST_VOCAB");
  const char *settings = std::getenv("RL_TEST_CONFIG");
  if (!vocabulary || !settings) {
    std::cerr << "Set RL_TEST_VOCAB and RL_TEST_CONFIG\n";
    return 77;
  }
  setenv("SLAM_SYSTEM_ID", "TR", 1);
  setenv("DSLAM_RL_FRAME_ACK", "1", 1);
  rclcpp::init(argc, argv);

  auto distributor = std::make_shared<System>("/tmp/", false);
  ORB_SLAM3::System slam(vocabulary, settings, ORB_SLAM3::System::MONOCULAR,
                         false, "/tmp/", distributor->GetObserver(), false);
  auto wrapper =
      std::make_shared<SlamWrapperNode>(&slam, distributor, true);
  distributor->AttachORBSLAMSystem(&slam);
  distributor->AttachSLAMNode(wrapper);
  auto peer = std::make_shared<rclcpp::Node>("reset_test_peer");
  auto ack_publisher =
      peer->create_publisher<orbslam3_interfaces::msg::ResetActiveMapAck>(
          "/Map/Reset/Active/Ack", rclcpp::QoS(10).reliable());
  auto map_publisher = peer->create_publisher<orbslam3_interfaces::msg::Map>(
      "/Map", rclcpp::QoS(10).reliable());
  std::atomic<int> phase{0};
  auto reset_subscription =
      peer->create_subscription<orbslam3_interfaces::msg::ResetActiveMap>(
          "/Map/Reset/Active", rclcpp::QoS(10).reliable(),
          [&phase](orbslam3_interfaces::msg::ResetActiveMap::SharedPtr msg) {
            phase.store(msg->phase);
          });
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(wrapper);
  executor.add_node(peer);
  std::thread spin_thread([&executor] { executor.spin(); });

  bool ok = WaitFor([&] { return ack_publisher->get_subscription_count() > 0 &&
                                reset_subscription->get_publisher_count() > 0 &&
                                map_publisher->get_subscription_count() > 0; },
                    10s);
  auto *map = slam.GetAtlas()->GetCurrentMap();
  map->AddUpdatedKFId(42);
  auto lease = std::make_unique<SlamWrapperNode::StateOperation>();
  ok = wrapper->TryBeginStateOperation(0, lease.get()) && ok;
  auto reset = std::async(std::launch::async, [&slam, &wrapper, map] {
    SlamWrapperNode::StateOperation tracking_operation;
    if (!wrapper->TryBeginTrackingOperation(&tracking_operation))
      throw std::runtime_error("Cannot start tracking test");
    slam.GetTrackerPtr()->ResetActiveMap(false, static_cast<long>(map->GetId()));
  });
  ok = WaitFor([&] {
    SlamWrapperNode::StateOperation operation;
    return !wrapper->TryBeginStateOperation(0, &operation);
  }, 10s) && ok;
  ok = phase.load() == 0 && ok;
  lease.reset();
  ok = WaitFor([&] { return phase.load() == 1; }, 10s) && ok;
  ok = map->GetUpdatedKFIds().count(42) == 1 && ok;

  const auto send_ack = [&ack_publisher](unsigned int module,
                                         std::uint8_t ack_phase,
                                         std::uint64_t epoch) {
    orbslam3_interfaces::msg::ResetActiveMapAck ack;
    ack.system_id = module == 2 ? "LM" : "LC";
    ack.module_id = module;
    ack.epoch = epoch;
    ack.phase = ack_phase;
    ack_publisher->publish(ack);
  };
  send_ack(2, 1, 1);
  send_ack(2, 1, 1);
  std::this_thread::sleep_for(300ms);
  ok = phase.load() == 1 && map->GetUpdatedKFIds().count(42) == 1 && ok;
  send_ack(3, 1, 1);
  ok = WaitFor([&] { return phase.load() == 2; }, 10s) && ok;
  ok = map->GetUpdatedKFIds().count(42) == 0 && ok;
  orbslam3_interfaces::msg::Map message;
  message.system_id = "LM";
  message.reset_epoch = 0;
  map_publisher->publish(message);
  message.reset_epoch = 1;
  map_publisher->publish(message);
  ok = WaitFor([&] { return wrapper->PendingResetMessageCount() == 1; },
               10s) && ok;
  std::atomic<int> replayed{0};
  SlamWrapperNode::StateOperation future_operation;
  ok = !wrapper->TryBeginOrDeferStateOperation(
           1, &future_operation, [&replayed] { ++replayed; }) &&
       replayed.load() == 0 && ok;
  send_ack(2, 2, 1);
  send_ack(3, 2, 1);
  ok = reset.wait_for(10s) == std::future_status::ready && ok;
  try {
    reset.get();
  } catch (const std::exception &error) {
    std::cerr << error.what() << '\n';
    ok = false;
  }
  ok = replayed.load() == 1 && ok;
  ok = wrapper->map_latency_ms_.size() == 1 && ok;
  ok = wrapper->CurrentResetEpoch() == 1 && ok;
  {
    SlamWrapperNode::StateOperation stale;
    SlamWrapperNode::StateOperation current;
    ok = !wrapper->TryBeginStateOperation(0, &stale) &&
         wrapper->TryBeginStateOperation(1, &current) && ok;
  }

  auto tracking = std::make_unique<SlamWrapperNode::StateOperation>();
  ok = wrapper->TryBeginTrackingOperation(tracking.get()) && ok;
  auto remote_reset = std::async(std::launch::async, [&wrapper, map] {
    wrapper->PrepareRemoteActiveMapReset(2, map->GetId());
    wrapper->BeginActiveMapReset(map->GetId());
    wrapper->MarkRemoteActiveMapResetReady(2);
    wrapper->CompleteRemoteActiveMapReset(2);
  });
  ok = WaitFor([&] {
    SlamWrapperNode::StateOperation operation;
    return !wrapper->TryBeginStateOperation(1, &operation);
  }, 10s) && ok;
  ok = remote_reset.wait_for(300ms) == std::future_status::timeout && ok;
  try {
    wrapper->BeginActiveMapReset(map->GetId());
    ok = false;
  } catch (const std::runtime_error &) {
  }
  tracking.reset();
  remote_reset.get();

  map->AddUpdatedKFId(43);
  phase.store(0);
  auto missing_worker = std::async(std::launch::async, [&slam, map] {
    try {
      slam.GetTrackerPtr()->ResetActiveMap(false,
                                          static_cast<long>(map->GetId()));
      return false;
    } catch (const std::runtime_error &) {
      return true;
    }
  });
  ok = WaitFor([&] { return phase.load() == 1; }, 10s) && ok;
  const bool commit_timeout =
      argc == 2 && std::string(argv[1]) == "--commit-timeout";
  if (commit_timeout) {
    send_ack(2, 1, 3);
    send_ack(3, 1, 3);
    ok = WaitFor([&] { return phase.load() == 2; }, 10s) && ok;
    send_ack(2, 2, 3);
  }
  ok = missing_worker.get() && ok;
  {
    SlamWrapperNode::StateOperation blocked;
    ok = !wrapper->TryBeginStateOperation(2, &blocked) &&
         map->GetUpdatedKFIds().count(43) == (commit_timeout ? 0u : 1u) && ok;
  }

  executor.cancel();
  spin_thread.join();
  slam.ShutdownAndWait();
  rclcpp::shutdown();
  if (!ok) {
    std::cerr << "Reset epoch barrier test failed\n";
    return 1;
  }
}
