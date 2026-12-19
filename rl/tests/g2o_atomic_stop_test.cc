#include <atomic>
#include <iostream>
#include <thread>

#include "g2o/core/sparse_optimizer.h"

int main() {
  std::atomic<bool> stop_requested(false);
  g2o::SparseOptimizer optimizer;
  optimizer.setAtomicForceStopFlag(&stop_requested);

  if (optimizer.terminate()) {
    std::cerr << "Optimizer stopped before a stop request\n";
    return 1;
  }

  std::thread stop_thread([&stop_requested] {
    stop_requested.store(true);
  });
  stop_thread.join();

  if (!optimizer.terminate()) {
    std::cerr << "Optimizer did not observe the atomic stop request\n";
    return 1;
  }

  return 0;
}
