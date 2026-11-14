#pragma once

#include "System.h"

#include "stdlib.h"
#include <mutex>

class SlamWrapperNode;

/**
 * @brief Periodically samples process and system CPU and memory usage.
 */
class Tracker {
public:
  /**
   * @brief Initializes CPU counters and counts available processors.
   */
  Tracker();

  /**
   * @brief Destroys the tracker.
   */
  ~Tracker();

  /**
   * @brief Samples resource usage until shutdown is requested.
   */
  void Run();

  /**
   * @brief Requests the sampling loop to stop.
   */
  void RequestFinish();

  /**
   * @brief Checks whether the sampling loop has finished.
   * @return True after the sampling loop exits.
   */
  bool IsFinished();

  /**
   * @brief Attaches the ROS node used to timestamp samples.
   * @param dslam_node Node providing the current ROS time.
   */
  void AttachSLAMNode(std::shared_ptr<SlamWrapperNode> dslam_node);

  // Each metric vector is appended once per sampling cycle.
  vector<double> cpu_process_utilization_pct_;
  vector<double> cpu_total_utilization_pct_;

  // Process and system virtual-memory samples.
  vector<int> virtual_ram_usage_process_kb_;
  vector<long long> current_virtual_ram_kb_;
  vector<long long> total_virtual_ram_kb_;

  // Process and system physical-memory samples.
  vector<int> ram_usage_process_kb_;
  vector<long long> current_ram_kb_;
  vector<long long> total_ram_kb_;

  // ROS timestamps corresponding by index to the metric samples.
  vector<double> start_timestamps_;

protected:
  /**
   * @brief Measures process CPU usage since the previous sample.
   * @return CPU utilization percentage, or -1 if counters reset.
   */
  double GetCurrentProcessCPU();

  /**
   * @brief Measures total system CPU usage since the previous sample.
   * @return CPU utilization percentage, or -1 if counters reset.
   */
  double GetTotalCPU();

  /**
   * @brief Reads the process virtual-memory size from procfs.
   * @return Process virtual-memory size in kilobytes.
   */
  int GetCurrentProcessVMemory();

  /**
   * @brief Gets total virtual memory available to the system.
   * @return Total virtual memory in bytes.
   */
  long long GetTotalVMemory();

  /**
   * @brief Gets current virtual-memory use by the system.
   * @return Current virtual-memory use in bytes.
   */
  long long GetCurrentVMemory();

  /**
   * @brief Reads the process resident set size from procfs.
   * @return Process physical-memory use in kilobytes.
   */
  int GetCurrentProcessPMemory();

  /**
   * @brief Gets total physical memory available to the system.
   * @return Total physical memory in bytes.
   */
  long long GetTotalPMemory();

  /**
   * @brief Gets current physical-memory use by the system.
   * @return Current physical-memory use in bytes.
   */
  long long GetCurrentPMemory();

  // Synchronizes finish requests and completion state.
  bool CheckFinish();
  void SetFinish();

  bool is_finish_requested_;
  bool is_finished_;
  std::mutex finish_mutex_;

  // Previous CPU counters used to calculate utilization deltas.
  clock_t last_cpu_, last_sys_cpu_, last_user_cpu_;
  unsigned long long last_total_user_, last_total_user_low_, last_total_sys_,
      last_total_idle_;
  int num_processors_;

  // Node used to timestamp samples with ROS time.
  std::shared_ptr<SlamWrapperNode> dslam_node_;
};
