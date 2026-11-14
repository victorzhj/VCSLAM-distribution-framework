#pragma once

#include "System.h"
#include <stdlib.h>

class MapHandler;
class KeyFramePublisher;
class KeyFrameSubscriber;
class Tracker;
class SlamWrapperNode;
class Observer;

/**
 * @brief Owns the distributor components and their worker threads.
 */
class System {
public:
  /**
   * @brief Creates and connects the distributor components.
   * @param stats_save_path Directory for output statistics.
   * @param is_omnet_sim_enabled Whether Omnet++ simulation handling is enabled.
   */
  System(std::string stats_save_path, bool is_omnet_sim_enabled);

  /**
   * @brief Destroys the distributor system.
   */
  ~System();

  /**
   * @brief Attaches the ORB-SLAM3 system to distributor components.
   * @param orb_slam_system ORB-SLAM3 system to attach.
   */
  void AttachORBSLAMSystem(ORB_SLAM3::System *orb_slam_system);

  /**
   * @brief Attaches the ROS 2 node to distributor components.
   * @param dslam_node Node used for publishing and timestamps.
   */
  void AttachSLAMNode(std::shared_ptr<SlamWrapperNode> dslam_node);

  /**
   * @brief Starts the distributor worker threads.
   */
  void LaunchThreads();

  /**
   * @brief Gets the global simulation start time.
   * @return Global start time in the system clock.
   */
  std::chrono::system_clock::time_point GetGlobalStartTime();

  /**
   * @brief Updates the global simulation and wall-clock start times.
   * @param global_start_time Global simulation start time.
   */
  void UpdateGlobalStartTime(
      std::chrono::system_clock::time_point global_start_time);

  /**
   * @brief Gets the shared observer.
   * @return Observer used by the distributor components.
   */
  std::shared_ptr<Observer> GetObserver();

  /**
   * @brief Gets the map handler.
   * @return Pointer to the map handler.
   */
  MapHandler *GetMapHandler();

  /**
   * @brief Gets the KeyFrame subscriber.
   * @return Pointer to the KeyFrame subscriber.
   */
  KeyFrameSubscriber *GetKeyFrameSubscriber();

  /**
   * @brief Gets the KeyFrame publisher.
   * @return Pointer to the KeyFrame publisher.
   */
  KeyFramePublisher *GetKeyFramePublisher();

  /**
   * @brief Requests worker shutdown and writes collected statistics.
   */
  void ShutDown();

  /**
   * @brief Writes tracking and lost-tracking statistics.
   */
  void TrackStats2File();

  /**
   * @brief Writes loop-closing, merge, and global bundle-adjustment statistics.
   */
  void LoopClosingStats2File();

  /**
   * @brief Writes local-mapping statistics.
   */
  void LocalMapStats2File();

  /**
   * @brief Writes distributor processing-time, latency, and message-size data.
   */
  void TimeStats2File();

  /**
   * @brief Writes CPU and memory utilization statistics.
   */
  void SystemStats2File();

  /**
   * @brief Prints processing-time and system-utilization summaries.
   */
  void PrintTimeStats();

protected:
  // ORB-SLAM3 components used to collect native statistics.
  ORB_SLAM3::System *orb_slam_system_;
  ORB_SLAM3::Tracking *orb_slam_tracker_;
  ORB_SLAM3::LocalMapping *orb_slam_local_mapping_;
  ORB_SLAM3::LoopClosing *orb_slam_loop_closing_;

  // Shared ROS node and statistics configuration.
  std::shared_ptr<SlamWrapperNode> dslam_node_;
  std::string stats_save_path_;
  bool is_omnet_sim_enabled_;

  // Simulation and wall-clock start times.
  std::mutex time_mutex_;
  std::chrono::steady_clock::time_point global_wall_start_time_;
  std::chrono::system_clock::time_point global_sim_start_time_;

private:
  // Handles received and outgoing local-map and Atlas updates.
  MapHandler *dslam_map_handler_;

  // Converts and publishes full KeyFrames and KeyFrame updates.
  KeyFramePublisher *dslam_kf_publisher_;

  // Converts and applies incoming KeyFrame messages.
  KeyFrameSubscriber *dslam_kf_subscriber_;

  // Tracks shared SLAM objects and routes them between workers.
  std::shared_ptr<Observer> dslam_observer_;

  // Samples process and system resource utilization.
  Tracker *dslam_system_tracker_;

  // Worker threads owned by this distributor system.
  std::thread *dslam_kf_publisher_thread_;
  std::thread *dslam_kf_subscriber_thread_;
  std::thread *dslam_map_handler_thread_;
  std::thread *dslam_system_tracker_thread_;
};
