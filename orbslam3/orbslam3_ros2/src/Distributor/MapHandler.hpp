#pragma once

#include "System.h"

#include "../Converter/Converter.hpp"
#include "rclcpp/rclcpp.hpp"
#include <mutex>
#include <stdlib.h>

class SlamWrapperNode;
class Observer;
class KeyFrameSubscriber;
class MapConverter;

/**
 * @brief Publishes and applies distributed local-map and Atlas updates.
 */
class MapHandler {
public:
  /**
   * @brief Creates a handler with empty queues and initial batch settings.
   */
  MapHandler();

  /**
   * @brief Destroys the map handler.
   */
  ~MapHandler();

  /**
   * @brief Runs the map and Atlas distribution worker loop.
   *
   * Attach the ORB-SLAM3 system, ROS 2 node, observer, and KeyFrame subscriber
   * before starting the loop.
   */
  void Run();

  /**
   * @brief Gets the number of pending Atlas publication requests.
   * @note Currently unused; no call sites were found in the package or
   *     bundled ORB-SLAM3 sources.
   */
  int GlobalMapsInQueue();

  /**
   * @brief Gets the number of pending local-map publication requests.
   * @note Only reached through Observer::MapsInQueue(), which currently has no
   *     active callers.
   */
  int LocalMapsInQueue();

  /**
   * @brief Collects changes from the current Map for local-map publication.
   * @param orb_slam_map Map whose accumulated changes are being collected.
   */
  void InsertNewPubLocalMap(ORB_SLAM3::Map *orb_slam_map);

  /**
   * @brief Collects changes from the Atlas's current Map for publication.
   * @note Currently unused; callers use the overload that accepts a Map.
   */
  void InsertNewPubLocalMap();

  /**
   * @brief Queues a received local Map for application.
   * @param ros_map Map message received from another worker.
   */
  void InsertNewSubLocalMap(orbslam3_interfaces::msg::Map::SharedPtr ros_map);

  /**
   * @brief Queues an Atlas publication and records its pending changes.
   *
   * @param atlas_update Tuple of map-merge flag, loop-closure flag, and
   *     affected Map IDs.
   */
  void InsertNewPubGlobalMap(
      std::tuple<bool, bool, std::vector<unsigned long int>> atlas_update);

  /**
   * @brief Queues a received Atlas batch.
   *
   * Outside Omnet simulation, included KeyFrame updates are queued before the
   * Atlas batch.
   * @param ros_atlas Atlas batch received from another worker.
   */
  void
  InsertNewSubGlobalMap(orbslam3_interfaces::msg::Atlas::SharedPtr ros_atlas);

  /**
   * @brief Records a KeyFrame as changed for the next local-map update.
   * @param orb_slam_kf Changed ORB-SLAM3 KeyFrame.
   */
  void InsertNewUpdatedLocalKF(ORB_SLAM3::KeyFrame *orb_slam_kf);

  /**
   * @brief Records a MapPoint as changed for the next local-map update.
   * @param orb_slam_mp Changed ORB-SLAM3 MapPoint.
   * @note Currently unused; callers record MapPoint IDs through the other
   *     overload.
   */
  void InsertNewUpdatedLocalMP(ORB_SLAM3::MapPoint *orb_slam_mp);

  /**
   * @brief Records a MapPoint ID as changed for the next local-map update.
   * @param mp_id ID of the changed MapPoint.
   */
  void InsertNewUpdatedLocalMP(std::string mp_id);

  /**
   * @brief Attaches the ORB-SLAM3 system and caches its component pointers.
   * @param orb_slam_system System that owns the Atlas and mapping components.
   */
  void AttachORBSLAMSystem(ORB_SLAM3::System *orb_slam_system);

  /**
   * @brief Attaches the ROS 2 node used to publish map messages.
   * @param dslam_node Node that provides the map publishing interface.
   */
  void AttachSLAMNode(std::shared_ptr<SlamWrapperNode> dslam_node);

  /**
   * @brief Attaches the observer used to access distributed SLAM state.
   * @param dslam_observer Observer that tracks distributed maps and objects.
   */
  void AttachObserver(std::shared_ptr<Observer> dslam_observer);

  /**
   * @brief Attaches the subscriber that receives KeyFrame updates.
   * @param dslam_kf_subscriber KeyFrame subscriber used for map batches.
   */
  void AttachKFSubscriber(KeyFrameSubscriber *dslam_kf_subscriber);

  /**
   * @brief Sets the number of KeyFrames allowed in a local-map batch.
   * @param kf_batch_size Maximum KeyFrame count for a batch.
   */
  void UpdateLocalKFBundle(int kf_batch_size);

  /**
   * @brief Requests that the worker loop stop.
   */
  void RequestFinish();

  /**
   * @brief Checks whether the worker loop has finished.
   * @return True after Run() exits; false while it is running.
   * @note Currently unused; no code queries the worker completion status.
   */
  bool IsFinished();

  /**
   * @brief Clears queued map messages and pending local-map change tracking.
   */
  void ResetQueue();

  /**
   * @brief Clears queued local-map work and local change tracking.
   * @note Currently unused; ResetQueue() clears these queues and tracking
   *     state as part of a full reset.
   */
  void ResetLocalQueue();

  /**
   * @brief Marks a queued local Map as ready for processing.
   * @param msg_id Omnet message ID to find.
   * @return The matching Map, or an empty pointer if it is not queued.
   */
  orbslam3_interfaces::msg::Map::SharedPtr
  UpdateMapFromOmnet(std::string msg_id);

  /**
   * @brief Marks a queued Map or Atlas message as ready for processing.
   *
   * @param msg_id Omnet message ID to find.
   * @param data_type Message type, either "Map" or "Atlas".
   */
  void UpdateFromOmnet(std::string msg_id, std::string data_type);

  // IDs queued for future erasure handling.
  std::set<unsigned long int> future_erase_kf_ids_;
  std::set<std::string> future_erase_mp_ids_;

  ORB_SLAM3::KeyFrame orb_slam_last_global_kf_;

  // -1: no global action; 0: map merge; 1: loop closing.
  long int last_global_action_type_;

  // Processing durations are in milliseconds.
  vector<double> to_orb_map_conversion_ms_;
  vector<double> to_orb_map_kf_conversion_ms_;
  vector<double> to_orb_map_mp_conversion_ms_;
  vector<double> to_orb_map_data_conversion_ms_;
  vector<double> post_load_map_kf_ms_;
  vector<double> post_load_map_mp_ms_;
  vector<double> inject_map_kf_ms_;
  vector<double> inject_map_mp_ms_;
  vector<double> update_only_map_ms_;
  vector<double> to_orb_process_map_ms_;

  // Map and Atlas object counts sampled during updates.
  vector<int> mps_in_map_;
  vector<int> kfs_in_map_;
  vector<int> mps_in_atlas_;
  vector<int> kfs_in_atlas_;

  // ROS node-clock timestamp at local-map receipt, in seconds.
  vector<double> map_sub_start_timestamps_;

  vector<double> to_orb_atlas_data_conversion_;
  vector<double> to_orb_atlas_kf_conversion_ms_;
  vector<double> post_load_atlas_kf_ms_;
  vector<double> post_load_atlas_mp_ms_;
  vector<double> inject_atlas_kf_ms_;
  vector<double> inject_atlas_mp_ms_;
  vector<double> update_only_atlas_ms_;
  vector<double> to_orb_atlas_processing_ms_;
  // ROS node-clock timestamp at Atlas receipt, in seconds.
  vector<double> atlas_sub_stat_timestamps_;

  vector<double> pre_save_map_ms_;
  vector<double> to_ros_map_conversion_ms_;
  vector<double> to_ros_map_processing_ms_;
  // ROS node-clock timestamp at local-map publication, in seconds.
  vector<double> map_pub_stat_timestamps_;

  vector<double> pre_save_atlas_ms_;
  vector<double> to_ros_atlas_conversion_ms_;
  vector<double> to_ros_atlas_processing_ms_;
  // ROS node-clock timestamp at Atlas publication, in seconds.
  vector<double> atlas_pub_start_timestamps_;

protected:
  /**
   * @brief Checks whether the current Map has pending KeyFrame updates.
   * @note Currently unused; no call sites were found.
   */
  bool CheckNewUpdates();

  /**
   * @brief Checks whether a local-map update is ready to publish.
   */
  bool CheckPubLocalMaps();

  /**
   * @brief Checks whether a received local Map is queued.
   */
  bool CheckSubLocalMaps();

  /**
   * @brief Checks whether an Atlas update is ready to publish.
   */
  bool CheckPubGlobalMaps();

  /**
   * @brief Checks whether a received Atlas batch is queued.
   */
  bool CheckSubGlobalMaps();

  /**
   * @brief Serializes and publishes a batch of local-map changes.
   */
  void ProcessNewPubLocalMap();

  /**
   * @brief Applies the next eligible received local Map.
   */
  void ProcessNewSubLocalMap();

  /**
   * @brief Serializes and publishes the queued Atlas update in batches.
   */
  void ProcessNewPubGlobalMap();

  /**
   * @brief Applies a completed received Atlas update after KeyFrame updates.
   */
  void ProcessNewSubGlobalMap();

  std::set<std::string> erased_mp_ids_;
  std::set<unsigned long int> updated_local_kf_ids_;
  std::set<std::string> updated_mp_ids_;

  std::set<unsigned long int> erased_kf_ids_;
  std::set<unsigned long int> updated_global_kf_ids_;
  std::set<std::string> updated_global_mp_ids_;
  std::mutex update_mutex_;

  std::map<unsigned long int,
           orbslam3_interfaces::msg::KeyFrameUpdate::SharedPtr>
      key_frame_update_queue_;
  std::map<std::string, orbslam3_interfaces::msg::MapPoint::SharedPtr>
      map_point_queue_;
  // New data types since there might be many in queue when messages are delayed
  std::vector<orbslam3_interfaces::msg::Map::SharedPtr> new_ros_maps_;
  std::vector<orbslam3_interfaces::msg::Atlas::SharedPtr> new_ros_global_maps_;
  // These are old data types
  orbslam3_interfaces::msg::Map::SharedPtr new_ros_map_;
  orbslam3_interfaces::msg::Atlas::SharedPtr new_ros_global_map_;

  std::list<ORB_SLAM3::Map *> orb_map_queue_;
  std::list<orbslam3_interfaces::msg::Map::SharedPtr> ros_map_queue_;
  std::mutex new_map_mutex_;

  std::list<std::tuple<bool, bool, std::vector<unsigned long int>>>
      orb_global_map_queue_;
  std::list<orbslam3_interfaces::msg::Atlas::SharedPtr> ros_global_map_queue_;
  std::mutex new_global_map_queue_;

  /**
   * @brief Checks whether a finish request has been made.
   * @return True if RequestFinish() has been called.
   */
  bool CheckFinish();

  /**
   * @brief Marks the map handler worker as finished.
   */
  void SetFinish();
  bool is_finish_requested_;
  bool is_finished_;
  std::mutex finish_mutex_;

  std::chrono::high_resolution_clock::time_point
      last_map_update_start_timestamp_;
  std::chrono::high_resolution_clock::time_point
      last_atlas_update_start_timestamp_;

  int map_update_freq_ms_;
  int kf_map_batch_size_;
  int global_map_update_freq_ms_;
  int kf_atlas_batch_size_;

private:
  int map_pub_index_;
  int atlas_pub_index_;

  // ORB_SLAM3
  ORB_SLAM3::System *orb_slam_system_;
  ORB_SLAM3::Tracking *orb_slam_tracker_;
  ORB_SLAM3::LocalMapping *orb_slam_local_mapping_;
  ORB_SLAM3::LoopClosing *orb_slam_loop_closing_;
  ORB_SLAM3::Atlas *orb_slam_atlas_;
  ORB_SLAM3::KeyFrameDatabase *orb_slam_kf_db_;

  std::shared_ptr<SlamWrapperNode> dslam_node_;

  std::shared_ptr<Observer> dslam_observer_;
  KeyFrameSubscriber *dslam_kf_subscriber_;
};
