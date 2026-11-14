#pragma once

#include "../Converter/Converter.hpp"
#include "../Converter/KeyFrameConverter.hpp"
#include "System.h"
#include <mutex>
#include <stdlib.h>

class Observer;
class SlamWrapperNode;

/**
 * @brief Queues and applies distributed KeyFrame messages.
 */
class KeyFrameSubscriber {
public:
  /**
   * @brief Creates a subscriber whose worker has not been started.
   */
  KeyFrameSubscriber();

  /**
   * @brief Destroys the subscriber.
   */
  ~KeyFrameSubscriber();

  /**
   * @brief Runs the worker that applies queued KeyFrame messages.
   *
   * Messages are processed only when multiple workers are configured. Attach
   * the ORB-SLAM3 system, observer, and ROS 2 node before starting.
   */
  void Run();

  /**
   * @brief Queues a full KeyFrame message.
   * @param ros_key_frame Full KeyFrame representation to queue.
   */
  void InsertNewKeyFrame(
      orbslam3_interfaces::msg::KeyFrame::SharedPtr ros_key_frame);

  /**
   * @brief Queues or replaces a delta for a previously received KeyFrame.
   *
   * An update that has progressed farther through the module pipeline is
   * retained over an earlier update for the same KeyFrame.
   * @param ros_key_frame_update KeyFrame update to queue.
   */
  void InsertNewKeyFrame(orbslam3_interfaces::msg::KeyFrameUpdate::SharedPtr
                             &ros_key_frame_update);

  /**
   * @brief Gets the number of queued full KeyFrame messages.
   * @return The number of full messages waiting to be processed.
   * @note Currently unused; no call sites were found.
   */
  int KeyFramesInQueue();

  /**
   * @brief Gets the number of queued KeyFrame updates.
   * @return The number of updates waiting to be processed.
   */
  int KeyFrameUpdatesInQueue();

  /**
   * @brief Checks whether an update for a KeyFrame is queued.
   * @param key_frame_id ID of the KeyFrame to check.
   * @return True if a non-null update is queued for the ID.
   * @note Currently unused; no call sites were found.
   */
  bool CheckIfKeyFrameUpdateInQueue(long unsigned int key_frame_id);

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
   * @brief Clears queued messages according to the reset mode.
   *
   * A full reset removes queued full KeyFrames and clears all message queues.
   * A partial reset filters the legacy update list, retaining entries
   * targeted to module 3.
   * @param reset_all Whether to clear all message queues.
   */
  void ResetQueue(const bool reset_all);

  /**
   * @brief Marks a queued full KeyFrame as ready in an Omnet++ simulation.
   * @param message_id Omnet++ message ID to find.
   * @return The matching KeyFrame, or an empty pointer if it is missing or
   *     rejected by the local-mapping check.
   */
  orbslam3_interfaces::msg::KeyFrame::SharedPtr
  UpdateFromOmnet(std::string message_id);

  /**
   * @brief Attaches the ORB-SLAM3 system and caches its component pointers.
   * @param orb_slam_system System that owns the ORB-SLAM3 components.
   */
  void AttachORBSLAMSystem(ORB_SLAM3::System *orb_slam_system);

  /**
   * @brief Attaches the observer used to access distributed SLAM state.
   * @param dslam_observer Observer that tracks distributed KeyFrames.
   */
  void AttachObserver(std::shared_ptr<Observer> dslam_observer);

  /**
   * @brief Attaches the ROS 2 node used for timestamps.
   * @param dslam_node Node that provides the ROS clock.
   */
  void AttachSLAMNode(std::shared_ptr<SlamWrapperNode> dslam_node);

  // ROS-to-ORB-SLAM3 processing durations in milliseconds.
  vector<double> to_orb_kf_processing_ms_;
  vector<double> to_orb_kf_conversion_ms_;
  vector<double> to_orb_mp_conversion_ms_;
  vector<double> post_load_kf_ms_;
  vector<double> post_load_mp_ms_;
  vector<double> inject_mp_ms_;
  vector<double> inject_kf_ms_;
  vector<double> prepare_data_kf_ms_;

  // Tracked KeyFrame and MapPoint counts sampled before processing each
  // message.
  vector<int> total_number_of_kfs_;
  vector<int> total_number_of_mps_;

  // New and updated MapPoint counts for each processed message.
  vector<int> number_of_new_mps_;
  vector<int> number_of_updated_mps_;

  // ROS node-clock timestamps in seconds.
  vector<double> start_timestamps_;

protected:
  /**
   * @brief Checks whether a full KeyFrame message is queued.
   * @return True if at least one full message is queued.
   */
  bool CheckNewKeyFrames();

  /**
   * @brief Checks whether a KeyFrame update is queued.
   * @return True if at least one update is queued.
   */
  bool CheckNewKeyFrameUpdates();

  /**
   * @brief Converts and applies the next eligible full KeyFrame message.
   */
  void ProcessNewKeyFrame();

  /**
   * @brief Converts and applies the next eligible KeyFrame delta and its
   *     bundled MapPoints.
   */
  void ProcessNewKeyFrameUpdate();

  // Full representations and deltas are kept in separate queues.
  std::list<orbslam3_interfaces::msg::KeyFrame::SharedPtr> ros_new_kf_queue_;
  std::list<orbslam3_interfaces::msg::KeyFrameUpdate::SharedPtr>
      ros_updated_kf_queue_;
  std::map<unsigned long int,
           orbslam3_interfaces::msg::KeyFrameUpdate::SharedPtr>
      ros_updated_kf_queue_by_id_;
  std::mutex new_ros_kf_mutex_;

  /**
   * @brief Checks whether a finish request has been made.
   * @return True if RequestFinish() has been called.
   */
  bool CheckFinish();

  /**
   * @brief Marks the subscriber worker as finished.
   */
  void SetFinish();

  bool is_finish_requested_;
  bool is_finished_;
  std::mutex finish_mutex_;

private:
  // ORB-SLAM3 components used to reconstruct and apply incoming messages.
  ORB_SLAM3::System *orb_slam_system_;
  ORB_SLAM3::Tracking *orb_slam_tracker_;
  ORB_SLAM3::LocalMapping *orb_slam_local_mapping_;
  ORB_SLAM3::LoopClosing *orb_slam_loop_closing_;
  ORB_SLAM3::Atlas *orb_slam_atlas_;
  ORB_SLAM3::KeyFrameDatabase *orb_slam_kf_db_;

  std::shared_ptr<Observer> dslam_observer_;
  std::shared_ptr<SlamWrapperNode> dslam_node_;
};
