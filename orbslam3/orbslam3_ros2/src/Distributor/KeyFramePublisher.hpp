#pragma once

#include "../Converter/Converter.hpp"
#include "../Converter/KeyFrameConverter.hpp"
#include "GeometricCamera.h"
#include "KeyFrame.h"
#include "Map.h"
#include "MapPoint.h"
#include "System.h"

#include <mutex>
#include <stdlib.h>

class Observer;
class SlamWrapperNode;

class KeyFramePublisher {
public:
  /**
   * @brief Creates a publisher whose worker has not been started.
   */
  KeyFramePublisher();

  /**
   * @brief Destroys the publisher.
   */
  ~KeyFramePublisher();

  /**
   * @brief Runs the KeyFrame publishing worker loop.
   *
   * Queued KeyFrames are published only when multiple workers are configured
   * and local mapping and loop closing permit processing. Attach the
   * ORB-SLAM3 system, SLAM node, and observer before starting this loop.
   */
  void Run();

  /**
   * @brief Queues a KeyFrame and stages its MapPoint updates for publication.
   *
   * Registers the KeyFrame with the observer if it is not already present,
   * collects the current Map's updated MapPoint IDs, and clears those IDs from
   * the Map before queueing the KeyFrame.
   *
   * @param key_frame KeyFrame to queue.
   */
  void InsertNewKeyFrame(ORB_SLAM3::KeyFrame *key_frame);

  /**
   * @brief Queues a KeyFrame together with explicitly supplied MapPoint IDs.
   *
   * IDs already marked erased in the KeyFrame's Map are not staged for
   * publication.
   *
   * @param key_frame KeyFrame to queue.
   * @param new_map_point_ids IDs of MapPoints changed alongside this KeyFrame.
   */
  void InsertNewKeyFrame(ORB_SLAM3::KeyFrame *key_frame,
                         std::set<std::string> new_map_point_ids);

  /**
   * @brief Gets the number of pending KeyFrames.
   * @return The number of KeyFrames currently in the publisher queue.
   * @note Its only caller is Observer::KeyFramesInQueue(), which currently
   *     has no active callers.
   */
  int KeyFramesInQueue();

  /**
   * @brief Discards queued KeyFrames and clears staged MapPoint IDs.
   *
   * Pending non-null KeyFrames are removed from the ORB-SLAM3 Map, database,
   * and observer registry.
   */
  void ResetQueue();

  /**
   * @brief Requests that the worker loop stop.
   *
   * The request is observed by Run(), which marks the publisher finished when
   * the loop exits.
   */
  void RequestFinish();

  /**
   * @brief Checks whether the worker loop has finished.
   * @return True after Run() exits; false while the worker is running.
   * @note Currently unused; no code queries the worker completion status.
   */
  bool IsFinished();

  /**
   * @brief Attaches the ORB-SLAM3 system and caches its component pointers.
   * @param orb_slam_system System that owns the ORB-SLAM3 components.
   */
  void AttachORBSLAMSystem(ORB_SLAM3::System *orb_slam_system);

  /**
   * @brief Attaches the ROS 2 node used to publish KeyFrame messages.
   * @param dslam_node Node that provides the KeyFrame publishing interface.
   */
  void AttachSLAMNode(std::shared_ptr<SlamWrapperNode> dslam_node);

  /**
   * @brief Attaches the observer used to access distributed SLAM state.
   * @param dslam_observer Observer that tracks distributed KeyFrames and roles.
   */
  void AttachObserver(std::shared_ptr<Observer> dslam_observer);

  // Task module ID assigned to this node.
  int task_module_id_;

  // ORB-to-ROS processing durations are in milliseconds.
  vector<double> pre_save_mp_ms_;
  vector<double> pre_save_kf_ms_;
  vector<double> to_ros_kf_processing_ms_;
  vector<double> to_orb_kf_conversion_ms_;
  // Node-clock start times in seconds.
  vector<double> start_timestamps_;

protected:
  /**
   * @brief Checks whether the KeyFrame queue contains pending work.
   * @return True if at least one KeyFrame is queued.
   */
  bool CheckNewKeyFrames();

  /**
   * @brief Publishes the oldest queued KeyFrame as a full message or delta.
   *
   * Target module 2 receives a full KeyFrame representation; other targets
   * receive a KeyFrameUpdate.
   */
  void ProcessNewKeyFrame();

  std::set<std::string> updated_map_points_;

  std::list<ORB_SLAM3::KeyFrame *> key_frame_queue_;
  std::mutex new_key_frame_mutex_;

  /**
   * @brief Checks whether a finish request has been made.
   * @return True if RequestFinish() has been called.
   */
  bool CheckFinish();

  /**
   * @brief Marks the publisher worker as finished.
   */
  void SetFinish();
  bool is_finish_requested_;
  bool is_finished_;
  std::mutex finish_mutex_;

private:
  // ORB_SLAM3
  ORB_SLAM3::System *orb_slam_system_;
  ORB_SLAM3::Tracking *orb_slam_tracker_;
  ORB_SLAM3::LocalMapping *orb_slam_local_mapping_;
  ORB_SLAM3::LoopClosing *orb_slam_loop_closing_;
  ORB_SLAM3::Atlas *orb_slam_atlas_;
  ORB_SLAM3::KeyFrameDatabase *orb_slam_key_frame_db_;

  std::shared_ptr<SlamWrapperNode> dslam_node_;

  std::shared_ptr<Observer> dslam_observer_;
};
