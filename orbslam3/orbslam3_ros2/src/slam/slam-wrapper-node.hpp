#pragma once

// ROS 2 messages and node APIs.
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/int32.hpp"
#include "std_msgs/msg/int64.hpp"

// ORB-SLAM3 distributor messages.
#include "orbslam3_interfaces/msg/atlas.hpp"
#include "orbslam3_interfaces/msg/bool.hpp"
#include "orbslam3_interfaces/msg/int64.hpp"
#include "orbslam3_interfaces/msg/key_frame.hpp"
#include "orbslam3_interfaces/msg/map.hpp"
#include "orbslam3_interfaces/msg/map_point.hpp"

// OMNeT++ scheduler messages.
#include "omnetpp_interfaces/msg/scheduler_msg.hpp"

// Utilities and image conversion.
#include "utility.hpp"
#include <cv_bridge/cv_bridge.h>
#include <mutex>

// ORB-SLAM3 system API.
#include "System.h"

class Observer;
class System;
class MapHandler;
class KeyFramePublisher;
class KeyFrameSubscriber;

/**
 * @brief Bridges ORB-SLAM3 distributor events and ROS 2 messages.
 *
 * Publishes local-map, Atlas, KeyFrame, and control messages, and queues
 * incoming messages through the distributor components.
 */
class SlamWrapperNode : public rclcpp::Node {
public:
  /**
   * @brief Creates the wrapper node and connects the distributor components.
   * @param orb_slam_system ORB-SLAM3 system served by this node.
   * @param distribution_system Distributor system providing message handlers.
   * @param subscribe_to_slam Whether to create ROS subscriptions.
   * @param save_path Directory used for saved results.
   * @param result_filename Name of the trajectory result file.
   * @param node_options ROS 2 node options.
   * @param omnetpp_enabled Whether OMNeT++ scheduler integration is enabled.
   */
  SlamWrapperNode(
      ORB_SLAM3::System *orb_slam_system,
      std::shared_ptr<System> distribution_system, bool subscribe_to_slam,
      const std::string save_path = "./",
      const std::string result_filename = "KeyFrameTrajectory.txt",
      rclcpp::NodeOptions node_options = rclcpp::NodeOptions(),
      bool omnetpp_enabled = false);

  /**
   * @brief Destroys the wrapper node.
   */
  ~SlamWrapperNode();

  /**
   * @brief Publishes a full KeyFrame to its target module.
   * @param ros_key_frame KeyFrame message to publish.
   * @param target_module_id Target module (2 for local mapping, 3 for loop
   *     closing).
   */
  void
  publishKeyFrame(
      const orbslam3_interfaces::msg::KeyFrame::SharedPtr ros_key_frame,
      unsigned int target_module_id = 2);

  /**
   * @brief Publishes a KeyFrame update message.
   * @param ros_key_frame_update KeyFrame update to publish.
   * @note Currently unused.
   */
  void publishKeyFrame(
      orbslam3_interfaces::msg::KeyFrameUpdate ros_key_frame_update);

  /**
   * @brief Publishes a local-map message.
   * @param ros_map Map message to publish.
   */
  void publishMap(const orbslam3_interfaces::msg::Map::SharedPtr ros_map);

  /**
   * @brief Publishes a MapPoint message.
   * @param orb_slam_map_point MapPoint to publish.
   * @note No implementation is currently provided.
   */
  void publishMapPoint(ORB_SLAM3::MapPoint *orb_slam_map_point);

  /**
   * @brief Publishes an Atlas batch.
   * @param ros_atlas Atlas message to publish.
   */
  void
  publishAtlas(const orbslam3_interfaces::msg::Atlas::SharedPtr &ros_atlas);

  /**
   * @brief Publishes a request to reset the active Map.
   * @param map_id ID of the Map to reset.
   */
  void publishResetActiveMap(unsigned long int map_id);

  /**
   * @brief Publishes a local-mapping reset request.
   */
  void publishLMResetRequested();

  /**
   * @brief Publishes the local-mapping busy state.
   * @param is_busy Whether local mapping is busy.
   */
  void publishLMIsBusy(const bool is_busy);

  /**
   * @brief Publishes a bundle-adjustment interrupt request.
   * @param is_ba_interrupted Whether bundle adjustment should be interrupted.
   */
  void publishInterruptBA(const bool is_ba_interrupted);

  /**
   * @brief Publishes a request to shut down the ROS node.
   */
  void publishEndMsg();

  /**
   * @brief Publishes the local-mapping stop state.
   * @param should_stop Whether local mapping should stop.
   */
  void publishStopLM(const bool should_stop);

  /**
   * @brief Creates publishers for this worker's module role.
   */
  void CreatePublishers();

  /**
   * @brief Creates subscriptions for this worker's module role.
   */
  void CreateSubscribers();

  // Message transit latencies, in milliseconds.
  vector<double> key_frame_latency_ms_;
  vector<double> map_latency_ms_;
  vector<double> atlas_latency_ms_;

  // Serialized message sizes, in bytes.
  vector<size_t> key_frame_message_sizes_bytes_;
  vector<size_t> map_message_sizes_bytes_;
  vector<size_t> atlas_message_sizes_bytes_;

protected:
  // Shared distributor state and message handlers.
  std::shared_ptr<System> dslam_distribution_system_;
  std::shared_ptr<Observer> dslam_observer_;
  MapHandler *dslam_map_handler_;
  KeyFramePublisher *dslam_kf_publisher_;
  KeyFrameSubscriber *dslam_kf_subscriber_;

private:
  std::string save_path_;
  std::string result_filename_;

  // ORB-SLAM3 components used by message callbacks.
  ORB_SLAM3::System *orb_slam_system_;
  ORB_SLAM3::Tracking *orb_slam_tracker_;
  ORB_SLAM3::LocalMapping *orb_slam_local_mapping_;
  ORB_SLAM3::LoopClosing *orb_slam_loop_closing_;
  ORB_SLAM3::Atlas *orb_slam_atlas_;
  ORB_SLAM3::KeyFrameDatabase *orb_slam_kf_db_;

  // Callbacks that queue incoming SLAM data.
  /**
   * @brief Handles an incoming full KeyFrame.
   * @param ros_key_frame Received KeyFrame message.
   */
  void GrabKeyFrame(
      const orbslam3_interfaces::msg::KeyFrame::SharedPtr ros_key_frame);

  /**
   * @brief Handles an incoming KeyFrame update.
   * @param ros_key_frame_update Received KeyFrame update.
   */
  void GrabKeyFrameUpdate(
      orbslam3_interfaces::msg::KeyFrameUpdate::SharedPtr ros_key_frame_update);

  /**
   * @brief Handles an incoming local Map.
   * @param ros_map Received Map message.
   */
  void GrabMap(const orbslam3_interfaces::msg::Map::SharedPtr ros_map);

  /**
   * @brief Handles an incoming MapPoint.
   * @param ros_map_point Received MapPoint message.
   * @note No implementation is currently provided.
   */
  void GrabMapPoint(
      const orbslam3_interfaces::msg::MapPoint::SharedPtr ros_map_point);

  /**
   * @brief Handles an incoming Atlas batch.
   * @param ros_atlas Received Atlas message.
   */
  void GrabAtlas(const orbslam3_interfaces::msg::Atlas::SharedPtr ros_atlas);

  /**
   * @brief Handles an incoming bundle-adjustment interrupt request.
   * @param msg Received interrupt request.
   */
  void GrabInterruptBA(const orbslam3_interfaces::msg::Bool::SharedPtr msg);

  /**
   * @brief Handles an incoming local-mapping busy state.
   * @param msg Received local-mapping state.
   */
  void GrabLMBusy(const orbslam3_interfaces::msg::Bool::SharedPtr msg);

  /**
   * @brief Handles a local-mapping reset request.
   * @param msg Received reset request.
   */
  void GrabLMResetRequested(const std_msgs::msg::Bool::SharedPtr msg);

  /**
   * @brief Handles a request to reset the active Map.
   * @param msg Received active-Map reset request.
   */
  void GrabResetActiveMap(
      const orbslam3_interfaces::msg::Int64::SharedPtr msg);

  /**
   * @brief Registers a worker announced on the worker topic.
   * @param msg Received worker module ID.
   */
  void workerCallback(std_msgs::msg::Int32::SharedPtr msg);

  /**
   * @brief Shuts down ROS after receiving the destroy message.
   * @param msg Received destroy message.
   */
  void endCallback(std_msgs::msg::Bool::SharedPtr msg);

  /**
   * @brief Handles a request to stop or resume local mapping.
   * @param msg Received local-mapping stop state.
   */
  void stopLMCallback(orbslam3_interfaces::msg::Bool::SharedPtr msg);

  // Mutually exclusive callback groups that let independent modality
  // subscriptions (KeyFrame, local Map, global Atlas) run concurrently under
  // a MultiThreadedExecutor, while still serializing callbacks within each
  // modality. Cross-cutting control topics (reset, stop, worker, destroy,
  // OMNeT++) are left in the node's default callback group because they
  // touch shared state across modalities and must not run concurrently with
  // themselves or be assumed safe to overlap with modality callbacks.
  rclcpp::CallbackGroup::SharedPtr key_frame_callback_group_;
  rclcpp::CallbackGroup::SharedPtr local_map_callback_group_;
  rclcpp::CallbackGroup::SharedPtr global_map_callback_group_;

  // Publishers
  rclcpp::Publisher<orbslam3_interfaces::msg::KeyFrame>::SharedPtr
      key_frame_lm_publisher_;
  rclcpp::Publisher<orbslam3_interfaces::msg::KeyFrame>::SharedPtr
      key_frame_lc_publisher_;
  rclcpp::Publisher<orbslam3_interfaces::msg::KeyFrameUpdate>::SharedPtr
      key_frame_update_publisher_;
  rclcpp::Publisher<orbslam3_interfaces::msg::Map>::SharedPtr map_publisher_;
  rclcpp::Publisher<orbslam3_interfaces::msg::MapPoint>::SharedPtr
      map_point_publisher_;
  rclcpp::Publisher<orbslam3_interfaces::msg::Atlas>::SharedPtr
      atlas_lc_publisher_;
  rclcpp::Publisher<orbslam3_interfaces::msg::Atlas>::SharedPtr
      atlas_merge_publisher_;

  rclcpp::Publisher<orbslam3_interfaces::msg::Bool>::SharedPtr
      lm_interrupt_ba_publisher_;
  rclcpp::Publisher<orbslam3_interfaces::msg::Bool>::SharedPtr
      lm_active_publisher_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr
      lm_reset_requested_publisher_;
  rclcpp::Publisher<orbslam3_interfaces::msg::Int64>::SharedPtr
      sys_reset_active_map_publisher_;

  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr end_publisher_;
  rclcpp::Publisher<orbslam3_interfaces::msg::Bool>::SharedPtr
      stop_lm_publisher_;
  rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr worker_publisher_;

  // Subscribers
  rclcpp::Subscription<orbslam3_interfaces::msg::KeyFrame>::SharedPtr
      key_frame_lm_subscriber_;
  rclcpp::Subscription<orbslam3_interfaces::msg::KeyFrame>::SharedPtr
      key_frame_lc_subscriber_;
  rclcpp::Subscription<orbslam3_interfaces::msg::KeyFrameUpdate>::SharedPtr
      key_frame_update_subscriber_;
  rclcpp::Subscription<orbslam3_interfaces::msg::Map>::SharedPtr
      map_subscriber_;
  rclcpp::Subscription<orbslam3_interfaces::msg::MapPoint>::SharedPtr
      map_point_subscriber_;
  rclcpp::Subscription<orbslam3_interfaces::msg::Atlas>::SharedPtr
      atlas_lc_subscriber_;
  rclcpp::Subscription<orbslam3_interfaces::msg::Atlas>::SharedPtr
      atlas_merge_subscriber_;

  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr
      lm_reset_requested_subscriber_;
  rclcpp::Subscription<orbslam3_interfaces::msg::Bool>::SharedPtr
      lm_active_subscriber_;
  rclcpp::Subscription<orbslam3_interfaces::msg::Bool>::SharedPtr
      lm_interrupt_ba_subscriber_;
  rclcpp::Subscription<orbslam3_interfaces::msg::Int64>::SharedPtr
      system_reset_active_map_subscriber_;

  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr worker_subscriber_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr end_subscriber_;
  rclcpp::Subscription<orbslam3_interfaces::msg::Bool>::SharedPtr
      stop_lm_subscriber_;

  // Omnettpp related
  rclcpp::Publisher<omnetpp_interfaces::msg::SchedulerMsg>::SharedPtr
      omnetpp_publisher_;
  rclcpp::Subscription<omnetpp_interfaces::msg::SchedulerMsg>::SharedPtr
      omnetpp_subscriber_;

  /**
   * @brief Handles scheduler metadata from OMNeT++.
   * @param scheduler_message Received scheduling metadata.
   */
  void omnetppCallback(
      omnetpp_interfaces::msg::SchedulerMsg::SharedPtr scheduler_message);
  bool is_omnet_sim_enabled_;

  /**
   * @brief Publishes OMNeT++ scheduling metadata for an outgoing message.
   * @param data_type Message category.
   * @param omnet_id OMNeT++ message identifier.
   * @param sender Sending worker.
   * @param receivers Workers receiving the message.
   * @param serialized_size_bytes Serialized message size in bytes.
   */
  void publish_metadata_message(
      const std::string &data_type, const std::string &omnet_id,
      const std::string &sender, const std::vector<std::string> &receivers,
      const int &serialized_size_bytes);
};
