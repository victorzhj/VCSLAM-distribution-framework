#include "../Distributor/KeyFramePublisher.hpp"
#include "../Distributor/KeyFrameSubscriber.hpp"
#include "../Distributor/MapHandler.hpp"
#include "../Distributor/Observer.hpp"
#include "../Distributor/System.hpp"
#include "rclcpp/subscription_options.hpp"
#include "slam-wrapper-node.hpp"

#include <cstdlib>
#include <rmw/qos_profiles.h>
#include <stdlib.h>

#include <boost/archive/text_iarchive.hpp>
#include <boost/archive/text_oarchive.hpp>

bool loop_closure_in_progress = false;
std::string system_id = "";
long int map_publish_counter = 0;
long int atlas_publish_counter = 0;
std::vector<std::string> key_frames_from_omnet = std::vector<std::string>();
std::map<std::string, std::string> slam_to_omnet_mapping = {
    {"TR", "client0"}, {"LM", "client1"}, {"LC", "client2"}};

SlamWrapperNode::SlamWrapperNode(
    ORB_SLAM3::System *orb_slam_system,
    std::shared_ptr<System> distribution_system, bool subscribe_to_slam,
    const std::string save_path, const std::string result_filename,
    rclcpp::NodeOptions node_options, bool omnetpp_enabled)
    : Node("SlamWrapperNode", node_options) {
  char *system_id_environment = std::getenv("SLAM_SYSTEM_ID");
  system_id = system_id_environment;

  RCLCPP_INFO_STREAM(this->get_logger(),
                     "Initializing SLAM Wrapper Node. System ID=" << system_id);

  save_path_ = save_path;
  result_filename_ = result_filename;

  // Cache the distributor components used by subscriptions and callbacks.
  dslam_distribution_system_ = distribution_system;
  dslam_observer_ = distribution_system->GetObserver();
  dslam_map_handler_ = distribution_system->GetMapHandler();
  dslam_kf_publisher_ = distribution_system->GetKeyFramePublisher();
  dslam_kf_subscriber_ = distribution_system->GetKeyFrameSubscriber();

  // Use the ROS clock as the global simulation start time.
  std::chrono::system_clock::time_point global_start_time(
      std::chrono::nanoseconds(this->now().nanoseconds()));
  dslam_distribution_system_->UpdateGlobalStartTime(global_start_time);

  // Cache ORB-SLAM3 components used to apply incoming messages.
  orb_slam_system_ = orb_slam_system;
  orb_slam_tracker_ = orb_slam_system_->GetTrackerPtr();
  orb_slam_local_mapping_ = orb_slam_system_->GetMapperPtr();
  orb_slam_loop_closing_ = orb_slam_system_->GetLoopClosingPtr();
  orb_slam_atlas_ = orb_slam_system_->GetAtlas();
  orb_slam_kf_db_ = orb_slam_system_->GetKeyFrameDatabase();

  orb_slam_local_mapping_->AllowLocalMapping(true);

  is_omnet_sim_enabled_ = omnetpp_enabled;

  CreatePublishers();

  /* Init subscribers */
  if (subscribe_to_slam) {
    CreateSubscribers();
  }

  int task_module_id = 0;
  if (system_id == "TR") {
    RCLCPP_INFO(this->get_logger(), " °Main responsibility: Tracking");
    task_module_id = 1;
  } else if (system_id == "LM") {
    RCLCPP_INFO(this->get_logger(), " °Main responsibility: Local Mapping");
    task_module_id = 2;
  } else if (system_id == "LC") {
    RCLCPP_INFO(this->get_logger(), " °Main responsibility: Loop Closing");
    task_module_id = 3;
  } else {
    RCLCPP_INFO(this->get_logger(), " °Main responsibility: Idle");
    task_module_id = 0;
  }

  std_msgs::msg::Int32 worker_message;
  worker_message.data = task_module_id;

  worker_publisher_->publish(worker_message);
}

SlamWrapperNode::~SlamWrapperNode() {

  RCLCPP_FATAL(this->get_logger(), "Destroying SlamWrapperNode...");
}

/* Publish functions */

/* OBJECT PUBLISHERS */

/*        KeyFrame        */
void SlamWrapperNode::publishKeyFrame(
    const orbslam3_interfaces::msg::KeyFrame::SharedPtr ros_key_frame,
    unsigned int target_module_id) {
  if (is_omnet_sim_enabled_) {
    // Send scheduling metadata separately from the KeyFrame payload.
    std::vector<std::string> receivers;
    if (target_module_id == 2) {
      receivers = {slam_to_omnet_mapping["LM"]};
    } else if (target_module_id == 3) {
      receivers = {slam_to_omnet_mapping["LC"]};
    }
    const std::string omnet_id =
        std::to_string(ros_key_frame->mn_id) + "," +
        std::to_string(ros_key_frame->mn_frame_id);
    const std::string sender = slam_to_omnet_mapping[system_id];
    const size_t serialized_size_bytes =
        Utility::calculate_serialized_length(*ros_key_frame);

    ros_key_frame->omnet_id = omnet_id;
    ros_key_frame->send_time = this->now().seconds();

    publish_metadata_message("NewKF", omnet_id, sender, receivers,
                             serialized_size_bytes);
  }

  std_msgs::msg::Header header;
  header.stamp = this->now();
  ros_key_frame->header = header;

  if (target_module_id == 3)
    key_frame_lc_publisher_->publish(*ros_key_frame);
  else if (target_module_id == 2)
    key_frame_lm_publisher_->publish(*ros_key_frame);

  RCLCPP_DEBUG(
      this->get_logger(),
      "Publishing a new KeyFrame with id: %d. Stats: #MPs=%d, Map ID=%d",
      ros_key_frame->mn_id, ros_key_frame->mvp_map_points.size(),
      ros_key_frame->mp_map_id);
}

void SlamWrapperNode::publishKeyFrame(
    orbslam3_interfaces::msg::KeyFrameUpdate ros_key_frame_update) {
  std_msgs::msg::Header header;
  header.stamp = this->now();
  ros_key_frame_update.header = header;

  key_frame_update_publisher_->publish(ros_key_frame_update);

  RCLCPP_DEBUG(
      this->get_logger(),
      "Publishing KeyFrame Uådate with id: %d. Stats: #MPs=%d, Map ID=%d",
      ros_key_frame_update.mn_id, ros_key_frame_update.mvp_map_points.size(),
      ros_key_frame_update.mp_map_id);
  exit(0);
}

/*        Atlas        */
void SlamWrapperNode::publishAtlas(
    const orbslam3_interfaces::msg::Atlas::SharedPtr &ros_atlas) {

  std_msgs::msg::Header header;
  header.stamp = this->now();
  ros_atlas->header = header;

  if (is_omnet_sim_enabled_) {
    // Send scheduling metadata separately from the Atlas payload.
    const std::vector<std::string> receivers = {slam_to_omnet_mapping["TR"],
                                                slam_to_omnet_mapping["LM"]};
    const std::string omnet_id =
        ros_atlas->system_id + "," + std::to_string(atlas_publish_counter);
    const std::string sender = slam_to_omnet_mapping[system_id];
    const size_t serialized_size_bytes =
        Utility::calculate_serialized_length(*ros_atlas);

    ros_atlas->omnet_id = omnet_id;

    publish_metadata_message("Atlas", omnet_id, sender, receivers,
                             serialized_size_bytes);
    atlas_publish_counter++;
  }

  if (ros_atlas->mb_map_merge)
    atlas_merge_publisher_->publish(*ros_atlas);
  else if (ros_atlas->mb_loop_closer)
    atlas_lc_publisher_->publish(*ros_atlas);

  RCLCPP_DEBUG(this->get_logger(),
               "Publishing Atlas after Merge=%d or LoopClosure=%d, #KFs=%d",
               ros_atlas->mb_map_merge, ros_atlas->mb_loop_closer,
               ros_atlas->mp_current_map.msp_keyframes.size());
  RCLCPP_DEBUG(
      this->get_logger(),
      "Map Stats : #updated KFs=%d, #updated MPs=%d, #del KFs=%d, #del MPs=%d",
      ros_atlas->mp_current_map.msp_keyframes.size(),
      ros_atlas->mp_current_map.msp_map_points.size(),
      ros_atlas->mp_current_map.mvp_erased_keyframe_ids.size(),
      ros_atlas->mp_current_map.mvp_erased_mappoint_ids.size());
}

/*        Map        */
void SlamWrapperNode::publishMap(
    const orbslam3_interfaces::msg::Map::SharedPtr ros_map) {

  std_msgs::msg::Header header;
  header.stamp = this->now();
  ros_map->header = header;

  if (is_omnet_sim_enabled_) {
    // Send scheduling metadata separately from the Map payload.
    const std::vector<std::string> receivers = {slam_to_omnet_mapping["TR"],
                                                slam_to_omnet_mapping["LC"]};
    const std::string omnet_id =
        std::to_string(ros_map->mn_id) + "," +
        std::to_string(map_publish_counter);
    const std::string sender = slam_to_omnet_mapping[system_id];
    const size_t serialized_size_bytes =
        Utility::calculate_serialized_length(*ros_map);

    ros_map->omnet_id = omnet_id;
    ros_map->send_time = this->now().seconds();

    publish_metadata_message("Map", omnet_id, sender, receivers,
                             serialized_size_bytes);
    map_publish_counter++;
  }

  map_publisher_->publish(*ros_map);

  RCLCPP_DEBUG(this->get_logger(), "Publishing a new map with id: %d",
               ros_map->mn_id);
  RCLCPP_DEBUG(
      this->get_logger(),
      "Map Stats : #updated KFs=%d, #updated MPs=%d, #del KFs=%d, #del MPs=%d",
      ros_map->msp_keyframes.size(), ros_map->msp_map_points.size(),
      ros_map->mvp_erased_keyframe_ids.size(),
      ros_map->mvp_erased_mappoint_ids.size());
}

/*        Local Mapping - Active        */
void SlamWrapperNode::publishLMIsBusy(const bool is_busy) {
  RCLCPP_DEBUG(this->get_logger(),
               "Publishing Local Mapping Activity change=%d", is_busy);
  orbslam3_interfaces::msg::Bool msg = orbslam3_interfaces::msg::Bool();

  msg.system_id = std::getenv("SLAM_SYSTEM_ID");
  msg.data = is_busy;

  if (orb_slam_atlas_->GetCurrentMap()->GetAllKeyFrames().size() > 5)
    lm_active_publisher_->publish(msg);
}

/*        Local Mapping - Interrupt BA        */
void SlamWrapperNode::publishInterruptBA(const bool is_ba_interrupted) {
  orbslam3_interfaces::msg::Bool msg = orbslam3_interfaces::msg::Bool();

  msg.system_id = std::getenv("SLAM_SYSTEM_ID");
  msg.data = is_ba_interrupted;

  lm_interrupt_ba_publisher_->publish(msg);
  RCLCPP_DEBUG(this->get_logger(), "Publish to Interrupt BA");
  orb_slam_local_mapping_->SetAcceptKeyFrames(true);
}

/*        Local Mapping - Reset Requested        */
void SlamWrapperNode::publishLMResetRequested() {
  RCLCPP_DEBUG(this->get_logger(),
               "Publishing Local Mapping Reset Requested=true");
  std_msgs::msg::Bool msg = std_msgs::msg::Bool();
  msg.data = true;

  lm_reset_requested_publisher_->publish(msg);
}

void SlamWrapperNode::publishResetActiveMap(unsigned long int map_id) {
  RCLCPP_DEBUG(this->get_logger(), "Publishing Reset Active map, id=%d",
               map_id);
  orbslam3_interfaces::msg::Int64 msg = orbslam3_interfaces::msg::Int64();
  msg.system_id = std::getenv("SLAM_SYSTEM_ID");
  msg.data = static_cast<long int>(map_id);

  std_msgs::msg::Header header;
  header.stamp = this->now();
  msg.header = header;

  dslam_observer_->UpdateLastResetTime();
  dslam_map_handler_->ResetQueue();
  dslam_kf_subscriber_->ResetQueue(true);
  dslam_kf_publisher_->ResetQueue();

  sys_reset_active_map_publisher_->publish(msg);
}

/* OBJECT SUBSCRIPTION CALLBACKS */

/*        KeyFrame        */
void SlamWrapperNode::GrabKeyFrame(
    const orbslam3_interfaces::msg::KeyFrame::SharedPtr ros_key_frame) {

  if ((ros_key_frame->system_id == std::getenv("SLAM_SYSTEM_ID")))
    return;

  if (orb_slam_local_mapping_->isStopped()) {
    dslam_observer_->EraseKeyFrame(ros_key_frame->mn_id);
    return;
  }

  if (!is_omnet_sim_enabled_) {
    rclcpp::Time message_time = ros_key_frame->header.stamp;
    std::chrono::system_clock::time_point message_sent_at(
        std::chrono::nanoseconds(message_time.nanoseconds()));
    std::chrono::system_clock::time_point message_received_at(
        std::chrono::nanoseconds(this->now().nanoseconds()));
    double latency_ms =
        std::chrono::duration_cast<std::chrono::duration<double, std::milli>>(
            message_received_at - message_sent_at)
            .count();
    key_frame_latency_ms_.push_back(latency_ms);

    if (orb_slam_atlas_->GetCurrentMap()->KeyFramesInMap() > 10) {
      dslam_kf_subscriber_->InsertNewKeyFrame(ros_key_frame);

      if (dslam_observer_->GetTaskModule() == 2)
        publishKeyFrame(ros_key_frame, 3);
    } else if (orb_slam_atlas_->GetCurrentMap()->KeyFramesInMap() <= 10) {

      dslam_kf_subscriber_->InsertNewKeyFrame(ros_key_frame);
      if (dslam_observer_->GetTaskModule() == 2)
        publishKeyFrame(ros_key_frame, 3);
    }
  } else {
    RCLCPP_DEBUG(this->get_logger(),
                 "Got a new keyframe, id: %d, for a map: %d",
                 ros_key_frame->mn_id,
                 ros_key_frame->mp_map_id);

    dslam_kf_subscriber_->InsertNewKeyFrame(ros_key_frame);
  }
}

void SlamWrapperNode::GrabKeyFrameUpdate(
    orbslam3_interfaces::msg::KeyFrameUpdate::SharedPtr ros_key_frame_update) {

  if (ros_key_frame_update->system_id == std::getenv("SLAM_SYSTEM_ID"))
    return;

  rclcpp::Time message_time = ros_key_frame_update->header.stamp;
  std::chrono::system_clock::time_point message_sent_at(
      std::chrono::nanoseconds(message_time.nanoseconds()));
  std::chrono::system_clock::time_point message_received_at(
      std::chrono::nanoseconds(this->now().nanoseconds()));
  double latency_ms =
      std::chrono::duration_cast<std::chrono::duration<double, std::milli>>(
          message_received_at - message_sent_at)
          .count();
  key_frame_latency_ms_.push_back(latency_ms);

  RCLCPP_DEBUG(this->get_logger(), "Got a new keyframe, id: %d, for a map: %d",
               ros_key_frame_update->mn_id, ros_key_frame_update->mp_map_id);
  dslam_kf_subscriber_->InsertNewKeyFrame(ros_key_frame_update);
}

/*        Atlas        */
void SlamWrapperNode::GrabAtlas(
    const orbslam3_interfaces::msg::Atlas::SharedPtr ros_atlas) {
  if (ros_atlas->system_id == std::getenv("SLAM_SYSTEM_ID"))
    return;

  if (!is_omnet_sim_enabled_) {
    rclcpp::Time message_time = ros_atlas->header.stamp;
    std::chrono::system_clock::time_point message_sent_at(
        std::chrono::nanoseconds(message_time.nanoseconds()));
    std::chrono::system_clock::time_point message_received_at(
        std::chrono::nanoseconds(this->now().nanoseconds()));
    double latency_ms =
        std::chrono::duration_cast<std::chrono::duration<double, std::milli>>(
            message_received_at - message_sent_at)
            .count();
    atlas_latency_ms_.push_back(latency_ms);
    RCLCPP_DEBUG(this->get_logger(),
                 "Got Atlas Update, merge=%d, closure=%d, latency=%f",
                 ros_atlas->mb_map_merge, ros_atlas->mb_loop_closer,
                 latency_ms);
  } else {
    RCLCPP_DEBUG(this->get_logger(), "Got Atlas Update, merge=%d, closure=%d",
                 ros_atlas->mb_map_merge, ros_atlas->mb_loop_closer);
  }

  if (ros_atlas->mb_last_batch)
    loop_closure_in_progress = false;

  dslam_map_handler_->InsertNewSubGlobalMap(ros_atlas);
}

/*        Map        */
void SlamWrapperNode::GrabMap(
    const orbslam3_interfaces::msg::Map::SharedPtr ros_map) {
  if ((ros_map->system_id == std::getenv("SLAM_SYSTEM_ID")))
    return;
  if (orb_slam_local_mapping_->isStopped())
    return;

  if (!is_omnet_sim_enabled_) {
    rclcpp::Time message_time = ros_map->header.stamp;
    std::chrono::system_clock::time_point message_sent_at(
        std::chrono::nanoseconds(message_time.nanoseconds()));
    std::chrono::system_clock::time_point message_received_at(
        std::chrono::nanoseconds(this->now().nanoseconds()));
    double latency_ms =
        std::chrono::duration_cast<std::chrono::duration<double, std::milli>>(
            message_received_at - message_sent_at)
            .count();

    setprecision(5);
    RCLCPP_DEBUG(this->get_logger(),
                 "Got an update for a map, id=%d, from module=%d. Stats: "
                 "#KFs=%d, #MPs=%d, #Erased KFs=%d, #Erased MPs=%d, latency=%f",
                 ros_map->mn_id, ros_map->from_module_id,
                 ros_map->msp_keyframes.size(), ros_map->msp_map_points.size(),
                 ros_map->mvp_erased_keyframe_ids.size(),
                 ros_map->mvp_erased_mappoint_ids.size(), latency_ms);

    map_latency_ms_.push_back(latency_ms);
  } else {
    RCLCPP_DEBUG(this->get_logger(),
                 "Got an update for a map, id=%d, from module=%d. ** Waiting "
                 "metadata from Omnet++ ** Stats: #KFs=%d, #MPs=%d",
                 ros_map->mn_id, ros_map->from_module_id,
                 ros_map->msp_keyframes.size(), ros_map->msp_map_points.size());
  }

  dslam_map_handler_->InsertNewSubLocalMap(ros_map);
}

/*        System Reset Active Map*/
void SlamWrapperNode::GrabResetActiveMap(
    const orbslam3_interfaces::msg::Int64::SharedPtr msg) {

  if (msg->system_id == std::getenv("SLAM_SYSTEM_ID"))
    return;

  dslam_observer_->UpdateLastResetTime();

  orb_slam_loop_closing_->StopGBA();

  dslam_kf_publisher_->ResetQueue();
  dslam_kf_subscriber_->ResetQueue(true);
  dslam_map_handler_->ResetQueue();

  // Stop the loop-closer and clear cached distributor objects before resetting
  // the active map in ORB-SLAM3.
  RCLCPP_DEBUG(this->get_logger(), "Reset requested for Active map id=%d",
               msg->data);

  auto maps_by_id = dslam_observer_->GetAllMaps();
  if (maps_by_id[msg->data]) {
    dslam_observer_->ClearMapPointsFromMap(maps_by_id[msg->data]);
    dslam_observer_->ClearKeyFramesFromMap(maps_by_id[msg->data]);
  }

  if (dslam_observer_->GetTaskModule() == 2)
    orb_slam_tracker_->ResetActiveMap(false, msg->data);
  else
    orb_slam_tracker_->ResetActiveMap(true, msg->data);

  orb_slam_local_mapping_->Release();
  orb_slam_loop_closing_->SetRunning(false);
  orb_slam_local_mapping_->SetAcceptKeyFrames(true);
  if (dslam_observer_->GetTaskModule() == 2)
    publishLMIsBusy(false);
}

/*        LocalMapping reset        */
void SlamWrapperNode::GrabLMResetRequested(
    const std_msgs::msg::Bool::SharedPtr msg) {
  RCLCPP_DEBUG(this->get_logger(), "Reset requested for Local mapping=%d",
               msg->data);

  orb_slam_local_mapping_->RequestReset();

  orb_slam_kf_db_->clear();
  orb_slam_atlas_->clearAtlas();
  orb_slam_atlas_->CreateNewMap();
}

/*        LocalMapping - Active        */
void SlamWrapperNode::GrabLMBusy(
    const orbslam3_interfaces::msg::Bool::SharedPtr msg) {
  if (msg->system_id == std::getenv("SLAM_SYSTEM_ID"))
    return;

  if (msg->data)
    orb_slam_local_mapping_->SetAcceptKeyFrames(false);
  else if (!msg->data && !orb_slam_loop_closing_->CheckIfRunning())
    orb_slam_local_mapping_->SetAcceptKeyFrames(true);
}

/*        Interrupt BA in LocalMapping        */
void SlamWrapperNode::GrabInterruptBA(
    const orbslam3_interfaces::msg::Bool::SharedPtr msg) {
  if (msg->system_id == std::getenv("SLAM_SYSTEM_ID"))
    return;

  if (msg->data) {
    orb_slam_local_mapping_->InterruptBA();
    if (dslam_observer_->GetTaskModule() == 2)
      publishLMIsBusy(false);
  }

  RCLCPP_DEBUG(this->get_logger(), "Received a message to interrupt BA");
}

void SlamWrapperNode::publishEndMsg() {
  RCLCPP_DEBUG(this->get_logger(), "Publishing to /Destroy");
  std_msgs::msg::Bool end_message;
  end_message.data = true;

  end_publisher_->publish(end_message);
}

void SlamWrapperNode::endCallback(std_msgs::msg::Bool::SharedPtr msg) {
  RCLCPP_DEBUG(this->get_logger(), "Received msg from /destroy");
  rclcpp::shutdown();
}

void SlamWrapperNode::workerCallback(std_msgs::msg::Int32::SharedPtr msg) {
  RCLCPP_DEBUG(this->get_logger(),
               "Received msg from /worker, new worker added to the network=%d.",
               msg->data);

  dslam_observer_->AddNewWorker(msg->data);
}

void SlamWrapperNode::publishStopLM(const bool should_stop) {
  orbslam3_interfaces::msg::Bool msg;
  msg.system_id = std::getenv("SLAM_SYSTEM_ID");
  msg.data = should_stop;

  stop_lm_publisher_->publish(msg);
  RCLCPP_DEBUG(this->get_logger(), "Publishing to /LocalMapping/Stop");
}

void SlamWrapperNode::stopLMCallback(
    orbslam3_interfaces::msg::Bool::SharedPtr msg) {

  if (msg->data && msg->system_id == "LC") {
    RCLCPP_DEBUG(
        this->get_logger(),
        "Received msg from /LocalMapping/Stop: Stop LM and empty queues");
    loop_closure_in_progress = true;
    if (msg->system_id != std::getenv("SLAM_SYSTEM_ID")) {
      orb_slam_local_mapping_->RequestStop();
      while (!orb_slam_local_mapping_->isStopped()) {
        usleep(1000);
      }
      orb_slam_local_mapping_->EmptyQueue(); // Process queued KeyFrames.
      orb_slam_local_mapping_->SetAcceptKeyFrames(false);
    }

    orb_slam_loop_closing_->SetRunning(true);
  } else if (msg->system_id != "LC" && !loop_closure_in_progress) {
    if (msg->system_id == std::getenv("SLAM_SYSTEM_ID"))
      return;
  }
}

// Omnetpp related callbacks
void SlamWrapperNode::omnetppCallback(
    omnetpp_interfaces::msg::SchedulerMsg::SharedPtr scheduler_message) {

  RCLCPP_DEBUG_STREAM(this->get_logger(),
                      "Received metadata from Omnet++ for data type="
                          << scheduler_message->data_type
                          << ", for id=" << scheduler_message->msg_id
                          << ", with size=" << scheduler_message->size
                          << ", delay=" << scheduler_message->delay
                          << " at time=" << this->now().seconds());

  // Resolve scheduler IDs to messages retained by the distributor queues.
  if (scheduler_message->data_type == "Map") {
    auto ros_map =
        dslam_map_handler_->UpdateMapFromOmnet(scheduler_message->msg_id);
    if (ros_map) {
      rclcpp::Time message_time = ros_map->header.stamp;

      std::chrono::system_clock::time_point message_sent_at(
          std::chrono::nanoseconds(message_time.nanoseconds()));
      std::chrono::system_clock::time_point message_received_at(
          std::chrono::nanoseconds(this->now().nanoseconds()));
      double latency_ms =
          std::chrono::duration_cast<std::chrono::duration<double, std::milli>>(
              message_received_at - message_sent_at)
              .count();
      map_latency_ms_.push_back(latency_ms);

      RCLCPP_DEBUG_STREAM(
          this->get_logger(),
          "Found the Map with ID="
              << scheduler_message->msg_id << ", actual delay=" << latency_ms
              << ", received at time=" << this->now().seconds());
    }

  } else if (scheduler_message->data_type == "NewKF") {
    auto ros_key_frame =
        dslam_kf_subscriber_->UpdateFromOmnet(scheduler_message->msg_id);

    if (ros_key_frame) {
      rclcpp::Time message_time = ros_key_frame->header.stamp;
      std::chrono::system_clock::time_point message_sent_at(
          std::chrono::nanoseconds(message_time.nanoseconds()));
      std::chrono::system_clock::time_point message_received_at(
          std::chrono::nanoseconds(this->now().nanoseconds()));
      double latency_ms =
          std::chrono::duration_cast<std::chrono::duration<double, std::milli>>(
              message_received_at - message_sent_at)
              .count();
      key_frame_latency_ms_.push_back(latency_ms);

      RCLCPP_DEBUG_STREAM(
          this->get_logger(),
          "Found the KF from KeyFrameSubscriber with ID="
              << scheduler_message->msg_id << ", actual delay=" << latency_ms
              << ", received at time=" << this->now().seconds()
              << ", send time=" << ros_key_frame->send_time
              << ", latency="
              << this->now().seconds() - ros_key_frame->send_time);

      if (dslam_observer_->GetTaskModule() == 2)
        publishKeyFrame(ros_key_frame, 3);
    } else {
      RCLCPP_DEBUG_STREAM(
          this->get_logger(),
          "Couldn't find the KF from KeyFrameSubscriber with ID="
              << scheduler_message->msg_id);
    }
  } else if (scheduler_message->data_type == "Atlas") {
    atlas_latency_ms_.push_back(scheduler_message->delay);
    dslam_map_handler_->UpdateFromOmnet(scheduler_message->msg_id,
                                        scheduler_message->data_type);
  }
}

/*    INIT PUBLISHERS    */

void SlamWrapperNode::CreatePublishers() {

  int task_module = dslam_observer_->GetTaskModule();

  rclcpp::QoS map_qos = rclcpp::QoS(rclcpp::KeepLast(10));
  map_qos.reliable();

  rclcpp::QoS key_frame_qos = rclcpp::QoS(rclcpp::KeepLast(10));
  key_frame_qos.reliable();

  rclcpp::QoS atlas_qos = rclcpp::QoS(rclcpp::KeepLast(10));
  atlas_qos.reliable();

  if (task_module == 1) {
    /* KEYFRAME */
    RCLCPP_INFO(this->get_logger(),
                "Creating a publisher for a topic /KeyFrame/LocalMapping");
    key_frame_lm_publisher_ =
        this->create_publisher<orbslam3_interfaces::msg::KeyFrame>(
            "/KeyFrame/LocalMapping", key_frame_qos);

    /* Interrupt LocalMapping */
    RCLCPP_INFO(this->get_logger(),
                "Creating a publisher for a topic /LocalMapping/InterruptBA");
    lm_interrupt_ba_publisher_ =
        this->create_publisher<orbslam3_interfaces::msg::Bool>(
            "/LocalMapping/InterruptBA",
            rclcpp::QoS(10).best_effort().durability_volatile());
  }

  if (task_module == 2) {
    /* KEYFRAME */
    RCLCPP_INFO(this->get_logger(),
                "Creating a publisher for a topic /KeyFrame/LoopClosing");
    key_frame_lc_publisher_ =
        this->create_publisher<orbslam3_interfaces::msg::KeyFrame>(
            "/KeyFrame/LoopClosing", key_frame_qos);
  }

  if (task_module == 2) {
    /* MAP */
    RCLCPP_INFO(this->get_logger(), "Creating a publisher for a topic /Map");
    map_publisher_ =
        this->create_publisher<orbslam3_interfaces::msg::Map>("/Map", map_qos);

    /* LocalMapping Active*/
    RCLCPP_INFO(this->get_logger(),
                "Creating a publisher for a topic /LocalMapping/Busy");
    lm_active_publisher_ =
        this->create_publisher<orbslam3_interfaces::msg::Bool>(
            "/LocalMapping/Busy", rclcpp::QoS(10));
  }

  if (task_module == 3) {
    /* ATLAS */
    RCLCPP_INFO(this->get_logger(),
                "Creating a publisher for a topic /Atlas/LoopClosing");
    atlas_lc_publisher_ =
        this->create_publisher<orbslam3_interfaces::msg::Atlas>(
            "/Atlas/LoopClosing", atlas_qos);
  }

  if (task_module == 3) {
    /* ATLAS */
    RCLCPP_INFO(this->get_logger(),
                "Creating a publisher for a topic /Atlas/MapMerge");
    atlas_merge_publisher_ =
        this->create_publisher<orbslam3_interfaces::msg::Atlas>(
            "/Atlas/MapMerge", atlas_qos);
  }

  /* LocalMapping Active*/
  RCLCPP_INFO(this->get_logger(),
              "Creating a publisher for a topic /LocalMapping/Reset");
  lm_reset_requested_publisher_ = this->create_publisher<std_msgs::msg::Bool>(
      "/LocalMapping/Reset",
      rclcpp::QoS(rclcpp::KeepLast(10), rmw_qos_profile_default));

  /* Reset Active Map (System) */
  RCLCPP_INFO(this->get_logger(),
              "Creating a publisher for a topic /Map/Active/Reset");
  sys_reset_active_map_publisher_ =
      this->create_publisher<orbslam3_interfaces::msg::Int64>(
          "/Map/Reset/Active",
          rclcpp::QoS(rclcpp::KeepLast(10), rmw_qos_profile_default));

  /* Destroy */
  RCLCPP_INFO(this->get_logger(), "Creating a publisher for a topic /destroy");
  end_publisher_ = this->create_publisher<std_msgs::msg::Bool>(
      "/destroy", rclcpp::QoS(rclcpp::KeepLast(10))
                      .reliability(RMW_QOS_POLICY_RELIABILITY_RELIABLE));

  /* Worker */
  RCLCPP_INFO(this->get_logger(), "Creating a publisher for a topic /worker");
  worker_publisher_ = this->create_publisher<std_msgs::msg::Int32>(
      "/worker", rclcpp::QoS(rclcpp::KeepLast(5)).transient_local().reliable());

  /* Stop LM */
  RCLCPP_INFO(this->get_logger(),
              "Creating a publisher for a topic /LocalMapping/Stop");
  stop_lm_publisher_ = this->create_publisher<orbslam3_interfaces::msg::Bool>(
      "/LocalMapping/Stop", 10);

  if (is_omnet_sim_enabled_) {
    RCLCPP_INFO(this->get_logger(),
                "Creating a publisher for omnetpp metadata /omnetpp/to");
    omnetpp_publisher_ =
        this->create_publisher<omnetpp_interfaces::msg::SchedulerMsg>(
            "/omnetpp/to", 100);
  }
}

/*   INIT SUBSCRIBERS   */

void SlamWrapperNode::CreateSubscribers() {

  int task_module = dslam_observer_->GetTaskModule();

  rclcpp::QoS map_qos = rclcpp::QoS(rclcpp::KeepLast(10));
  map_qos.reliable();

  rclcpp::QoS key_frame_qos = rclcpp::QoS(rclcpp::KeepLast(10));
  key_frame_qos.reliable();

  rclcpp::QoS atlas_qos = rclcpp::QoS(rclcpp::KeepLast(10));
  atlas_qos.reliable();

  // Independent mutually exclusive groups per modality: callbacks within a
  // group stay serialized, but callbacks in different groups can run
  // concurrently on a MultiThreadedExecutor.
  key_frame_callback_group_ =
      this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  local_map_callback_group_ =
      this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  global_map_callback_group_ =
      this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

  rclcpp::SubscriptionOptions key_frame_sub_options;
  key_frame_sub_options.callback_group = key_frame_callback_group_;

  rclcpp::SubscriptionOptions local_map_sub_options;
  local_map_sub_options.callback_group = local_map_callback_group_;

  rclcpp::SubscriptionOptions global_map_sub_options;
  global_map_sub_options.callback_group = global_map_callback_group_;

  if (task_module == 2) {
    /* KF */
    RCLCPP_INFO(this->get_logger(),
                "Creating a subscriber for a topic /KeyFrame/LocalMapping");
    key_frame_lm_subscriber_ =
        this->create_subscription<orbslam3_interfaces::msg::KeyFrame>(
            "KeyFrame/LocalMapping", key_frame_qos,
            std::bind(&SlamWrapperNode::GrabKeyFrame, this,
                      std::placeholders::_1),
            key_frame_sub_options);

    /* Interrupt LocalMapping */
    RCLCPP_INFO(this->get_logger(),
                "Creating a subscriber for a topic /LocalMapping/InterruptBA");
    lm_interrupt_ba_subscriber_ =
        this->create_subscription<orbslam3_interfaces::msg::Bool>(
            "/LocalMapping/InterruptBA",
            rclcpp::QoS(10).best_effort().durability_volatile(),
            std::bind(&SlamWrapperNode::GrabInterruptBA, this,
                      std::placeholders::_1),
            local_map_sub_options);
  }

  if (task_module == 3) {
    /* KF */
    RCLCPP_INFO(this->get_logger(),
                "Creating a subscriber for a topic /KeyFrame/LoopClosing");
    key_frame_lc_subscriber_ =
        this->create_subscription<orbslam3_interfaces::msg::KeyFrame>(
            "KeyFrame/LoopClosing", key_frame_qos,
            std::bind(&SlamWrapperNode::GrabKeyFrame, this,
                      std::placeholders::_1),
            key_frame_sub_options);
  }

  if (task_module != 2) {
    /* Map */
    RCLCPP_INFO(this->get_logger(), "Creating a subscriber for a topic /Map");
    map_subscriber_ =
        this->create_subscription<orbslam3_interfaces::msg::Map>(
            "Map", map_qos,
            std::bind(&SlamWrapperNode::GrabMap, this, std::placeholders::_1),
            local_map_sub_options);

    /* LocalMapping active */
    RCLCPP_INFO(this->get_logger(),
                "Creating a subscriber for a topic /LocalMapping/Busy");
    lm_active_subscriber_ =
        this->create_subscription<orbslam3_interfaces::msg::Bool>(
            "LocalMapping/Busy", rclcpp::QoS(10),
            std::bind(&SlamWrapperNode::GrabLMBusy, this,
                      std::placeholders::_1),
            local_map_sub_options);
  }

  if (task_module != 3) {
    /* Atlas */
    RCLCPP_INFO(this->get_logger(),
                "Creating a subscriber for a topic /Atlas/LoopClosing");
    atlas_lc_subscriber_ =
        this->create_subscription<orbslam3_interfaces::msg::Atlas>(
            "Atlas/LoopClosing", atlas_qos,
            std::bind(&SlamWrapperNode::GrabAtlas, this,
                      std::placeholders::_1),
            global_map_sub_options);
  }

  if (task_module != 3) {
    /* Atlas */
    RCLCPP_INFO(this->get_logger(),
                "Creating a subscriber for a topic /Atlas/MapMerge");
    atlas_merge_subscriber_ =
        this->create_subscription<orbslam3_interfaces::msg::Atlas>(
            "Atlas/MapMerge", atlas_qos,
            std::bind(&SlamWrapperNode::GrabAtlas, this,
                      std::placeholders::_1),
            global_map_sub_options);
  }

  /* LocalMapping reset requested */
  RCLCPP_INFO(this->get_logger(),
              "Creating a subscriber for a topic /LocalMapping/Reset");
  lm_reset_requested_subscriber_ =
      this->create_subscription<std_msgs::msg::Bool>(
          "LocalMapping/Reset",
          rclcpp::QoS(rclcpp::KeepLast(10), rmw_qos_profile_default),
          std::bind(&SlamWrapperNode::GrabLMResetRequested, this,
                    std::placeholders::_1));

  /* LocalMapping reset requested */
  RCLCPP_INFO(this->get_logger(),
              "Creating a subscriber for a topic /Map/Reset/Active");
  system_reset_active_map_subscriber_ =
      this->create_subscription<orbslam3_interfaces::msg::Int64>(
          "Map/Reset/Active",
          rclcpp::QoS(rclcpp::KeepLast(10), rmw_qos_profile_default),
          std::bind(&SlamWrapperNode::GrabResetActiveMap, this,
                    std::placeholders::_1));

  /* Destroy node */
  RCLCPP_INFO(this->get_logger(), "Creating a subscriber for a topic /destroy");
  end_subscriber_ = this->create_subscription<std_msgs::msg::Bool>(
      "/destroy",
      rclcpp::QoS(rclcpp::KeepLast(10))
          .reliability(RMW_QOS_POLICY_RELIABILITY_RELIABLE),
      std::bind(&SlamWrapperNode::endCallback, this, std::placeholders::_1));

  /* Worker node */
  rclcpp::QoS worker_qos = rclcpp::QoS(rclcpp::KeepLast(5));
  worker_qos.transient_local();
  worker_qos.reliable();

  RCLCPP_INFO(this->get_logger(), "Creating a subscriber for a topic /worker");
  worker_subscriber_ = this->create_subscription<std_msgs::msg::Int32>(
      "/worker", worker_qos,
      std::bind(&SlamWrapperNode::workerCallback, this, std::placeholders::_1));

  /* Stop LM */
  RCLCPP_INFO(this->get_logger(),
              "Creating a subscriber for a topic /LocalMapping/Stop");
  stop_lm_subscriber_ =
      this->create_subscription<orbslam3_interfaces::msg::Bool>(
          "/LocalMapping/Stop", 10,
          std::bind(&SlamWrapperNode::stopLMCallback, this,
                    std::placeholders::_1));

  // Omnet++ subscriber
  if (is_omnet_sim_enabled_) {
    RCLCPP_INFO_STREAM(this->get_logger(),
                       "Creating a subscriber for a omnet++ metadata /"
                           << system_id << "/omnetpp/from");
    std::string omnet_topic = "/" + system_id + "/omnetpp/from";
    omnetpp_subscriber_ =
        this->create_subscription<omnetpp_interfaces::msg::SchedulerMsg>(
            omnet_topic, 100,
            std::bind(&SlamWrapperNode::omnetppCallback, this,
                      std::placeholders::_1));
  }
}

void SlamWrapperNode::publish_metadata_message(
    const std::string &data_type, const std::string &omnet_id,
    const std::string &sender, const std::vector<std::string> &receivers,
    const int &serialized_size_bytes) {
  omnetpp_interfaces::msg::SchedulerMsg scheduler_message =
      omnetpp_interfaces::msg::SchedulerMsg();

  scheduler_message.sender = sender;
  scheduler_message.receivers = receivers;
  scheduler_message.content = "Test content";
  scheduler_message.data_type = data_type;

  scheduler_message.msg_id = omnet_id;

  scheduler_message.send_time = this->now().seconds();
  scheduler_message.size = serialized_size_bytes;
  scheduler_message.delay = 0;

  RCLCPP_INFO_STREAM(this->get_logger(),
                     "Publishing "
                         << scheduler_message.data_type
                         << " with ID=" << scheduler_message.msg_id
                         << " metadata to omnetpp. size="
                         << scheduler_message.size
                         << " at time=" << scheduler_message.send_time);
  omnetpp_publisher_->publish(scheduler_message);
}
