#include "../slam/slam-wrapper-node.hpp"
#include "./KeyFramePublisher.hpp"
#include "./Observer.hpp"
#include <thread>

KeyFramePublisher::KeyFramePublisher()
    : is_finish_requested_(false), is_finished_(true) {}

KeyFramePublisher::~KeyFramePublisher() {}

void KeyFramePublisher::Run() {
  is_finished_ = false;

  while (1) {
    // Distribution is only active when this node has remote workers.
    if (dslam_observer_->GetWorkerNumber() > 1) {
      // Publish queued KeyFrames while local mapping is active and loop closing
      // is idle.
      if (CheckNewKeyFrames() && !orb_slam_local_mapping_->isStopped() &&
          !orb_slam_loop_closing_->CheckIfRunning()) {
        ProcessNewKeyFrame();
        // Discard queued KeyFrames while local mapping is stopped rather than
        // publishing them during the pause.
      } else if (CheckNewKeyFrames() && orb_slam_local_mapping_->isStopped()) {
        ORB_SLAM3::KeyFrame *orb_slam_kf =
            static_cast<ORB_SLAM3::KeyFrame *>(NULL);
        {
          unique_lock<mutex> lock(new_key_frame_mutex_);
          orb_slam_kf = key_frame_queue_.front();
          key_frame_queue_.pop_front();
        }

        if (orb_slam_kf) {
          orb_slam_kf->SetMbToBeErased(true);
          orb_slam_key_frame_db_->erase(orb_slam_kf);

          if (orb_slam_kf->GetMap()) {
            orb_slam_kf->GetMap()->EraseKeyFrame(orb_slam_kf);
          }

          orb_slam_kf->SetBadFlag();
          dslam_observer_->EraseKeyFrame(orb_slam_kf);
        }
      }

      usleep(1000);
    } else {
      usleep(1000);
    }
    if (CheckFinish())
      break;
  }

  SetFinish();
}

void KeyFramePublisher::ProcessNewKeyFrame() {
  ORB_SLAM3::KeyFrame *orb_slam_kf = static_cast<ORB_SLAM3::KeyFrame *>(NULL);
  {
    // Pop the oldest item while holding the queue lock; serialize it afterward.
    unique_lock<mutex> lock(new_key_frame_mutex_);
    orb_slam_kf = key_frame_queue_.front();
    key_frame_queue_.pop_front();
  }

  // Start timer for full kf processing time
  std::chrono::steady_clock::time_point start_time_to_ros_kf_processing =
      std::chrono::steady_clock::now();
  start_timestamps_.push_back((double)(dslam_node_->now().seconds()));

  // Start time for KF pre save time
  std::chrono::steady_clock::time_point start_time_kf_pre_save =
      std::chrono::steady_clock::now();

  // Prepare ID-based backups for pointer relationships before serialization.
  orb_slam_kf->PreSave();

  // End of KF pre save timer
  std::chrono::steady_clock::time_point end_time_kf_pre_save =
      std::chrono::steady_clock::now();
  double time_kf_pre_save =
      std::chrono::duration_cast<std::chrono::duration<double, std::milli>>(
          end_time_kf_pre_save - start_time_kf_pre_save)
          .count();
  pre_save_kf_ms_.push_back(time_kf_pre_save);

  // Start time for MP pre save time
  std::chrono::steady_clock::time_point start_time_mp_pre_save =
      std::chrono::steady_clock::now();

  // No MapPoint pre-save work is performed in this path; retain the timing
  // sample for the existing performance report.
  std::chrono::steady_clock::time_point end_time_mp_pre_save =
      std::chrono::steady_clock::now();
  double time_mp_pre_save =
      std::chrono::duration_cast<std::chrono::duration<double, std::milli>>(
          end_time_mp_pre_save - start_time_mp_pre_save)
          .count();
  pre_save_mp_ms_.push_back(time_mp_pre_save);

  // Module 2 receives a full representation because it is the KeyFrame
  // creation target; other targets receive updates to an existing KeyFrame.
  if (orb_slam_kf->mnNextTarget == 2) {

    // Start time for orb to ros KF conversion
    std::chrono::steady_clock::time_point start_time_to_ros_kf_conv =
        std::chrono::steady_clock::now();

    // Serialize the full KeyFrame and its staged MapPoint updates.
    orbslam3_interfaces::msg::KeyFrame::SharedPtr ros_kf =
        Converter::KeyFrameConverter::ORBSLAM3KeyFrameToROS(
            orb_slam_kf, updated_map_points_, false);

    // End time for orb to ros KF conversion
    std::chrono::steady_clock::time_point end_time_to_ros_kf_conv =
        std::chrono::steady_clock::now();
    double time_full_kf_conv =
        std::chrono::duration_cast<std::chrono::duration<double, std::milli>>(
            end_time_to_ros_kf_conv - start_time_to_ros_kf_conv)
            .count();
    to_orb_kf_conversion_ms_.push_back(time_full_kf_conv);

    {
      unique_lock<mutex>(new_key_frame_mutex_);
      // Do not attach these staged IDs to a later KeyFrame message.
      updated_map_points_.clear();
    }

    // The target is only needed to choose this publication path.
    orb_slam_kf->mnNextTarget = 0;

    // Identify the module that created this message.
    ros_kf->from_module_id = dslam_observer_->GetTaskModule();

    // Hand the serialized KeyFrame to the ROS 2 communication layer.
    dslam_node_->publishKeyFrame(ros_kf);

    // End time for full kf processing
    std::chrono::steady_clock::time_point end_time_to_ros_kf_processing =
        std::chrono::steady_clock::now();
    double time_full_kf_processing =
        std::chrono::duration_cast<std::chrono::duration<double, std::milli>>(
            end_time_to_ros_kf_processing - start_time_to_ros_kf_processing)
            .count();
    to_ros_kf_processing_ms_.push_back(time_full_kf_processing);
  } else {

    // Start time of kf update conversion
    std::chrono::steady_clock::time_point start_time_to_ros_kf_update_conv =
        std::chrono::steady_clock::now();

    std::set<std::string> erased_mp_ids =
        orb_slam_kf->GetMap()->GetErasedMPIds();

    // This KeyFrame already exists remotely, so serialize only its update
    // state and the staged MapPoint changes.
    orbslam3_interfaces::msg::KeyFrameUpdate ros_kf_update;
    ros_kf_update =
        Converter::KeyFrameConverter::ORBSLAM3KeyFrameToROSKeyFrameUpdate(
            orb_slam_kf, updated_map_points_, erased_mp_ids, false);

    // End time for kf update conversion
    std::chrono::steady_clock::time_point end_time_to_ros_kf_update_conv =
        std::chrono::steady_clock::now();
    double time_ros_kf_update_conv =
        std::chrono::duration_cast<std::chrono::duration<double, std::milli>>(
            end_time_to_ros_kf_update_conv - start_time_to_ros_kf_update_conv)
            .count();
    to_orb_kf_conversion_ms_.push_back(time_ros_kf_update_conv);

    // The target is only needed to choose this publication path.
    orb_slam_kf->mnNextTarget = 0;
    // Identify the module that created this message.
    ros_kf_update.from_module_id = dslam_observer_->GetTaskModule();

    // Hand the serialized update to the ROS 2 communication layer.
    dslam_node_->publishKeyFrame(ros_kf_update);

    // End of timer
    std::chrono::steady_clock::time_point end_time_to_ros_kf_processing =
        std::chrono::steady_clock::now();
    double time_kf_update_processing =
        std::chrono::duration_cast<std::chrono::duration<double, std::milli>>(
            end_time_to_ros_kf_processing - start_time_to_ros_kf_processing)
            .count();
    to_ros_kf_processing_ms_.push_back(time_kf_update_processing);
  }
}

int KeyFramePublisher::KeyFramesInQueue() {
  unique_lock<std::mutex> lock(new_key_frame_mutex_);
  return key_frame_queue_.size();
}

void KeyFramePublisher::InsertNewKeyFrame(
    ORB_SLAM3::KeyFrame *key_frame, std::set<std::string> new_map_point_ids) {
  unique_lock<mutex> lock(new_key_frame_mutex_);
  std::set<std::string> erased_mp_ids = key_frame->GetMap()->GetErasedMPIds();

  // Add new map points into the list of updated map points if those are not
  // erased by the local node.
  for (const auto &mp_id : new_map_point_ids) {
    if (erased_mp_ids.count(mp_id)) {
      continue;
    }

    updated_map_points_.insert(mp_id);
  }

  key_frame_queue_.push_back(key_frame);
}

void KeyFramePublisher::InsertNewKeyFrame(ORB_SLAM3::KeyFrame *key_frame) {

  unique_lock<mutex> lock(new_key_frame_mutex_);

  // Add key frame to the distributed state
  if (!dslam_observer_->CheckIfKeyFrameExists(key_frame)) {
    dslam_observer_->AddKeyFrame(key_frame);
  }

  std::set<std::string> updated_mp_ids = key_frame->GetMap()->GetUpdatedMPIds();

  updated_map_points_.insert(updated_mp_ids.begin(), updated_mp_ids.end());
  key_frame->GetMap()->ClearUpdatedMPIds();

  key_frame_queue_.push_back(key_frame);
}

bool KeyFramePublisher::CheckNewKeyFrames() {
  unique_lock<mutex> lock(new_key_frame_mutex_);
  return (!key_frame_queue_.empty());
}

void KeyFramePublisher::ResetQueue() {
  unique_lock<mutex> lock(new_key_frame_mutex_);
  auto iter = key_frame_queue_.begin();
  auto end = key_frame_queue_.end();

  while (iter != end) {
    ORB_SLAM3::KeyFrame *orb_slam_kf = *iter;

    // Remove each pending KeyFrame from ORB-SLAM3 and the distributed registry.
    if (orb_slam_kf) {
      orb_slam_kf->SetErase();
      dslam_observer_->EraseKeyFrame(orb_slam_kf);
      orb_slam_kf->SetBadFlag();
      orb_slam_key_frame_db_->erase(orb_slam_kf);
      if (orb_slam_kf->GetMap())
        orb_slam_kf->GetMap()->EraseKeyFrame(orb_slam_kf);

    } else {
      // Remove a null queue entry from the observer registry.
      dslam_observer_->EraseKeyFrame(*iter);
    }

    ++iter;
  }

  // Discard all queued entries and MapPoint IDs staged for publication.
  key_frame_queue_.clear();
  updated_map_points_.clear();
}

void KeyFramePublisher::RequestFinish() {
  unique_lock<mutex> lock(finish_mutex_);
  is_finish_requested_ = true;
}

bool KeyFramePublisher::CheckFinish() {
  unique_lock<mutex> lock(finish_mutex_);
  return is_finish_requested_;
}

void KeyFramePublisher::SetFinish() {
  unique_lock<mutex> lock(finish_mutex_);
  is_finished_ = true;
}

bool KeyFramePublisher::IsFinished() {
  unique_lock<mutex> lock(finish_mutex_);
  return is_finished_;
}
void KeyFramePublisher::AttachObserver(
    std::shared_ptr<Observer> dslam_observer) {
  dslam_observer_ = dslam_observer;
}

void KeyFramePublisher::AttachORBSLAMSystem(
    ORB_SLAM3::System *orb_slam_system) {
  orb_slam_system_ = orb_slam_system;
  orb_slam_tracker_ = orb_slam_system_->GetTrackerPtr();
  orb_slam_local_mapping_ = orb_slam_system_->GetMapperPtr();
  orb_slam_loop_closing_ = orb_slam_system_->GetLoopClosingPtr();
  orb_slam_atlas_ = orb_slam_system_->GetAtlas();
  orb_slam_key_frame_db_ = orb_slam_system_->GetKeyFrameDatabase();
}

void KeyFramePublisher::AttachSLAMNode(
    std::shared_ptr<SlamWrapperNode> dslam_node) {
  dslam_node_ = dslam_node;
}
