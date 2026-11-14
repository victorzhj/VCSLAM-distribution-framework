#include "../slam/slam-wrapper-node.hpp"
#include "./KeyFrameSubscriber.hpp"
#include "./Observer.hpp"

KeyFrameSubscriber::KeyFrameSubscriber() {}

KeyFrameSubscriber::~KeyFrameSubscriber() {}

void KeyFrameSubscriber::Run() {
  is_finished_ = false;

  while (1) {
    if (dslam_observer_->GetWorkerNumber() > 1) {
      // Defer full KeyFrames while local mapping is stopped.
      if (CheckNewKeyFrames() && !orb_slam_local_mapping_->isStopped()) {
        ProcessNewKeyFrame();
      }

      // KeyFrame updates have separate scheduling and can proceed while
      // stopped.
      if (CheckNewKeyFrameUpdates()) {
        ProcessNewKeyFrameUpdate();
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

bool KeyFrameSubscriber::CheckNewKeyFrames() {
  unique_lock<mutex> lock(new_ros_kf_mutex_);
  return (!ros_new_kf_queue_.empty());
}

bool KeyFrameSubscriber::CheckNewKeyFrameUpdates() {
  unique_lock<mutex> lock(new_ros_kf_mutex_);
  return (!ros_updated_kf_queue_by_id_.empty());
}

int KeyFrameSubscriber::KeyFramesInQueue() {
  unique_lock<std::mutex> lock(new_ros_kf_mutex_);
  return ros_new_kf_queue_.size();
}

int KeyFrameSubscriber::KeyFrameUpdatesInQueue() {
  unique_lock<std::mutex> lock(new_ros_kf_mutex_);
  return ros_updated_kf_queue_by_id_.size();
}

bool KeyFrameSubscriber::CheckIfKeyFrameUpdateInQueue(
    long unsigned int key_frame_id) {
  unique_lock<std::mutex> lock(new_ros_kf_mutex_);
  auto ros_kf_update_it = ros_updated_kf_queue_by_id_.find(key_frame_id);
  if (ros_kf_update_it == ros_updated_kf_queue_by_id_.end() ||
      !ros_kf_update_it->second) {
    return false;
  }
  return true;
}

void KeyFrameSubscriber::ProcessNewKeyFrameUpdate() {
  orbslam3_interfaces::msg::KeyFrameUpdate::SharedPtr ros_kf =
      static_cast<orbslam3_interfaces::msg::KeyFrameUpdate::SharedPtr>(NULL);
  {
    unique_lock<mutex> lock(new_ros_kf_mutex_);

    if ((orb_slam_local_mapping_->isStopped()) ||
        (dslam_observer_->GetTaskModule() == 3)) {
      if (dslam_observer_->GetTaskModule() == 3) {
        // Loop-closure workers prefer updates targeting an earlier module.
        auto it = ros_updated_kf_queue_by_id_.begin();
        ros_kf = it->second;

        while (true) {
          if (it != ros_updated_kf_queue_by_id_.end()) {
            orbslam3_interfaces::msg::KeyFrameUpdate::SharedPtr ros_temp_kf =
                it->second;

            auto next_it = std::next(it, 1);
            if (next_it != ros_updated_kf_queue_by_id_.end()) {
              orbslam3_interfaces::msg::KeyFrameUpdate::SharedPtr ros_next_kf =
                  next_it->second;
              if (ros_temp_kf->mn_target > ros_next_kf->mn_target) {
                ros_kf = ros_next_kf;
                break;
              } else if (ros_temp_kf->mn_target == 3 &&
                         ros_temp_kf->mn_target == ros_next_kf->mn_target) {
                it = next_it;
                continue;
              }
            }
          }

          break;
        }

      } else {
        // Other stopped modules process the first update by KeyFrame ID.
        auto it = ros_updated_kf_queue_by_id_.begin();
        ros_kf = it->second;
      }

    } else {
      // Non-loop-closure workers with active mapping process the highest
      // KeyFrame ID first.
      auto it = ros_updated_kf_queue_by_id_.rbegin();
      ros_kf = it->second;
      if (!ros_kf) {
        ros_updated_kf_queue_by_id_.erase(it->first);
        return;
      }
    }
  }

  if (!ros_kf) {
    unique_lock<mutex> lock(new_ros_kf_mutex_);
    return;
  }

  // Start time for full processing of keyframe from ros to orb
  std::chrono::steady_clock::time_point start_time_to_orb_kf_processing =
      std::chrono::steady_clock::now();
  start_timestamps_.push_back((double)(dslam_node_->now().seconds()));

  // Start of a timer -------------
  std::chrono::steady_clock::time_point start_time_kf_prep =
      std::chrono::steady_clock::now();

  // Get maps and the map where KF is
  std::map<unsigned long int, ORB_SLAM3::Map *> &orb_slam_maps =
      dslam_observer_->GetAllMaps();
  ORB_SLAM3::Map *orb_slam_current_map = orb_slam_maps[ros_kf->mp_map_id];

  if (!orb_slam_current_map) {
    orb_slam_atlas_->CreateNewMap();
    orb_slam_current_map = orb_slam_atlas_->GetCurrentMap();
    orb_slam_current_map->attachDistributor(dslam_observer_);
    orb_slam_local_mapping_->Release();
    orb_slam_loop_closing_->SetRunning(false);
    orb_slam_local_mapping_->SetAcceptKeyFrames(true);
  }

  // Create map data structures for postloads
  std::vector<bool> new_map_point_flags;
  std::map<unsigned int, ORB_SLAM3::GeometricCamera *> orb_slam_cameras;

  total_number_of_kfs_.push_back(dslam_observer_->GetAllKeyFrames().size());
  total_number_of_mps_.push_back(dslam_observer_->GetAllMapPoints().size());

  for (ORB_SLAM3::GeometricCamera *orb_slam_camera :
       orb_slam_atlas_->GetAllCameras()) {
    orb_slam_cameras[orb_slam_camera->GetId()] = orb_slam_camera;
  }

  // End of timer
  std::chrono::steady_clock::time_point end_time_kf_prep =
      std::chrono::steady_clock::now();
  double time_kf_prep =
      std::chrono::duration_cast<std::chrono::duration<double, std::milli>>(
          end_time_kf_prep - start_time_kf_prep)
          .count();
  prepare_data_kf_ms_.push_back(time_kf_prep);

  // Start of a timer -------------
  std::chrono::steady_clock::time_point start_time_kf_conv =
      std::chrono::steady_clock::now();

  bool is_new_kf = true;

  // Convert the update and its bundled MapPoints to temporary ORB-SLAM3
  // objects.
  ORB_SLAM3::KeyFrame *orb_slam_temp_kf =
      static_cast<ORB_SLAM3::KeyFrame *>(NULL);
  ORB_SLAM3::KeyFrame *orb_slam_copy_kf =
      dslam_observer_->GetKeyFrame(ros_kf->mn_id);
  if (orb_slam_copy_kf) {
    if (dslam_observer_->GetTaskModule() == 2) {
      std::cout << "Existing KF=" << orb_slam_copy_kf->mnId
                << ", in map=" << orb_slam_copy_kf->GetMap()->GetId()
                << ", new map=" << ros_kf->mp_map_id << std::endl;
    }

    if (orb_slam_copy_kf->isBad()) {
      orb_slam_copy_kf->SetBadFlag();
    } else {
      orb_slam_temp_kf = new ORB_SLAM3::KeyFrame(*orb_slam_copy_kf);
      dslam_observer_->ConvertKeyFrame(ros_kf, orb_slam_temp_kf);
      is_new_kf = false;
    }
  }

  if (!orb_slam_temp_kf) {
    unique_lock<mutex> lock(new_ros_kf_mutex_);
    ros_updated_kf_queue_by_id_.erase(ros_kf->mn_id);
    return;
  }

  // End of timer
  std::chrono::steady_clock::time_point end_time_kf_conv =
      std::chrono::steady_clock::now();
  double time_conv_kf =
      std::chrono::duration_cast<std::chrono::duration<double, std::milli>>(
          end_time_kf_conv - start_time_kf_conv)
          .count();
  to_orb_kf_conversion_ms_.push_back(time_conv_kf);

  std::vector<ORB_SLAM3::MapPoint *> orb_slam_temp_mps;
  orb_slam_temp_mps.reserve(ros_kf->mvp_map_points.size());

  // Start of a timer -------------
  std::chrono::steady_clock::time_point start_time_to_orb_mps_conv =
      std::chrono::steady_clock::now();

  int updated_map_point_count = 0;
  int new_map_point_count = 0;
  for (int i = 0; i < ros_kf->mvp_map_points.size(); ++i) {
    orbslam3_interfaces::msg::MapPoint::SharedPtr ros_mp =
        std::make_shared<orbslam3_interfaces::msg::MapPoint>(
            ros_kf->mvp_map_points[i]);
    ORB_SLAM3::MapPoint *orb_slam_temp_mp =
        static_cast<ORB_SLAM3::MapPoint *>(NULL);
    ORB_SLAM3::MapPoint *orb_slam_existing_mp =
        dslam_observer_->GetMapPoint(ros_mp->m_str_hex_id);
    if (orb_slam_existing_mp) {
      if (ros_mp->mb_bad) {
        orb_slam_existing_mp->SetBadFlag();
        if (orb_slam_existing_mp->GetMap()) {
          orb_slam_existing_mp->GetMap()->EraseMapPoint(orb_slam_existing_mp);
        }

        continue;
      }

      ORB_SLAM3::MapPoint *orb_slam_copy_mp =
          new ORB_SLAM3::MapPoint(*orb_slam_existing_mp);
      orb_slam_temp_mp =
          dslam_observer_->ConvertMapPoint(ros_mp, orb_slam_copy_mp);

      if (orb_slam_maps[ros_mp->mp_map_id]) {
        orb_slam_existing_mp->UpdateMap(orb_slam_maps[ros_mp->mp_map_id]);
      }

      new_map_point_flags.push_back(false);
      updated_map_point_count++;

    } else if (!orb_slam_existing_mp && !ros_mp->mb_bad) {

      orb_slam_existing_mp = static_cast<ORB_SLAM3::MapPoint *>(NULL);
      orb_slam_temp_mp =
          dslam_observer_->ConvertMapPoint(ros_mp, orb_slam_existing_mp);
      new_map_point_flags.push_back(true);
      dslam_observer_->AddMapPoint(orb_slam_temp_mp);
      new_map_point_count++;
    }

    if (orb_slam_temp_mp) {
      orb_slam_temp_mps.push_back(orb_slam_temp_mp);
    }
  }

  number_of_new_mps_.push_back(new_map_point_count);
  number_of_updated_mps_.push_back(updated_map_point_count);

  // End of timer
  std::chrono::steady_clock::time_point end_time_to_orb_mps_conv =
      std::chrono::steady_clock::now();
  double time_mps_conv =
      std::chrono::duration_cast<std::chrono::duration<double, std::milli>>(
          end_time_to_orb_mps_conv - start_time_to_orb_mps_conv)
          .count();
  to_orb_mp_conversion_ms_.push_back(time_mps_conv);

  // Start of a timer -------------
  std::chrono::steady_clock::time_point start_time_mps_post_load =
      std::chrono::steady_clock::now();

  for (ORB_SLAM3::MapPoint *orb_slam_temp_loop_mp : orb_slam_temp_mps) {
    dslam_observer_->LoadMapPoint(orb_slam_temp_loop_mp);
  }

  // End of timer
  std::chrono::steady_clock::time_point end_time_mps_post_load =
      std::chrono::steady_clock::now();

  // Start of a timer -------------
  std::chrono::steady_clock::time_point start_time_kf_post_load =
      std::chrono::steady_clock::now();

  // Load reconstructed objects before injecting them into the shared state.
  dslam_observer_->LoadKeyFrame(orb_slam_temp_kf, orb_slam_cameras);

  // End of timer
  std::chrono::steady_clock::time_point end_time_kf_post_load =
      std::chrono::steady_clock::now();

  // Calculate difference
  double time_kf_post_load =
      std::chrono::duration_cast<std::chrono::duration<double, std::milli>>(
          end_time_kf_post_load - start_time_kf_post_load)
          .count();
  post_load_kf_ms_.push_back(time_kf_post_load);

  // Calculate difference
  double time_mps_post_load =
      std::chrono::duration_cast<std::chrono::duration<double, std::milli>>(
          end_time_mps_post_load - start_time_mps_post_load)
          .count();
  post_load_mp_ms_.push_back(time_mps_post_load);

  ORB_SLAM3::KeyFrame *orb_slam_kf = static_cast<ORB_SLAM3::KeyFrame *>(NULL);
  {
    // Start of a timer -------------
    std::chrono::steady_clock::time_point start_time_kf_inject =
        std::chrono::steady_clock::now();

    // Inject the converted KeyFrame into the observer's live state.
    if (!is_new_kf && orb_slam_temp_kf) {
      ORB_SLAM3::KeyFrame *orb_slam_existing_kf =
          dslam_observer_->GetKeyFrame(orb_slam_temp_kf->mnId);

      if (orb_slam_existing_kf) {
        orb_slam_kf = dslam_observer_->InjectKeyFrame(
            orb_slam_temp_kf, orb_slam_existing_kf, ros_kf->from_module_id);
      }
    }

    // End of timer
    std::chrono::steady_clock::time_point end_time_kf_inject =
        std::chrono::steady_clock::now();

    // Calculate difference
    double time_kf_inject =
        std::chrono::duration_cast<std::chrono::duration<double, std::milli>>(
            end_time_kf_inject - start_time_kf_inject)
            .count();
    inject_kf_ms_.push_back(time_kf_inject);

    // Start of a timer -------------
    std::chrono::steady_clock::time_point start_time_mps_inject =
        std::chrono::steady_clock::now();

    for (size_t i = 0; i < orb_slam_temp_mps.size(); ++i) {
      ORB_SLAM3::MapPoint *orb_slam_temp_loop_mp = orb_slam_temp_mps[i];
      bool is_new_map_point = new_map_point_flags[i];
      if (!orb_slam_temp_loop_mp) {
        continue;
      }

      ORB_SLAM3::MapPoint *orb_slam_existing_mp =
          dslam_observer_->GetMapPoint(orb_slam_temp_loop_mp->mstrHexId);
      if (!orb_slam_existing_mp && !is_new_map_point) {
        dslam_observer_->EraseMapPoint(orb_slam_temp_loop_mp->mstrHexId);
        delete orb_slam_temp_loop_mp;
        continue;
      } else if (orb_slam_existing_mp && !is_new_map_point) {
        dslam_observer_->InjectMapPoint(orb_slam_temp_loop_mp,
                                        orb_slam_existing_mp, is_new_map_point);
        if (orb_slam_existing_mp && orb_slam_existing_mp->isBad()) {
          dslam_observer_->EraseMapPoint(orb_slam_existing_mp->mstrHexId);
          orb_slam_existing_mp->SetBadFlag();
          if (orb_slam_existing_mp->GetMap()) {
            orb_slam_existing_mp->GetMap()->EraseMapPoint(orb_slam_existing_mp);
          }
        }
      } else if (!orb_slam_existing_mp && is_new_map_point) {
        dslam_observer_->InjectMapPoint(orb_slam_temp_loop_mp,
                                        orb_slam_existing_mp, is_new_map_point);
        if (orb_slam_temp_loop_mp && orb_slam_temp_loop_mp->isBad()) {
          dslam_observer_->EraseMapPoint(orb_slam_temp_loop_mp->mstrHexId);
          orb_slam_temp_loop_mp->SetBadFlag();
          if (orb_slam_temp_loop_mp->GetMap()) {
            orb_slam_temp_loop_mp->GetMap()->EraseMapPoint(
                orb_slam_temp_loop_mp);
          }
        }
      }
    }

    // End of timer
    std::chrono::steady_clock::time_point end_time_mps_inject =
        std::chrono::steady_clock::now();

    // Calculate difference
    double time_mps_inject =
        std::chrono::duration_cast<std::chrono::duration<double, std::milli>>(
            end_time_mps_inject - start_time_mps_inject)
            .count();
    inject_mp_ms_.push_back(time_mps_inject);
    // -------------------- To here -----------------------
  }

  // Forward the applied KeyFrame to its next target module.
  if (orb_slam_kf && !orb_slam_kf->isBad()) {
    dslam_observer_->ForwardKeyFrameToTarget(orb_slam_kf,
                                             ros_kf->from_module_id, true);
  } else if (orb_slam_kf && orb_slam_kf->isBad()) {
    orb_slam_kf->SetBadFlag();
  }

  // End of timer
  std::chrono::steady_clock::time_point end_time_to_orb_kf_processing =
      std::chrono::steady_clock::now();

  // Calculate difference
  double time_to_orb_kf_processing =
      std::chrono::duration_cast<std::chrono::duration<double, std::milli>>(
          end_time_to_orb_kf_processing - start_time_to_orb_kf_processing)
          .count();
  to_orb_kf_processing_ms_.push_back(time_to_orb_kf_processing);

  {
    unique_lock<mutex> lock(new_ros_kf_mutex_);
    ros_updated_kf_queue_by_id_.erase(ros_kf->mn_id);
  }
}

void KeyFrameSubscriber::ProcessNewKeyFrame() {

  orbslam3_interfaces::msg::KeyFrame::SharedPtr ros_kf =
      static_cast<orbslam3_interfaces::msg::KeyFrame::SharedPtr>(NULL);
  {
    unique_lock<mutex> lock(new_ros_kf_mutex_);

    std::list<orbslam3_interfaces::msg::KeyFrame::SharedPtr>::iterator it;
    for (it = ros_new_kf_queue_.begin(); it != ros_new_kf_queue_.end(); ++it) {
      orbslam3_interfaces::msg::KeyFrame::SharedPtr ros_temp_kf = *it;
      if (!ros_temp_kf) {
        continue;
      }

      if (!ros_temp_kf->mb_process_data &&
          dslam_observer_->GetOmnetSimulationStatus()) {

        auto next_it = std::next(it, 1);
        if (next_it != ros_new_kf_queue_.end()) {

          auto ros_next_kf = *next_it;
          if (ros_next_kf && !ros_next_kf->mb_process_data) {
            continue;
          }

        } else {
          continue;
        }
      }
      ros_kf = ros_temp_kf;

      ros_new_kf_queue_.remove(ros_kf);
      break;
    }
  }

  if (!ros_kf) {
    return;
  }

  // Start of a timer -------------
  std::chrono::steady_clock::time_point start_time_to_orb_kf_processing =
      std::chrono::steady_clock::now();
  start_timestamps_.push_back((double)(dslam_node_->now().seconds()));

  // Start of a timer -------------
  std::chrono::steady_clock::time_point start_time_kf_prep =
      std::chrono::steady_clock::now();

  // Get maps and the map where KF is
  std::map<unsigned long int, ORB_SLAM3::Map *> &orb_slam_maps =
      dslam_observer_->GetAllMaps();
  ORB_SLAM3::Map *orb_slam_current_map = orb_slam_maps[ros_kf->mp_map_id];

  if (!orb_slam_current_map) {
    orb_slam_atlas_->CreateNewMap();
    orb_slam_current_map = orb_slam_atlas_->GetCurrentMap();
    orb_slam_current_map->attachDistributor(dslam_observer_);
    orb_slam_local_mapping_->Release();
    orb_slam_loop_closing_->SetRunning(false);
    orb_slam_local_mapping_->SetAcceptKeyFrames(true);
  }

  // Create map data structures for postloads
  std::map<std::string, ORB_SLAM3::MapPoint *> &orb_slam_map_points_by_id =
      dslam_observer_->GetAllMapPoints();
  std::map<long unsigned int, ORB_SLAM3::KeyFrame *>
      &orb_slam_key_frames_by_id = dslam_observer_->GetAllKeyFrames();
  std::vector<bool> new_map_point_flags;
  new_map_point_flags.reserve(ros_kf->mvp_map_points.size());
  std::map<unsigned int, ORB_SLAM3::GeometricCamera *> orb_slam_cameras;

  total_number_of_kfs_.push_back(orb_slam_key_frames_by_id.size());

  total_number_of_mps_.push_back(orb_slam_map_points_by_id.size());

  for (ORB_SLAM3::GeometricCamera *orb_slam_camera :
       orb_slam_atlas_->GetAllCameras()) {
    orb_slam_cameras[orb_slam_camera->GetId()] = orb_slam_camera;
  }

  // End of timer
  std::chrono::steady_clock::time_point end_time_kf_prep =
      std::chrono::steady_clock::now();
  double time_kf_prep =
      std::chrono::duration_cast<std::chrono::duration<double, std::milli>>(
          end_time_kf_prep - start_time_kf_prep)
          .count();
  prepare_data_kf_ms_.push_back(time_kf_prep);

  // Start of a timer -------------
  std::chrono::steady_clock::time_point start_time_kf_conv =
      std::chrono::steady_clock::now();

  bool is_new_kf = true;

  // Convert the full message and its MapPoints to temporary ORB-SLAM3 objects.
  ORB_SLAM3::KeyFrame *orb_slam_temp_kf =
      static_cast<ORB_SLAM3::KeyFrame *>(NULL);
  ORB_SLAM3::KeyFrame *orb_slam_copy_kf =
      dslam_observer_->GetKeyFrame(ros_kf->mn_id);

  if (orb_slam_copy_kf) {
    orb_slam_temp_kf = new ORB_SLAM3::KeyFrame(*orb_slam_copy_kf);
    dslam_observer_->ConvertKeyFrame(ros_kf, orb_slam_temp_kf);
    is_new_kf = false;
  } else {

    ORB_SLAM3::KeyFrame *orb_slam_existing_kf =
        static_cast<ORB_SLAM3::KeyFrame *>(NULL);
    orb_slam_temp_kf =
        dslam_observer_->ConvertKeyFrame(ros_kf, orb_slam_existing_kf);
    dslam_observer_->AddKeyFrame(orb_slam_temp_kf);
  }

  // End of timer
  std::chrono::steady_clock::time_point end_time_kf_conv =
      std::chrono::steady_clock::now();
  double time_kf_conv =
      std::chrono::duration_cast<std::chrono::duration<double, std::milli>>(
          end_time_kf_conv - start_time_kf_conv)
          .count();
  to_orb_kf_conversion_ms_.push_back(time_kf_conv);

  std::vector<ORB_SLAM3::MapPoint *> orb_slam_temp_mps;
  orb_slam_temp_mps.reserve(ros_kf->mvp_map_points.size());

  // Start of a timer -------------
  std::chrono::steady_clock::time_point start_time_mp_conv =
      std::chrono::steady_clock::now();

  int updated_map_point_count = 0;
  int new_map_point_count = 0;
  for (int i = 0; i < ros_kf->mvp_map_points.size(); ++i) {
    orbslam3_interfaces::msg::MapPoint::SharedPtr ros_mp =
        std::make_shared<orbslam3_interfaces::msg::MapPoint>(
            ros_kf->mvp_map_points[i]);

    ORB_SLAM3::MapPoint *orb_slam_temp_mp =
        static_cast<ORB_SLAM3::MapPoint *>(NULL);
    ORB_SLAM3::MapPoint *orb_slam_copy_mp =
        dslam_observer_->GetMapPoint(ros_mp->m_str_hex_id);
    if (orb_slam_copy_mp) {
      ORB_SLAM3::MapPoint *orb_slam_existing_mp =
          new ORB_SLAM3::MapPoint(*orb_slam_copy_mp);
      orb_slam_temp_mp =
          dslam_observer_->ConvertMapPoint(ros_mp, orb_slam_existing_mp);

      if (orb_slam_maps[ros_mp->mp_map_id])
        orb_slam_existing_mp->UpdateMap(orb_slam_maps[ros_mp->mp_map_id]);
      new_map_point_flags.emplace_back(false);
      updated_map_point_count++;

    } else {

      ORB_SLAM3::MapPoint *orb_slam_existing_mp =
          static_cast<ORB_SLAM3::MapPoint *>(NULL);
      orb_slam_temp_mp =
          dslam_observer_->ConvertMapPoint(ros_mp, orb_slam_existing_mp);
      new_map_point_flags.emplace_back(true);
      new_map_point_count++;
      dslam_observer_->AddMapPoint(orb_slam_temp_mp);
    }

    if (orb_slam_temp_mp)
      orb_slam_temp_mps.emplace_back(orb_slam_temp_mp);
  }

  number_of_new_mps_.push_back(new_map_point_count);
  number_of_updated_mps_.push_back(updated_map_point_count);
  // End of timer
  std::chrono::steady_clock::time_point end_time_mp_conv =
      std::chrono::steady_clock::now();
  double time_mp_conv =
      std::chrono::duration_cast<std::chrono::duration<double, std::milli>>(
          end_time_mp_conv - start_time_mp_conv)
          .count();
  to_orb_mp_conversion_ms_.push_back(time_mp_conv);

  // Start of a timer -------------
  std::chrono::steady_clock::time_point start_time_kf_post_load =
      std::chrono::steady_clock::now();

  // Load reconstructed objects before injecting them into the shared state.
  dslam_observer_->LoadKeyFrame(orb_slam_temp_kf, orb_slam_cameras);

  // End of timer
  std::chrono::steady_clock::time_point end_time_kf_post_load =
      std::chrono::steady_clock::now();

  // Calculate difference
  double time_kf_post_load =
      std::chrono::duration_cast<std::chrono::duration<double, std::milli>>(
          end_time_kf_post_load - start_time_kf_post_load)
          .count();
  post_load_kf_ms_.push_back(time_kf_post_load);

  // Start of a timer -------------
  std::chrono::steady_clock::time_point start_time_mp_post_load =
      std::chrono::steady_clock::now();

  for (ORB_SLAM3::MapPoint *orb_slam_temp_mp : orb_slam_temp_mps) {
    dslam_observer_->LoadMapPoint(orb_slam_temp_mp);
  }

  // End of timer
  std::chrono::steady_clock::time_point end_time_mp_post_load =
      std::chrono::steady_clock::now();

  // Start of a timer -------------
  std::chrono::steady_clock::time_point start_time_kf_inject =
      std::chrono::steady_clock::now();

  // Inject the converted KeyFrame into the observer's live state.
  ORB_SLAM3::KeyFrame *orb_slam_kf;
  if (!is_new_kf) {
    ORB_SLAM3::KeyFrame *orb_slam_existing_kf =
        dslam_observer_->GetKeyFrame(orb_slam_temp_kf->mnId);
    orb_slam_kf = dslam_observer_->InjectKeyFrame(
        orb_slam_temp_kf, orb_slam_existing_kf, ros_kf->from_module_id);
  } else {
    orb_slam_kf = orb_slam_temp_kf;
  }

  // End of timer
  std::chrono::steady_clock::time_point end_time_kf_inject =
      std::chrono::steady_clock::now();

  // Calculate difference
  double time_kf_inject =
      std::chrono::duration_cast<std::chrono::duration<double, std::milli>>(
          end_time_kf_inject - start_time_kf_inject)
          .count();
  inject_kf_ms_.push_back(time_kf_inject);

  // Calculate difference
  double time_mp_post_load =
      std::chrono::duration_cast<std::chrono::duration<double, std::milli>>(
          end_time_mp_post_load - start_time_mp_post_load)
          .count();
  post_load_mp_ms_.push_back(time_mp_post_load);

  // Start of a timer -------------
  std::chrono::steady_clock::time_point start_time_mp_inject =
      std::chrono::steady_clock::now();

  for (size_t i = 0; i < orb_slam_temp_mps.size(); ++i) {
    ORB_SLAM3::MapPoint *orb_slam_temp_mp = orb_slam_temp_mps[i];
    bool is_new_map_point = new_map_point_flags[i];
    if (!orb_slam_temp_mp)
      continue;

    ORB_SLAM3::MapPoint *orb_slam_existing_mp =
        dslam_observer_->GetMapPoint(orb_slam_temp_mp->mstrHexId);
    if (!orb_slam_existing_mp && !is_new_map_point) {
      delete orb_slam_temp_mp;
      continue;
    }
    dslam_observer_->InjectMapPoint(orb_slam_temp_mp, orb_slam_existing_mp,
                                    is_new_map_point);
  }

  // End of timer
  std::chrono::steady_clock::time_point end_time_mp_inject =
      std::chrono::steady_clock::now();

  // Calculate difference
  double time_mp_inject =
      std::chrono::duration_cast<std::chrono::duration<double, std::milli>>(
          end_time_mp_inject - start_time_mp_inject)
          .count();
  inject_mp_ms_.push_back(time_mp_inject);
  // -------------------- To here -----------------------

  if (dslam_observer_->last_kf_id_ < orb_slam_temp_kf->mnId) {
    dslam_observer_->last_kf_id_ = orb_slam_temp_kf->mnId;
    dslam_observer_->orb_slam_last_kf_ = orb_slam_temp_kf;
  }

  // Forward the applied KeyFrame to its next target module.
  if (orb_slam_kf) {
    dslam_observer_->ForwardKeyFrameToTarget(orb_slam_kf,
                                             ros_kf->from_module_id, is_new_kf);
  }

  // End of timer
  std::chrono::steady_clock::time_point end_time_to_orb_kf_processing =
      std::chrono::steady_clock::now();

  // Calculate difference
  double time_to_orb_kf_processing =
      std::chrono::duration_cast<std::chrono::duration<double, std::milli>>(
          end_time_to_orb_kf_processing - start_time_to_orb_kf_processing)
          .count();
  to_orb_kf_processing_ms_.push_back(time_to_orb_kf_processing);
}

void KeyFrameSubscriber::InsertNewKeyFrame(
    orbslam3_interfaces::msg::KeyFrameUpdate::SharedPtr &ros_key_frame_update) {
  {
    unique_lock<mutex> lock(new_ros_kf_mutex_);
    // Keep an already queued update if it has advanced farther through the
    // module pipeline.
    if (ros_updated_kf_queue_by_id_[ros_key_frame_update->mn_id] &&
        (ros_updated_kf_queue_by_id_[ros_key_frame_update->mn_id]
             ->mn_last_module > ros_key_frame_update->mn_last_module)) {
      std::cout << "KeyFrameUpdate from higher module="
                << ros_updated_kf_queue_by_id_[ros_key_frame_update->mn_id]
                       ->mn_last_module
                << " than what we received now="
                << ros_key_frame_update->mn_last_module << std::endl;
      return;
    }

    ros_updated_kf_queue_by_id_[ros_key_frame_update->mn_id] =
        ros_key_frame_update;
  }
}

void KeyFrameSubscriber::InsertNewKeyFrame(
    orbslam3_interfaces::msg::KeyFrame::SharedPtr ros_key_frame) {
  {
    unique_lock<mutex> lock(new_ros_kf_mutex_);
    ros_new_kf_queue_.push_back(ros_key_frame);
  }
}

orbslam3_interfaces::msg::KeyFrame::SharedPtr
KeyFrameSubscriber::UpdateFromOmnet(std::string message_id) {
  unique_lock<mutex> lock(new_ros_kf_mutex_);

  for (auto ros_kf : ros_new_kf_queue_) {
    if (ros_kf->omnet_id == message_id) {
      if (orb_slam_atlas_->GetCurrentMap()->KeyFramesInMap() > 10) {
        if (!orb_slam_local_mapping_->AcceptKeyFrames()) {
          ros_new_kf_queue_.remove(ros_kf);
          dslam_observer_->EraseKeyFrame(ros_kf->mn_id);

          for (const auto &ros_mp : ros_kf->mvp_map_points) {
            dslam_observer_->EraseMapPoint(ros_mp.m_str_hex_id);
          }
          return static_cast<orbslam3_interfaces::msg::KeyFrame::SharedPtr>(
              NULL);
          ;
        }
      }

      ros_kf->mb_process_data = true;
      return ros_kf;
    }
  }
  return static_cast<orbslam3_interfaces::msg::KeyFrame::SharedPtr>(NULL);
}

void KeyFrameSubscriber::ResetQueue(const bool reset_all) {
  unique_lock<mutex> lock(new_ros_kf_mutex_);

  if (reset_all) {
    auto iter = ros_new_kf_queue_.begin();
    auto end = ros_new_kf_queue_.end();

    while (iter != end) {
      ORB_SLAM3::KeyFrame *orb_slam_key_frame =
          dslam_observer_->GetKeyFrame((*iter)->mn_id);
      if (orb_slam_key_frame) {
        orb_slam_key_frame->SetErase();
        dslam_observer_->EraseKeyFrame(orb_slam_key_frame);
        orb_slam_key_frame->SetBadFlag();
        orb_slam_kf_db_->erase(orb_slam_key_frame);
        if (orb_slam_key_frame->GetMap())
          orb_slam_key_frame->GetMap()->EraseKeyFrame(orb_slam_key_frame);

      } else {
        dslam_observer_->EraseKeyFrame((*iter)->mn_id);
      }

      ++iter;
    }

    ros_new_kf_queue_.clear();
    ros_updated_kf_queue_.clear();
    ros_updated_kf_queue_by_id_.clear();
  } else {
    auto iter = ros_updated_kf_queue_.begin();
    auto end = ros_updated_kf_queue_.end();

    while (iter != end) {
      auto ros_kf_update = *iter;
      if (ros_kf_update->mn_target != 3) {
        iter = ros_updated_kf_queue_.erase(iter);
        ros_updated_kf_queue_by_id_.erase(ros_kf_update->mn_id);
      } else {
        ++iter;
      }
    }
  }
}

void KeyFrameSubscriber::RequestFinish() {
  unique_lock<mutex> lock(finish_mutex_);
  is_finish_requested_ = true;
}

bool KeyFrameSubscriber::CheckFinish() {
  unique_lock<mutex> lock(finish_mutex_);
  return is_finish_requested_;
}

void KeyFrameSubscriber::SetFinish() {
  unique_lock<mutex> lock(finish_mutex_);
  is_finished_ = true;
}

bool KeyFrameSubscriber::IsFinished() {
  unique_lock<mutex> lock(finish_mutex_);
  return is_finished_;
}

void KeyFrameSubscriber::AttachORBSLAMSystem(
    ORB_SLAM3::System *orb_slam_system) {
  orb_slam_system_ = orb_slam_system;

  orb_slam_tracker_ = orb_slam_system_->GetTrackerPtr();
  orb_slam_local_mapping_ = orb_slam_system_->GetMapperPtr();
  orb_slam_loop_closing_ = orb_slam_system_->GetLoopClosingPtr();
  orb_slam_atlas_ = orb_slam_system_->GetAtlas();
  orb_slam_kf_db_ = orb_slam_system_->GetKeyFrameDatabase();
}

void KeyFrameSubscriber::AttachObserver(
    std::shared_ptr<Observer> dslam_observer) {
  dslam_observer_ = dslam_observer;
}

void KeyFrameSubscriber::AttachSLAMNode(
    std::shared_ptr<SlamWrapperNode> dslam_node) {
  dslam_node_ = dslam_node;
}
