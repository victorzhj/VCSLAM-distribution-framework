
#include "../Converter/KeyFrameConverter.hpp"
#include "../Converter/MapConverter.hpp"
#include "../slam/slam-wrapper-node.hpp"
#include "./KeyFrameSubscriber.hpp"
#include "./MapHandler.hpp"
#include "./Observer.hpp"

MapHandler::MapHandler()
    : is_finished_(false), is_finish_requested_(false), map_update_freq_ms_(0),
      global_map_update_freq_ms_(0), map_pub_index_(0), atlas_pub_index_(0),
      kf_map_batch_size_(5), kf_atlas_batch_size_(10),
      last_global_action_type_(-1) {
  new_ros_maps_ = std::vector<orbslam3_interfaces::msg::Map::SharedPtr>();
  new_ros_map_ = std::shared_ptr<orbslam3_interfaces::msg::Map>(NULL);
  new_ros_global_maps_ =
      std::vector<orbslam3_interfaces::msg::Atlas::SharedPtr>();
  new_ros_global_map_ = std::shared_ptr<orbslam3_interfaces::msg::Atlas>(NULL);

  updated_local_kf_ids_ = std::set<unsigned long int>();
  updated_mp_ids_ = std::set<std::string>();

  erased_kf_ids_ = std::set<unsigned long int>();
  updated_global_kf_ids_ = std::set<unsigned long int>();
  updated_global_mp_ids_ = std::set<std::string>();

  last_map_update_start_timestamp_ = std::chrono::high_resolution_clock::now();
  last_atlas_update_start_timestamp_ =
      std::chrono::high_resolution_clock::now();
}

MapHandler::~MapHandler() {}

// main function
void MapHandler::Run() {
  is_finished_ = false;

  while (1) {
    if (dslam_observer_->GetWorkerNumber() > 1) {
      // Only the designated module publishes local maps; all workers consume
      // incoming batches.
      if (CheckPubLocalMaps() && dslam_observer_->GetTaskModule() == 2)
        ProcessNewPubLocalMap();
      if (CheckSubGlobalMaps())
        ProcessNewSubGlobalMap();
      if (CheckSubLocalMaps())
        ProcessNewSubLocalMap();

      // Hold Loop Closing until queued map and KeyFrame updates are drained.
      if (CheckPubGlobalMaps())
        ProcessNewPubGlobalMap();
      if (!CheckSubGlobalMaps() && !CheckSubLocalMaps() &&
          dslam_kf_subscriber_->KeyFrameUpdatesInQueue() == 0)
        orb_slam_loop_closing_->AllowExcution(true);
      else
        orb_slam_loop_closing_->AllowExcution(false);

      usleep(1000);
    } else {
      usleep(1000);
    }

    if (CheckFinish())
      break;
  }

  SetFinish();
}

void MapHandler::ProcessNewPubGlobalMap() {
  std::tuple<bool, bool, std::vector<unsigned long int>> atlas_update;
  {
    unique_lock<mutex> lock2(new_global_map_queue_);
    atlas_update = orb_global_map_queue_.front();
  }

  std::map<unsigned long int, ORB_SLAM3::KeyFrame *> &orb_slam_key_frames =
      dslam_observer_->GetAllKeyFrames();
  std::map<unsigned long int, ORB_SLAM3::Map *> orb_slam_maps =
      dslam_observer_->GetAllMaps();

  // Start of a timer -------------
  std::chrono::steady_clock::time_point start_time_to_ros_atlas_processing =
      std::chrono::steady_clock::now();
  atlas_pub_start_timestamps_.push_back((double)(dslam_node_->now().seconds()));

  ORB_SLAM3::Map *orb_slam_current_map =
      orb_slam_atlas_
          ->GetCurrentMap(); // orb_slam_maps[std::get<2>(atlas_update)[0]];

  std::vector<ORB_SLAM3::GeometricCamera *> orb_slam_cameras =
      orb_slam_atlas_->GetAllCameras();
  std::set<ORB_SLAM3::GeometricCamera *> orb_slam_camera_set(
      orb_slam_cameras.begin(), orb_slam_cameras.end());

  // Start of a timer -------------
  std::chrono::steady_clock::time_point start_time_atlas_pre_save =
      std::chrono::steady_clock::now();

  orb_slam_current_map->PreSave(orb_slam_camera_set);

  // End of timer
  std::chrono::steady_clock::time_point end_time_atlas_pre_save =
      std::chrono::steady_clock::now();
  double time_atlas_pre_save =
      std::chrono::duration_cast<std::chrono::duration<double, std::milli>>(
          end_time_atlas_pre_save - start_time_atlas_pre_save)
          .count();
  pre_save_atlas_ms_.push_back(time_atlas_pre_save);

  // Start of a timer -------------
  std::chrono::steady_clock::time_point start_time_to_ros_atlas_conv =
      std::chrono::steady_clock::now();

  // Create ros msg and convert map to ros
  orbslam3_interfaces::msg::Atlas::SharedPtr ros_atlas =
      std::make_shared<orbslam3_interfaces::msg::Atlas>();

  orbslam3_interfaces::msg::Map::SharedPtr ros_map;

  ros_atlas->system_id = std::getenv("SLAM_SYSTEM_ID");
  ros_atlas->from_module_id = dslam_observer_->GetTaskModule();
  ros_atlas->mb_map_merge = std::get<0>(atlas_update);
  ros_atlas->mb_loop_closer = std::get<1>(atlas_update);
  ros_atlas->mv_merged_map_ids = std::get<2>(atlas_update);
  ros_atlas->mn_batch_number = atlas_pub_index_;

  {
    unique_lock<mutex> lock(update_mutex_);
    std::cout << "updated_global_kf_ids_.size()="
              << updated_global_kf_ids_.size()
              << ", updated_global_mp_ids_.size()="
              << updated_global_mp_ids_.size()
              << ", erased_mp_ids_.size()=" << erased_mp_ids_.size()
              << ", erased_kf_ids_.size()=" << erased_kf_ids_.size()
              << ", kf_atlas_batch_size_=" << kf_atlas_batch_size_
              << ", atlas_pub_index_=" << atlas_pub_index_
              << ", global_map_update_freq_ms_=" << global_map_update_freq_ms_
              << std::endl;

    // Bound each Atlas message by KeyFrame count and retain the remaining
    // KeyFrames for the next batch.
    if (updated_global_kf_ids_.size() > kf_atlas_batch_size_) {
      std::set<unsigned long int> current_kf_batch_ids;
      ORB_SLAM3::KeyFrame *orb_slam_last_kf =
          static_cast<ORB_SLAM3::KeyFrame *>(NULL);
      while (!orb_slam_last_kf) {
        if (updated_global_kf_ids_.empty())
          break;

        unsigned long int kf_id;
        kf_id = *updated_global_kf_ids_.begin();

        orb_slam_last_kf = dslam_observer_->GetKeyFrame(kf_id);
        if (orb_slam_last_kf) {
          current_kf_batch_ids.insert(kf_id);
          updated_global_kf_ids_.erase(kf_id);
          break;
        } else {
          dslam_observer_->EraseKeyFrame(kf_id);
          updated_global_kf_ids_.erase(kf_id);
        }
      }

      while (current_kf_batch_ids.size() < kf_atlas_batch_size_) {
        if (updated_global_kf_ids_.empty()) {
          break;
        }

        for (std::set<unsigned long int>::iterator it =
                 updated_global_kf_ids_.begin();
             it != updated_global_kf_ids_.end(); ++it) {
          orb_slam_last_kf = dslam_observer_->GetKeyFrame(*it);

          if (orb_slam_last_kf) {
            current_kf_batch_ids.insert(*it);
            updated_global_kf_ids_.erase(*it);
            break;
          } else {
            dslam_observer_->EraseKeyFrame(*it);
            updated_global_kf_ids_.erase(*it);
          }
        }
        if (current_kf_batch_ids.size() >= kf_atlas_batch_size_)
          break;
      }

      std::set<unsigned long int> &all_erased_kf_ids =
          dslam_observer_->all_erased_kf_ids_;
      std::set<std::string> &all_erased_mp_ids =
          dslam_observer_->all_erased_mp_ids_;
      ros_map = Converter::MapConverter::OrbMapToRosMap(
          orb_slam_current_map, current_kf_batch_ids, updated_global_mp_ids_,
          all_erased_kf_ids, all_erased_mp_ids,
          dslam_observer_->GetAllKeyFrames(),
          dslam_observer_->GetAllMapPoints(), false);

      if (atlas_pub_index_ > 0) {
        ros_map->mvp_erased_mappoint_ids.clear();
        ros_map->mvp_backup_map_points_ids.clear();
        ros_map->mvp_backup_keyframes_ids.clear();
        ros_map->mv_backup_keyframe_origins_id.clear();
      }
      // Send the next batch without waiting for the normal update interval.
      global_map_update_freq_ms_ = 0;
      atlas_pub_index_ += 1;

    } else {
      ros_map = Converter::MapConverter::OrbMapToRosMap(
          orb_slam_current_map, updated_global_kf_ids_, updated_global_mp_ids_,
          erased_kf_ids_, erased_mp_ids_, dslam_observer_->GetAllKeyFrames(),
          dslam_observer_->GetAllMapPoints(), true);

      updated_global_kf_ids_.clear();
      updated_global_mp_ids_.clear();
      erased_kf_ids_.clear();
      erased_mp_ids_.clear();
    }

    if (updated_global_kf_ids_.size() == 0) {
      // Finish the Atlas action only after its final KeyFrame batch is sent.
      updated_global_kf_ids_.clear();
      updated_global_mp_ids_.clear();
      erased_kf_ids_.clear();
      erased_mp_ids_.clear();
      dslam_observer_->all_erased_mp_ids_.clear();
      dslam_observer_->all_erased_kf_ids_.clear();

      // Make next update instant
      global_map_update_freq_ms_ = 0;
      kf_atlas_batch_size_ = 10;
      ros_atlas->mb_last_batch = true;
      atlas_pub_index_ = 0;
      orb_global_map_queue_.pop_front();
    }
  }

  ros_atlas->mp_current_map = *ros_map;

  // End of timer
  std::chrono::steady_clock::time_point end_time_to_ros_atlas_conv =
      std::chrono::steady_clock::now();
  double time_to_ros_atlas_conv =
      std::chrono::duration_cast<std::chrono::duration<double, std::milli>>(
          end_time_to_ros_atlas_conv - start_time_to_ros_atlas_conv)
          .count();
  to_ros_atlas_conversion_ms_.push_back(time_to_ros_atlas_conv);

  dslam_node_->publishAtlas(ros_atlas);

  // End of timer
  std::chrono::steady_clock::time_point end_time_to_ros_atlas_processing =
      std::chrono::steady_clock::now();
  double time_to_ros_atlas_processing =
      std::chrono::duration_cast<std::chrono::duration<double, std::milli>>(
          end_time_to_ros_atlas_processing - start_time_to_ros_atlas_processing)
          .count();
  to_ros_atlas_processing_ms_.push_back(time_to_ros_atlas_processing);
  last_atlas_update_start_timestamp_ =
      std::chrono::high_resolution_clock::now();
}

void MapHandler::ProcessNewPubLocalMap() {
  ORB_SLAM3::Map *orb_slam_map = static_cast<ORB_SLAM3::Map *>(NULL);
  {
    unique_lock<mutex> lock2(new_map_mutex_);
    orb_slam_map = orb_slam_atlas_->GetCurrentMap();
  }

  // Start of a timer -------------
  std::chrono::steady_clock::time_point start_time_to_ros_map_processing =
      std::chrono::steady_clock::now();
  map_pub_stat_timestamps_.push_back((double)(dslam_node_->now().seconds()));

  const std::vector<ORB_SLAM3::GeometricCamera *> &orb_slam_cameras =
      orb_slam_atlas_->GetAllCameras();
  std::set<ORB_SLAM3::GeometricCamera *> orb_slam_camera_set(
      orb_slam_cameras.begin(), orb_slam_cameras.end());

  // Start of a timer -------------
  std::chrono::steady_clock::time_point start_time_map_pre_save =
      std::chrono::steady_clock::now();

  orb_slam_map->PreSave(orb_slam_camera_set);

  // End of timer
  std::chrono::steady_clock::time_point end_time_map_pre_save =
      std::chrono::steady_clock::now();
  double time_map_pre_save =
      std::chrono::duration_cast<std::chrono::duration<double, std::milli>>(
          end_time_map_pre_save - start_time_map_pre_save)
          .count();
  pre_save_map_ms_.push_back(time_map_pre_save);

  // Start of a timer -------------
  std::chrono::steady_clock::time_point start_time_to_ros_map_conv =
      std::chrono::steady_clock::now();
  orbslam3_interfaces::msg::Map::SharedPtr ros_map;
  {
    unique_lock<mutex> lock(update_mutex_);
    if (updated_local_kf_ids_.size() > kf_map_batch_size_) {
      std::set<unsigned long int> current_kf_batch_ids;
      // Start with the highest KeyFrame IDs in the first batch.
      if (map_pub_index_ == 0) {
        while (current_kf_batch_ids.size() < kf_map_batch_size_) {
          if (updated_local_kf_ids_.empty())
            break;

          auto rit = updated_local_kf_ids_.rbegin();
          ORB_SLAM3::KeyFrame *orb_slam_temp_kf =
              dslam_observer_->GetKeyFrame(*rit);
          if (!orb_slam_temp_kf) {

            updated_local_kf_ids_.erase(*rit);
            continue;
          } else {

            current_kf_batch_ids.insert(*updated_local_kf_ids_.rbegin());
            updated_local_kf_ids_.erase(*updated_local_kf_ids_.rbegin());
          }
        }
        ros_map = Converter::MapConverter::OrbMapToRosMap(
            orb_slam_map, current_kf_batch_ids, updated_mp_ids_, erased_kf_ids_,
            erased_mp_ids_, dslam_observer_->GetAllKeyFrames(),
            dslam_observer_->GetAllMapPoints(), false);
      }
      // Continue draining the remaining KeyFrame IDs in bounded batches.
      else {
        while (current_kf_batch_ids.size() < kf_map_batch_size_) {
          if (updated_local_kf_ids_.empty())
            break;

          auto rit = updated_local_kf_ids_.rbegin();
          ORB_SLAM3::KeyFrame *orb_slam_temp_kf =
              dslam_observer_->GetKeyFrame(*rit);
          if (!orb_slam_temp_kf) {

            updated_local_kf_ids_.erase(*rit);
            continue;
          } else {

            current_kf_batch_ids.insert(*updated_local_kf_ids_.rbegin());
            updated_local_kf_ids_.erase(*updated_local_kf_ids_.rbegin());
          }
        }

        ros_map = Converter::MapConverter::OrbMapToRosMap(
            orb_slam_map, current_kf_batch_ids, updated_mp_ids_, erased_kf_ids_,
            erased_mp_ids_, dslam_observer_->GetAllKeyFrames(),
            dslam_observer_->GetAllMapPoints());
      }

      if (map_pub_index_ == 0)
        ros_map->mb_first_batch = true;
      // Decrease the rate of publishing so that the network does not congest
      map_pub_index_++;
    } else if (updated_local_kf_ids_.size() <= kf_map_batch_size_ &&
               !updated_local_kf_ids_.empty()) {
      ros_map = Converter::MapConverter::OrbMapToRosMap(
          orb_slam_map, updated_local_kf_ids_, updated_mp_ids_, erased_kf_ids_,
          erased_mp_ids_, dslam_observer_->GetAllKeyFrames(),
          dslam_observer_->GetAllMapPoints(), false);

      if (map_pub_index_ == 0)
        ros_map->mb_first_batch = true;

      // The remaining IDs fit in one batch, so reset the local batch state.
      updated_local_kf_ids_.clear();
      updated_mp_ids_.clear();
    }
  }

  // End of timer
  std::chrono::steady_clock::time_point end_time_to_ros_map_conv =
      std::chrono::steady_clock::now();
  double time_to_ros_map_conv =
      std::chrono::duration_cast<std::chrono::duration<double, std::milli>>(
          end_time_to_ros_map_conv - start_time_to_ros_map_conv)
          .count();
  to_ros_map_conversion_ms_.push_back(time_to_ros_map_conv);

  if (!ros_map)
    return;

  ros_map->from_module_id = dslam_observer_->GetTaskModule();

  if (kf_map_batch_size_ < 30) {
    kf_map_batch_size_ += 5;
    map_update_freq_ms_ += 50;
  }

  if (!ros_map->msp_keyframes.empty())
    dslam_node_->publishMap(ros_map);

  {
    unique_lock<mutex> lock2(update_mutex_);
    erased_mp_ids_.clear();
    erased_kf_ids_.clear();
  }

  // End of timer
  std::chrono::steady_clock::time_point end_time_to_ros_map_processing =
      std::chrono::steady_clock::now();
  double time_to_ros_map_processing =
      std::chrono::duration_cast<std::chrono::duration<double, std::milli>>(
          end_time_to_ros_map_processing - start_time_to_ros_map_processing)
          .count();
  to_ros_map_processing_ms_.push_back(time_to_ros_map_processing);

  last_map_update_start_timestamp_ = std::chrono::high_resolution_clock::now();
}

void MapHandler::ProcessNewSubGlobalMap() {

  int atlas_index = 0;
  orbslam3_interfaces::msg::Atlas::SharedPtr ros_atlas =
      static_cast<orbslam3_interfaces::msg::Atlas::SharedPtr>(NULL);

  {
    unique_lock<mutex> lock(new_global_map_queue_);
    if (!new_ros_maps_.empty()) {
      unique_lock<mutex> lock(new_map_mutex_);
      new_ros_maps_.clear();
    }

    if (!new_ros_global_maps_.empty()) {
      for (int i = 0; i < new_ros_global_maps_.size(); i++) {
        orbslam3_interfaces::msg::Atlas::SharedPtr ros_new_atlas =
            new_ros_global_maps_[i];
        if (!ros_new_atlas->mb_process_data &&
            dslam_observer_->GetOmnetSimulationStatus()) {
          continue;
        }
        atlas_index = i;
        // Apply the final Atlas state only after its KeyFrame deltas arrive.
        if (ros_new_atlas->mb_last_batch &&
            dslam_kf_subscriber_->KeyFrameUpdatesInQueue() == 0) {
          ros_atlas = ros_new_atlas;
          new_ros_global_maps_.erase(new_ros_global_maps_.begin() + i);
          break;
        } else if (!ros_new_atlas->mb_last_batch) {

          // Apply intermediate-batch deletions before loading the final state.
          orbslam3_interfaces::msg::Map::SharedPtr ros_map =
              std::make_shared<orbslam3_interfaces::msg::Map>(
                  ros_new_atlas->mp_current_map);
          for (size_t i = 0; i < ros_map->mvp_erased_keyframe_ids.size(); ++i) {
            unsigned long int kf_id = ros_map->mvp_erased_keyframe_ids[i];
            ORB_SLAM3::KeyFrame *orb_slam_erased_kf =
                dslam_observer_->GetKeyFrame(kf_id);

            if (orb_slam_erased_kf) {
              dslam_observer_->EraseKeyFrame(orb_slam_erased_kf);
              orb_slam_erased_kf->SetMbToBeErased(true);
              orb_slam_erased_kf->SetBadFlag();
              orb_slam_kf_db_->erase(orb_slam_erased_kf);
              if (orb_slam_erased_kf->GetMap())
                orb_slam_erased_kf->GetMap()->EraseKeyFrame(orb_slam_erased_kf);
            } else {
              dslam_observer_->EraseKeyFrame(orb_slam_erased_kf);
              orb_slam_atlas_->GetCurrentMap()->EraseKeyFrame(kf_id);
            }
          }

          for (size_t i = 0; i < ros_map->mvp_erased_mappoint_ids.size(); ++i) {
            std::string mp_id = ros_map->mvp_erased_mappoint_ids[i];
            ORB_SLAM3::MapPoint *orb_slam_erased_mp =
                dslam_observer_->GetMapPoint(mp_id);
            if (orb_slam_erased_mp) {
              orb_slam_erased_mp->SetBadFlag();
              orb_slam_atlas_->GetCurrentMap()->EraseMapPoint(
                  orb_slam_erased_mp);
            } else {
              dslam_observer_->EraseMapPoint(orb_slam_erased_mp);
            }
          }
          new_ros_global_maps_.erase(new_ros_global_maps_.begin() + i);
        }
      }
    }
  }

  if (!ros_atlas) {
    return;
  }

  // Start of a timer -------------
  std::chrono::steady_clock::time_point start_time_to_orb_atlas_processing =
      std::chrono::steady_clock::now();
  atlas_sub_stat_timestamps_.push_back((double)(dslam_node_->now().seconds()));

  orbslam3_interfaces::msg::Map::SharedPtr ros_map =
      std::make_shared<orbslam3_interfaces::msg::Map>(
          ros_atlas->mp_current_map);

  // Create map data structures for postloads
  std::unordered_map<std::string, ORB_SLAM3::MapPoint *>
      orb_slam_map_points_by_id;
  std::vector<bool> new_map_point_flags;

  std::map<long unsigned int, ORB_SLAM3::KeyFrame *> orb_slam_key_frames_by_id;

  std::map<unsigned int, ORB_SLAM3::GeometricCamera *> orb_slam_cameras;
  // Get maps and the map where KF is
  ORB_SLAM3::Map *orb_slam_merge_map = static_cast<ORB_SLAM3::Map *>(NULL);
  ORB_SLAM3::Map *orb_slam_current_map = static_cast<ORB_SLAM3::Map *>(NULL);
  ORB_SLAM3::Map *orb_slam_remove_map = static_cast<ORB_SLAM3::Map *>(NULL);
  std::map<unsigned long int, ORB_SLAM3::Map *> &orb_slam_maps =
      dslam_observer_->GetAllMaps();

  if (ros_atlas->mb_map_merge && ros_atlas->mv_merged_map_ids.size() == 2) {
    if (orb_slam_maps[ros_atlas->mv_merged_map_ids[0]])
      orb_slam_current_map = orb_slam_maps[ros_atlas->mv_merged_map_ids[0]];
    if (orb_slam_maps[ros_atlas->mv_merged_map_ids[1]])
      orb_slam_merge_map = orb_slam_maps[ros_atlas->mv_merged_map_ids[1]];

  } else {
    orb_slam_current_map = orb_slam_maps[ros_map->mn_id];
  }

  if (!orb_slam_current_map) {
    orb_slam_atlas_->CreateNewMap();
    orb_slam_current_map = orb_slam_atlas_->GetCurrentMap();
    orb_slam_current_map->attachDistributor(dslam_observer_);
  }

  std::map<long unsigned int, ORB_SLAM3::KeyFrame *> &orb_slam_key_frames =
      dslam_observer_->GetAllKeyFrames();
  std::map<std::string, ORB_SLAM3::MapPoint *> &orb_slam_map_points =
      dslam_observer_->GetAllMapPoints();

  for (ORB_SLAM3::GeometricCamera *orb_slam_camera :
       orb_slam_atlas_->GetAllCameras()) {
    orb_slam_cameras[orb_slam_camera->GetId()] = orb_slam_camera;
  }

  // Start of a timer -------------
  std::chrono::steady_clock::time_point start_time_atlas_update =
      std::chrono::steady_clock::now();

  // Convert and post-load the ROS map before injecting it into the Atlas.
  ORB_SLAM3::Map *orb_slam_temp_map = static_cast<ORB_SLAM3::Map *>(NULL);
  orb_slam_temp_map =
      Converter::MapConverter::RosMapToOrbMap(ros_map, orb_slam_temp_map);

  bool is_kf_unprocessed = false;
  const unsigned int task_module_id = dslam_observer_->GetTaskModule();
  orb_slam_temp_map->PostLoad(
      orb_slam_kf_db_, orb_slam_system_->GetORBVocabulary(),
      orb_slam_key_frames, orb_slam_map_points, orb_slam_cameras,
      &is_kf_unprocessed, task_module_id);
  dslam_observer_->InjectMap(orb_slam_temp_map, orb_slam_current_map,
                             ros_atlas->from_module_id);

  dslam_observer_->is_map_up_to_date_ = true;
  // End of timer
  std::chrono::steady_clock::time_point end_time_atlas_update =
      std::chrono::steady_clock::now();
  double time_atlas_update =
      std::chrono::duration_cast<std::chrono::duration<double, std::milli>>(
          end_time_atlas_update - start_time_atlas_update)
          .count();
  update_only_atlas_ms_.push_back(time_atlas_update);

  // All what has happened in between is irrelevant
  {
    unique_lock<std::mutex> lock(new_map_mutex_);
    unique_lock<mutex> lock2(new_global_map_queue_);
  }

  std::vector<ORB_SLAM3::MapPoint *> orb_slam_temp_mps;
  std::vector<bool> new_key_frame_flags;
  orb_slam_temp_mps.reserve(2000);
  new_map_point_flags.reserve(2000);

  for (int i = 0; i < ros_map->msp_map_points.size(); ++i) {
    orbslam3_interfaces::msg::MapPoint::SharedPtr ros_mp =
        std::make_shared<orbslam3_interfaces::msg::MapPoint>(
            ros_map->msp_map_points[i]);

    ORB_SLAM3::MapPoint *orb_slam_temp_mp =
        static_cast<ORB_SLAM3::MapPoint *>(NULL);
    ORB_SLAM3::MapPoint *orb_slam_existing_mp =
        dslam_observer_->GetMapPoint(ros_mp->m_str_hex_id);
    if (orb_slam_existing_mp) {
      if (orb_slam_existing_mp->isBad() || ros_mp->mb_bad) {
        orb_slam_existing_mp->SetBadFlag();
        continue;
      }
      ORB_SLAM3::MapPoint *orb_slam_copy_mp =
          new ORB_SLAM3::MapPoint(*orb_slam_existing_mp);
      orb_slam_temp_mp =
          dslam_observer_->ConvertMapPoint(ros_mp, orb_slam_copy_mp);
      if (orb_slam_maps[ros_mp->mp_map_id])
        orb_slam_existing_mp->UpdateMap(orb_slam_maps[ros_mp->mp_map_id]);
      new_map_point_flags.push_back(false);
    } else if (!orb_slam_existing_mp && !ros_mp->mb_bad) {

      orb_slam_existing_mp = static_cast<ORB_SLAM3::MapPoint *>(NULL);
      orb_slam_temp_mp =
          dslam_observer_->ConvertMapPoint(ros_mp, orb_slam_existing_mp);
      new_map_point_flags.push_back(true);
      dslam_observer_->AddMapPoint(orb_slam_temp_mp);
    }

    if (orb_slam_temp_mp)
      orb_slam_temp_mps.push_back(orb_slam_temp_mp);
  }

  for (ORB_SLAM3::MapPoint *orb_slam_temp_mp : orb_slam_temp_mps) {

    orb_slam_temp_mp->PostLoad(orb_slam_key_frames, orb_slam_map_points,
                               &is_kf_unprocessed, task_module_id);
    orb_slam_temp_mp->ComputeDistinctiveDescriptors();
  }

  for (size_t i = 0; i < orb_slam_temp_mps.size(); ++i) {
    ORB_SLAM3::MapPoint *orb_slam_temp_mp = orb_slam_temp_mps[i];
    bool is_new_map_point = new_map_point_flags[i];
    if (!orb_slam_temp_mp)
      continue;

    ORB_SLAM3::MapPoint *orb_slam_existing_mp =
        dslam_observer_->GetMapPoint(orb_slam_temp_mp->mstrHexId);
    if (!orb_slam_existing_mp) {
      orb_slam_existing_mp = static_cast<ORB_SLAM3::MapPoint *>(NULL);
      is_new_map_point = true;
    }

    dslam_observer_->InjectMapPoint(orb_slam_temp_mp, orb_slam_existing_mp,
                                    is_new_map_point);
    if (orb_slam_existing_mp && orb_slam_existing_mp->isBad())
      orb_slam_existing_mp->SetBadFlag();
    else if (orb_slam_temp_mp && orb_slam_temp_mp->isBad())
      orb_slam_temp_mp->SetBadFlag();
  }

  // Remove objects marked erased in this Atlas batch.
  for (size_t i = 0; i < ros_map->mvp_erased_keyframe_ids.size(); ++i) {
    unsigned long int kf_id = ros_map->mvp_erased_keyframe_ids[i];
    ORB_SLAM3::KeyFrame *orb_slam_erased_kf =
        dslam_observer_->GetKeyFrame(kf_id);

    if (orb_slam_erased_kf) {
      dslam_observer_->EraseKeyFrame(orb_slam_erased_kf);
      orb_slam_erased_kf->SetMbToBeErased(true);
      orb_slam_erased_kf->SetBadFlag();
      orb_slam_kf_db_->erase(orb_slam_erased_kf);
      if (orb_slam_erased_kf->GetMap())
        orb_slam_erased_kf->GetMap()->EraseKeyFrame(orb_slam_erased_kf);
    } else {
      dslam_observer_->EraseKeyFrame(orb_slam_erased_kf);
      orb_slam_current_map->EraseKeyFrame(kf_id);
    }
  }

  for (size_t i = 0; i < ros_map->mvp_erased_mappoint_ids.size(); ++i) {
    std::string mp_id = ros_map->mvp_erased_mappoint_ids[i];
    ORB_SLAM3::MapPoint *orb_slam_erased_mp = orb_slam_map_points[mp_id];
    if (orb_slam_erased_mp) {
      orb_slam_erased_mp->SetBadFlag();
      if (orb_slam_erased_mp->GetMap())
        orb_slam_erased_mp->GetMap()->EraseMapPoint(orb_slam_erased_mp);
    } else {
      dslam_observer_->EraseMapPoint(orb_slam_erased_mp);
    }
  }

  auto orb_slam_all_kfs = orb_slam_atlas_->GetAllKeyFrames();
  for (auto orb_slam_temp_kf : orb_slam_all_kfs) {
    if (orb_slam_temp_kf) {
      if (orb_slam_temp_kf->GetLastModule() == 1 || orb_slam_temp_kf->isBad()) {
        dslam_observer_->EraseKeyFrame(orb_slam_temp_kf);
        orb_slam_temp_kf->SetMbToBeErased(true);
        orb_slam_temp_kf->SetBadFlag();
        orb_slam_kf_db_->erase(orb_slam_temp_kf);
        if (orb_slam_temp_kf->GetMap())
          orb_slam_temp_kf->GetMap()->EraseKeyFrame(orb_slam_temp_kf);
      }
    } else {
      dslam_observer_->EraseKeyFrame(orb_slam_temp_kf);
    }
  }

  auto orb_slam_all_mps = orb_slam_atlas_->GetAllMapPoints();
  for (auto orb_slam_temp_mp : orb_slam_all_mps) {
    if (orb_slam_temp_mp) {
      if ((orb_slam_temp_mp->GetLastModule() == 1) ||
          orb_slam_temp_mp->isBad()) {
        orb_slam_temp_mp->SetBadFlag();
        if (orb_slam_temp_mp->GetMap())
          orb_slam_temp_mp->GetMap()->EraseMapPoint(orb_slam_temp_mp);
      }
    } else {
      dslam_observer_->EraseMapPoint(orb_slam_temp_mp);
    }
  }

  if (ros_atlas->mb_map_merge) {
    std::cout << "------------ Removing map=" << orb_slam_merge_map->GetId()
              << ", keeping map=" << orb_slam_current_map->GetId() << std::endl;
    std::vector<ORB_SLAM3::KeyFrame *> orb_slam_kfs =
        orb_slam_merge_map->GetAllKeyFrames();
    std::vector<ORB_SLAM3::MapPoint *> orb_slam_mps =
        orb_slam_merge_map->GetAllMapPoints();
    for (ORB_SLAM3::KeyFrame *orb_slam_kf : orb_slam_kfs) {
      if (orb_slam_kf) {
        orb_slam_merge_map->EraseKeyFrame(orb_slam_kf);
      }
    }

    for (ORB_SLAM3::MapPoint *orb_slam_mp : orb_slam_mps) {
      if (orb_slam_mp) {
        orb_slam_merge_map->EraseMapPoint(orb_slam_mp);
      }
    }

    orb_slam_atlas_->SetMapBad(orb_slam_merge_map);

    dslam_observer_->EraseMap(orb_slam_merge_map);
    orb_slam_atlas_->RemoveBadMaps();
    orb_slam_current_map->SetCurrentMap();

    orb_slam_current_map->ClearUpdatedMPIds();
    orb_slam_current_map->ClearUpdatedKFIds();
    orb_slam_current_map->ClearErasedData();
  }

  orb_slam_local_mapping_->mbGBARunning = false;
  orb_slam_local_mapping_->Release();
  orb_slam_loop_closing_->SetRunning(false);
  orb_slam_local_mapping_->SetAcceptKeyFrames(true);
  last_global_action_type_ = -1;

  // End of timer
  std::chrono::steady_clock::time_point end_time_to_orb_atlas_processing =
      std::chrono::steady_clock::now();

  // Calculate difference
  double time_to_orb_atlas_processing =
      std::chrono::duration_cast<std::chrono::duration<double, std::milli>>(
          end_time_to_orb_atlas_processing - start_time_to_orb_atlas_processing)
          .count();
  to_orb_atlas_processing_ms_.push_back(time_to_orb_atlas_processing);
}

void MapHandler::ProcessNewSubLocalMap() {
  orbslam3_interfaces::msg::Map::SharedPtr ros_map =
      static_cast<orbslam3_interfaces::msg::Map::SharedPtr>(NULL);
  {
    unique_lock<mutex> lock(new_map_mutex_);
    if (!new_ros_maps_.empty()) {
      for (int i = 0; i < new_ros_maps_.size(); i++) {
        orbslam3_interfaces::msg::Map::SharedPtr queued_ros_map =
            new_ros_maps_[i];
        if (!queued_ros_map->mb_process_data &&
            dslam_observer_->GetOmnetSimulationStatus()) {
          if ((i + 1) < new_ros_maps_.size()) {
            orbslam3_interfaces::msg::Map::SharedPtr next_queued_ros_map =
                new_ros_maps_[i + 1];
            if (next_queued_ros_map && !next_queued_ros_map->mb_process_data) {
              continue;
            }

          } else {
            continue;
          }
        }

        ros_map = queued_ros_map;

        // Queue KeyFrame deltas before applying the containing local Map.
        for (orbslam3_interfaces::msg::KeyFrameUpdate &ros_kf_update_message :
             ros_map->msp_keyframes) {
          orbslam3_interfaces::msg::KeyFrameUpdate::SharedPtr ros_kf_update =
              std::make_shared<orbslam3_interfaces::msg::KeyFrameUpdate>(
                  ros_kf_update_message);
          ros_kf_update->from_module_id = ros_map->from_module_id;
          dslam_kf_subscriber_->InsertNewKeyFrame(ros_kf_update);
        }
        new_ros_maps_.erase(new_ros_maps_.begin() + i);
        if (orb_slam_loop_closing_->CheckIfRunning() ||
            !new_ros_global_maps_.empty())
          continue;
        else
          break;
      }
    }
  }

  if (!ros_map) {
    unique_lock<mutex> lock(new_map_mutex_);
    return;
  }

  // Start of a timer -------------
  std::chrono::steady_clock::time_point start_time_to_orb_map_processing =
      std::chrono::steady_clock::now();
  map_sub_start_timestamps_.push_back((double)(dslam_node_->now().seconds()));

  // Get maps and the map where KF is
  std::map<unsigned long int, ORB_SLAM3::Map *> &orb_slam_maps =
      dslam_observer_->GetAllMaps();
  ORB_SLAM3::Map *orb_slam_current_map = orb_slam_maps[ros_map->mn_id];

  if (!orb_slam_current_map) {
    orb_slam_atlas_->CreateNewMap();
    orb_slam_current_map = orb_slam_atlas_->GetCurrentMap();
    orb_slam_current_map->attachDistributor(dslam_observer_);
    orb_slam_local_mapping_->Release();
    orb_slam_loop_closing_->SetRunning(false);
    orb_slam_local_mapping_->SetAcceptKeyFrames(true);
  }
  // Create map data structures for postloads
  std::map<std::string, ORB_SLAM3::MapPoint *> &orb_slam_map_points =
      dslam_observer_->GetAllMapPoints();
  std::unordered_map<std::string, ORB_SLAM3::MapPoint *>
      orb_slam_map_points_by_id;

  std::map<long unsigned int, ORB_SLAM3::KeyFrame *> &orb_slam_key_frames =
      dslam_observer_->GetAllKeyFrames();
  std::vector<bool> new_key_frame_flags;
  std::map<long unsigned int, ORB_SLAM3::KeyFrame *> orb_slam_key_frames_by_id;

  std::map<unsigned int, ORB_SLAM3::GeometricCamera *> orb_slam_cameras;

  for (ORB_SLAM3::GeometricCamera *orb_slam_camera :
       orb_slam_atlas_->GetAllCameras()) {
    orb_slam_cameras[orb_slam_camera->GetId()] = orb_slam_camera;
  }

  // Start of a timer -------------
  std::chrono::steady_clock::time_point start_time_map_update =
      std::chrono::steady_clock::now();

  // Convert and post-load the ROS map before injecting it into the current Map.
  ORB_SLAM3::Map *orb_slam_temp_map = static_cast<ORB_SLAM3::Map *>(NULL);
  orb_slam_temp_map =
      Converter::MapConverter::RosMapToOrbMap(ros_map, orb_slam_temp_map);

  bool is_kf_unprocessed = false;
  const unsigned int task_module_id = dslam_observer_->GetTaskModule();
  orb_slam_temp_map->PostLoad(
      orb_slam_kf_db_, orb_slam_system_->GetORBVocabulary(),
      orb_slam_key_frames, orb_slam_map_points, orb_slam_cameras,
      &is_kf_unprocessed, task_module_id);

  dslam_observer_->InjectMap(orb_slam_temp_map, orb_slam_current_map,
                             ros_map->from_module_id);

  dslam_observer_->is_map_up_to_date_ = true;

  kfs_in_atlas_.push_back(orb_slam_current_map->GetAllKeyFrames().size());
  mps_in_atlas_.push_back(orb_slam_current_map->GetAllMapPoints().size());

  // End of timer
  std::chrono::steady_clock::time_point end_time_map_update =
      std::chrono::steady_clock::now();
  double time_map_update =
      std::chrono::duration_cast<std::chrono::duration<double, std::milli>>(
          end_time_map_update - start_time_map_update)
          .count();
  update_only_map_ms_.push_back(time_map_update);

  std::vector<ORB_SLAM3::MapPoint *> orb_slam_temp_mps;
  std::vector<bool> new_map_point_flags;
  orb_slam_temp_mps.reserve(2000);
  new_map_point_flags.reserve(2000);

  for (int i = 0; i < ros_map->msp_map_points.size(); ++i) {
    orbslam3_interfaces::msg::MapPoint::SharedPtr ros_mp =
        std::make_shared<orbslam3_interfaces::msg::MapPoint>(
            ros_map->msp_map_points[i]);
    if (task_module_id == 3 && ros_mp->mn_last_module == 3)
      continue;

    ORB_SLAM3::MapPoint *orb_slam_temp_mp =
        static_cast<ORB_SLAM3::MapPoint *>(NULL);
    ORB_SLAM3::MapPoint *orb_slam_existing_mp =
        dslam_observer_->GetMapPoint(ros_mp->m_str_hex_id);
    if (orb_slam_existing_mp) {
      if (orb_slam_existing_mp->isBad() || ros_mp->mb_bad) {
        orb_slam_existing_mp->SetBadFlag();
        continue;
      }
      ORB_SLAM3::MapPoint *orb_slam_copy_mp =
          new ORB_SLAM3::MapPoint(*orb_slam_existing_mp);
      orb_slam_temp_mp =
          dslam_observer_->ConvertMapPoint(ros_mp, orb_slam_copy_mp);
      if (orb_slam_maps[ros_mp->mp_map_id])
        orb_slam_existing_mp->UpdateMap(orb_slam_maps[ros_mp->mp_map_id]);
      new_map_point_flags.push_back(false);
    } else if (!orb_slam_existing_mp && !ros_mp->mb_bad) {

      orb_slam_existing_mp = static_cast<ORB_SLAM3::MapPoint *>(NULL);
      orb_slam_temp_mp =
          dslam_observer_->ConvertMapPoint(ros_mp, orb_slam_existing_mp);
      new_map_point_flags.push_back(true);
      dslam_observer_->AddMapPoint(orb_slam_temp_mp);
    }

    if (orb_slam_temp_mp)
      orb_slam_temp_mps.push_back(orb_slam_temp_mp);
  }

  for (ORB_SLAM3::MapPoint *orb_slam_temp_mp : orb_slam_temp_mps) {

    orb_slam_temp_mp->PostLoad(orb_slam_key_frames, orb_slam_map_points,
                               &is_kf_unprocessed, task_module_id);
    orb_slam_temp_mp->ComputeDistinctiveDescriptors();
  }

  for (size_t i = 0; i < orb_slam_temp_mps.size(); ++i) {
    ORB_SLAM3::MapPoint *orb_slam_temp_mp = orb_slam_temp_mps[i];
    bool is_new_map_point = new_map_point_flags[i];
    if (!orb_slam_temp_mp)
      continue;

    ORB_SLAM3::MapPoint *orb_slam_existing_mp =
        dslam_observer_->GetMapPoint(orb_slam_temp_mp->mstrHexId);
    if (!orb_slam_existing_mp) {
      orb_slam_existing_mp = static_cast<ORB_SLAM3::MapPoint *>(NULL);
      is_new_map_point = true;
    }

    dslam_observer_->InjectMapPoint(orb_slam_temp_mp, orb_slam_existing_mp,
                                    is_new_map_point);
    if (orb_slam_existing_mp && orb_slam_existing_mp->isBad())
      orb_slam_existing_mp->SetBadFlag();
    else if (orb_slam_temp_mp && orb_slam_temp_mp->isBad())
      orb_slam_temp_mp->SetBadFlag();
  }

  // Apply the Map's deletion lists after injecting its live objects.
  {
    unique_lock<mutex> lock(orb_slam_current_map->mMutexMapUpdate);
    for (size_t i = 0; i < ros_map->mvp_erased_keyframe_ids.size(); ++i) {
      unsigned long int kf_id = ros_map->mvp_erased_keyframe_ids[i];
      ORB_SLAM3::KeyFrame *orb_slam_erased_kf =
          dslam_observer_->GetKeyFrame(kf_id);
      if (orb_slam_erased_kf) {
        dslam_observer_->EraseKeyFrame(orb_slam_erased_kf);
        orb_slam_erased_kf->SetMbToBeErased(true);
        orb_slam_erased_kf->SetBadFlag();
        orb_slam_kf_db_->erase(orb_slam_erased_kf);
        if (orb_slam_erased_kf->GetMap())
          orb_slam_erased_kf->GetMap()->EraseKeyFrame(orb_slam_erased_kf);

      } else {
        orb_slam_current_map->EraseKeyFrame(kf_id);
        dslam_observer_->EraseKeyFrame(orb_slam_erased_kf);
      }
    }

    for (size_t i = 0; i < ros_map->mvp_erased_mappoint_ids.size(); ++i) {
      std::string mp_id = ros_map->mvp_erased_mappoint_ids[i];
      ORB_SLAM3::MapPoint *orb_slam_erased_mp =
          dslam_observer_->GetMapPoint(mp_id);
      if (orb_slam_erased_mp) {
        orb_slam_erased_mp->SetBadFlag();
        if (orb_slam_erased_mp->GetMap())
          orb_slam_erased_mp->GetMap()->EraseMapPoint(orb_slam_erased_mp);
      } else {
        dslam_observer_->EraseMapPoint(orb_slam_erased_mp);
      }
    }
  }
}

int MapHandler::GlobalMapsInQueue() {
  unique_lock<std::mutex> lock(new_map_mutex_);
  return orb_global_map_queue_.size();
}

int MapHandler::LocalMapsInQueue() {
  unique_lock<std::mutex> lock(new_map_mutex_);
  return orb_map_queue_.size();
}

bool MapHandler::CheckNewUpdates() {
  unique_lock<mutex> lock(new_map_mutex_);
  return (orb_slam_atlas_->GetCurrentMap()->GetUpdatedKFIds().size() > 0);
}

bool MapHandler::CheckPubLocalMaps() {
  unique_lock<mutex> lock(new_map_mutex_);
  std::chrono::high_resolution_clock::time_point map_update_check_time =
      std::chrono::high_resolution_clock::now();
  auto map_update_elapsed_time =
      std::chrono::duration_cast<std::chrono::milliseconds>(
          map_update_check_time - last_map_update_start_timestamp_);
  auto elapsed_time_ms = map_update_elapsed_time.count();

  if (elapsed_time_ms > map_update_freq_ms_ &&
      updated_local_kf_ids_.size() > 2) {
    return true;
  }

  return false;
}

bool MapHandler::CheckSubLocalMaps() {
  unique_lock<mutex> lock(new_map_mutex_);
  return (!new_ros_maps_.empty());
}

bool MapHandler::CheckPubGlobalMaps() {
  unique_lock<mutex> lock(new_global_map_queue_);
  std::chrono::high_resolution_clock::time_point atlas_update_check_time =
      std::chrono::high_resolution_clock::now();
  auto atlas_update_elapsed_time =
      std::chrono::duration_cast<std::chrono::milliseconds>(
          atlas_update_check_time - last_atlas_update_start_timestamp_);
  auto elapsed_time_ms = atlas_update_elapsed_time.count();

  return (elapsed_time_ms > global_map_update_freq_ms_ &&
          (!orb_global_map_queue_.empty() || !updated_global_kf_ids_.empty()));
}

bool MapHandler::CheckSubGlobalMaps() {
  unique_lock<mutex> lock(new_global_map_queue_);
  return (!new_ros_global_maps_.empty());
}

void MapHandler::InsertNewUpdatedLocalKF(ORB_SLAM3::KeyFrame *orb_slam_kf) {
  unique_lock<mutex> lock(update_mutex_);
  updated_local_kf_ids_.insert(orb_slam_kf->mnId);
}

void MapHandler::InsertNewUpdatedLocalMP(ORB_SLAM3::MapPoint *orb_slam_mp) {
  unique_lock<mutex> lock(update_mutex_);
  updated_mp_ids_.insert(orb_slam_mp->mstrHexId);
}

void MapHandler::InsertNewUpdatedLocalMP(std::string mp_id) {
  unique_lock<mutex> lock(update_mutex_);
  updated_mp_ids_.insert(mp_id);
}

void MapHandler::InsertNewPubLocalMap() {
  unique_lock<mutex> lock(new_map_mutex_);

  ORB_SLAM3::Map *orb_slam_map = orb_slam_atlas_->GetCurrentMap();
  // Snapshot change IDs before clearing the Map's update and erasure sets.
  const std::set<unsigned long int> &updated_kf_ids =
      orb_slam_map->GetUpdatedKFIds();
  std::set<std::string> updated_mp_ids = orb_slam_map->GetUpdatedMPIds();

  const std::set<std::string> &erased_mp_ids = orb_slam_map->GetErasedMPIds();
  const std::set<unsigned long int> &erased_kf_ids =
      orb_slam_map->GetErasedKFIds();

  {
    unique_lock<mutex> lock2(update_mutex_);
    for (auto const &kf_id : erased_kf_ids) {
      erased_kf_ids_.insert(kf_id);
      dslam_observer_->EraseKeyFrame(kf_id);
    }

    for (auto const &mp_id : erased_mp_ids) {
      erased_mp_ids_.insert(mp_id);
      dslam_observer_->EraseMapPoint(mp_id);
    }
  }

  {
    unique_lock<mutex> lock2(update_mutex_);
    updated_local_kf_ids_.insert(updated_kf_ids.begin(), updated_kf_ids.end());
  }

  for (std::set<std::string>::iterator it = updated_mp_ids.begin();
       it != updated_mp_ids.end(); ++it) {
    InsertNewUpdatedLocalMP(*it);
  }

  if (orb_slam_local_mapping_->mbGBARunning) {
    for (const auto &mp_id : orb_slam_local_mapping_->msNewMapPointIds) {
      future_erase_mp_ids_.insert(mp_id);
    }
  }

  orb_slam_map->ClearErasedData();
  orb_slam_map->ClearUpdatedMPIds();
  orb_slam_map->ClearUpdatedKFIds();

  // Make next update instant
  map_update_freq_ms_ = 50;
  map_pub_index_ = 0;
}

void MapHandler::InsertNewPubLocalMap(ORB_SLAM3::Map *orb_slam_map) {
  unique_lock<mutex> lock(new_map_mutex_);

  // Snapshot change IDs before clearing the Map's update and erasure sets.
  const std::set<unsigned long int> &updated_kf_ids =
      orb_slam_map->GetUpdatedKFIds();
  std::set<std::string> updated_mp_ids = orb_slam_map->GetUpdatedMPIds();

  const std::set<std::string> &erased_mp_ids = orb_slam_map->GetErasedMPIds();
  const std::set<unsigned long int> &erased_kf_ids =
      orb_slam_map->GetErasedKFIds();

  const std::set<std::string> &all_erased_mp_ids =
      dslam_observer_->all_erased_mp_ids_;
  const std::set<unsigned long int> &all_erased_kf_ids =
      dslam_observer_->all_erased_kf_ids_;

  {
    unique_lock<mutex> lock2(update_mutex_);
    for (auto const &kf_id : erased_kf_ids) {
      erased_kf_ids_.insert(kf_id);
      dslam_observer_->EraseKeyFrame(kf_id);
    }

    for (auto const &mp_id : erased_mp_ids) {
      erased_mp_ids_.insert(mp_id);
      dslam_observer_->EraseMapPoint(mp_id);
    }

    for (auto const &kf_id : future_erase_kf_ids_) {
      erased_kf_ids_.insert(kf_id);
      dslam_observer_->EraseKeyFrame(kf_id);
    }
    future_erase_kf_ids_.clear();

    for (auto const &kf_id : all_erased_kf_ids) {
      erased_kf_ids_.insert(kf_id);
    }
    for (auto const &mp_id : all_erased_mp_ids) {
      erased_mp_ids_.insert(mp_id);
    }

    dslam_observer_->all_erased_kf_ids_.clear();
    dslam_observer_->all_erased_mp_ids_.clear();
  }

  {
    unique_lock<mutex> lock2(update_mutex_);
    updated_local_kf_ids_.insert(updated_kf_ids.begin(), updated_kf_ids.end());
    updated_mp_ids_.insert(updated_mp_ids.begin(), updated_mp_ids.end());
  }

  orb_slam_map->ClearErasedData();
  orb_slam_map->ClearUpdatedMPIds();
  orb_slam_map->ClearUpdatedKFIds();

  // Make next update instant
  map_update_freq_ms_ = 50;
  map_pub_index_ = 0;
}

void MapHandler::InsertNewSubLocalMap(
    orbslam3_interfaces::msg::Map::SharedPtr ros_map) {
  dslam_observer_->is_map_up_to_date_ = false;
  {
    unique_lock<mutex> lock(new_map_mutex_);
    new_ros_maps_.push_back(ros_map);
  }
}

void MapHandler::InsertNewPubGlobalMap(
    std::tuple<bool, bool, std::vector<unsigned long int>> atlas_update) {
  // Queue the Atlas action and collect changes from its current Map.
  // Queue the Atlas action and collect changes from its current Map.
  {
    unique_lock<mutex> lock(new_global_map_queue_);
    orb_global_map_queue_.push_back(atlas_update);
  }

  if (std::get<0>(atlas_update)) {
    unsigned long int current_map_id = std::get<2>(atlas_update)[0];
    unsigned long int merge_map_id = std::get<2>(atlas_update)[1];
    dslam_observer_->EraseMap(current_map_id);
    dslam_observer_->EraseMap(merge_map_id);
    dslam_observer_->AddMap(orb_slam_atlas_->GetCurrentMap());
  }

  const std::set<unsigned long int> &updated_kf_ids =
      orb_slam_atlas_->GetCurrentMap()->GetUpdatedKFIds();
  const std::set<std::string> &updated_mp_ids =
      orb_slam_atlas_->GetCurrentMap()->GetUpdatedMPIds();

  const std::set<std::string> &erased_mp_ids =
      orb_slam_atlas_->GetCurrentMap()->GetErasedMPIds();
  const std::set<unsigned long int> &erased_kf_ids =
      orb_slam_atlas_->GetCurrentMap()->GetErasedKFIds();

  {
    unique_lock<mutex> lock(update_mutex_);
    erased_kf_ids_.insert(erased_kf_ids.begin(), erased_kf_ids.end());
    erased_mp_ids_.insert(erased_mp_ids.begin(), erased_mp_ids.end());

    updated_global_kf_ids_.insert(updated_kf_ids.begin(), updated_kf_ids.end());
    updated_global_mp_ids_.insert(updated_mp_ids.begin(), updated_mp_ids.end());
  }

  orb_slam_atlas_->GetCurrentMap()->ClearUpdatedKFIds();
  orb_slam_atlas_->GetCurrentMap()->ClearUpdatedMPIds();

  {
    unique_lock<mutex> lock(update_mutex_);
    std::cout << "Current map ID=" << orb_slam_atlas_->GetCurrentMap()->GetId()
              << ", KFs in map="
              << orb_slam_atlas_->GetCurrentMap()->GetAllKeyFrames().size()
              << ", MPs="
              << orb_slam_atlas_->GetCurrentMap()->GetAllMapPoints().size()
              << ", number of maps in Atlas="
              << orb_slam_atlas_->GetAllMaps().size() << std::endl;
    std::cout << "KF updates (tempUpdatedKFs)=" << updated_global_kf_ids_.size()
              << ", number of keyframes (GetAllKeyFrames)="
              << orb_slam_atlas_->GetCurrentMap()->GetAllKeyFrames().size()
              << ", MapPoint updates (updated_global_mp_ids_)="
              << updated_global_mp_ids_.size()
              << ", number of MapPoints (GetAllMapPoints)="
              << orb_slam_atlas_->GetCurrentMap()->GetAllMapPoints().size()
              << std::endl;

    for (auto it = updated_global_kf_ids_.begin();
         it != updated_global_kf_ids_.end();) {
      auto kf_id = *it;
      auto orb_slam_kf = dslam_observer_->GetKeyFrame(kf_id);
      if (orb_slam_kf &&
          orb_slam_kf->GetMap() == orb_slam_atlas_->GetCurrentMap()) {
        orb_slam_kf->mbLCDone = true;
        orb_slam_kf->SetLastModule(3);
        ++it;
      } else {
        it = updated_global_kf_ids_.erase(it);
        erased_kf_ids_.insert(kf_id);
      }
    }

    for (auto it = updated_global_mp_ids_.begin();
         it != updated_global_mp_ids_.end();) {
      auto mp_id = *it;
      auto orb_slam_mp = dslam_observer_->GetMapPoint(mp_id);
      if (orb_slam_mp &&
          orb_slam_mp->GetMap() == orb_slam_atlas_->GetCurrentMap()) {
        orb_slam_mp->SetLastModule(3);
        ++it;
      } else {
        it = updated_global_mp_ids_.erase(it);
        erased_mp_ids_.insert(mp_id);
      }
    }
  }

  // Make next update instant
  global_map_update_freq_ms_ = 0;
  kf_atlas_batch_size_ = 10;
}

void MapHandler::InsertNewSubGlobalMap(
    orbslam3_interfaces::msg::Atlas::SharedPtr ros_atlas) {
  if (CheckPubLocalMaps()) {
    unique_lock<mutex> lock2(update_mutex_);
    updated_local_kf_ids_.clear();
    updated_mp_ids_.clear();
  }

  if (!dslam_observer_->GetOmnetSimulationStatus()) {
    if (ros_atlas->mb_map_merge)
      last_global_action_type_ = 0;
    else if (ros_atlas->mb_loop_closer)
      last_global_action_type_ = 1;

    {
      if (ros_atlas->mn_batch_number == 0) {

        if (ros_atlas->mb_map_merge) {
          // Apply the merge's map-ID changes before queueing its KeyFrame
          // updates.
          // TODO: To update that the current map frames are merged so that only
          // keyframes are stored in the trajectory

          ORB_SLAM3::Map *orb_slam_current_map;
          ORB_SLAM3::Map *orb_slam_merge_map;
          for (const auto &orb_slam_map : orb_slam_atlas_->GetAllMaps()) {
            if (orb_slam_map &&
                orb_slam_map->GetId() == ros_atlas->mv_merged_map_ids[0])
              orb_slam_current_map = orb_slam_map;
            else if (orb_slam_map &&
                     orb_slam_map->GetId() == ros_atlas->mv_merged_map_ids[1])
              orb_slam_merge_map = orb_slam_map;
          }

          dslam_observer_->EraseMap(orb_slam_merge_map->GetId());
          dslam_observer_->EraseMap(orb_slam_current_map->GetId());

          orb_slam_atlas_->ChangeMap(orb_slam_merge_map);

          auto current_map_id = orb_slam_current_map->GetId();
          auto merge_map_id = orb_slam_merge_map->GetId();
          orb_slam_merge_map->ChangeId(current_map_id);

          orb_slam_current_map->ChangeId(merge_map_id);

          // orb_slam_atlas_->SetMapBad(orb_slam_current_map);
          orb_slam_current_map->IncreaseChangeIndex();
          orb_slam_merge_map->IncreaseChangeIndex();

          dslam_observer_->AddMap(orb_slam_merge_map);
          dslam_observer_->AddMap(orb_slam_current_map);

          orb_slam_tracker_->UpdateFromLocalMapping(orb_slam_merge_map,
                                                    orb_slam_current_map);
        }
      }

      orbslam3_interfaces::msg::Map::SharedPtr ros_map =
          std::make_shared<orbslam3_interfaces::msg::Map>(
              ros_atlas->mp_current_map);

      std::cout << "New Global Map (batch=" << ros_atlas->mn_batch_number
                << "): KFs=" << ros_map->msp_keyframes.size()
                << ", MPs=" << ros_map->msp_map_points.size()
                << ". Deleted. KFs=" << ros_map->mvp_erased_keyframe_ids.size()
                << ", MPs=" << ros_map->mvp_erased_mappoint_ids.size()
                << std::endl;

      for (orbslam3_interfaces::msg::KeyFrameUpdate &ros_kf_update_message :
           ros_map->msp_keyframes) {
        orbslam3_interfaces::msg::KeyFrameUpdate::SharedPtr ros_kf_update =
            std::make_shared<orbslam3_interfaces::msg::KeyFrameUpdate>(
                ros_kf_update_message);
        ros_kf_update->from_module_id = ros_atlas->from_module_id;

        dslam_kf_subscriber_->InsertNewKeyFrame(ros_kf_update);
      }
    }
  }

  {
    unique_lock<mutex> lock(new_global_map_queue_);
    new_ros_global_maps_.push_back(ros_atlas);
  }
}
void MapHandler::ResetLocalQueue() {
  unique_lock<mutex> lock(new_map_mutex_);
  unique_lock<mutex> lock2(update_mutex_);

  updated_mp_ids_.clear();
  updated_local_kf_ids_.clear();

  new_ros_maps_.clear();
}

orbslam3_interfaces::msg::Map::SharedPtr
MapHandler::UpdateMapFromOmnet(std::string msg_id) {
  unique_lock<mutex> lock(new_map_mutex_);
  // Release the matching Map message for the worker loop.
  for (auto ros_map : new_ros_maps_) {
    if (ros_map->omnet_id == msg_id) {
      ros_map->mb_process_data = true;
      return ros_map;
    }
  }

  return static_cast<orbslam3_interfaces::msg::Map::SharedPtr>(NULL);
}

void MapHandler::UpdateFromOmnet(std::string msg_id, std::string data_type) {
  // Simulation stepping marks queued messages ready for worker processing.
  if (data_type == "Map") {
    unique_lock<mutex> lock(new_map_mutex_);
    for (auto ros_map : new_ros_maps_) {
      if (ros_map->omnet_id == msg_id) {
        ros_map->mb_process_data = true;
        return;
      }
    }

    return;

  } else if (data_type == "Atlas") {
    unique_lock<mutex> lock(new_global_map_queue_);
    orbslam3_interfaces::msg::Atlas::SharedPtr ros_atlas =
        static_cast<orbslam3_interfaces::msg::Atlas::SharedPtr>(NULL);
    for (auto queued_ros_atlas : new_ros_global_maps_) {
      std::cout << "UpdateFromOmnet: omnet_id=" << queued_ros_atlas->omnet_id
                << ", msgId=" << msg_id << ", new_ros_global_maps_.size()="
                << new_ros_global_maps_.size()
                << ", last_batch=" << queued_ros_atlas->mb_last_batch
                << std::endl;
      if (queued_ros_atlas->omnet_id == msg_id) {
        queued_ros_atlas->mb_process_data = true;
        ros_atlas = queued_ros_atlas;
        break;
      }
    }

    if (!ros_atlas) {
      return;
    }

    if (ros_atlas->mb_map_merge)
      last_global_action_type_ = 0;
    else if (ros_atlas->mb_loop_closer)
      last_global_action_type_ = 1;

    if (ros_atlas->mn_batch_number == 0) {

      if (ros_atlas->mb_map_merge) {
        ORB_SLAM3::Map *orb_slam_current_map;
        ORB_SLAM3::Map *orb_slam_merge_map;
        for (const auto &orb_slam_map : orb_slam_atlas_->GetAllMaps()) {
          if (orb_slam_map &&
              orb_slam_map->GetId() == ros_atlas->mv_merged_map_ids[1])
            orb_slam_current_map = orb_slam_map;
          else if (orb_slam_map &&
                   orb_slam_map->GetId() == ros_atlas->mv_merged_map_ids[0])
            orb_slam_merge_map = orb_slam_map;
        }
        orb_slam_atlas_->ChangeMap(orb_slam_current_map);
        orb_slam_current_map->SetCurrentMap();
        orb_slam_atlas_->SetMapBad(orb_slam_merge_map);
      }
    }

    // Queue KeyFrame deltas before the worker applies the Atlas batch.
    orbslam3_interfaces::msg::Map::SharedPtr ros_map =
        std::make_shared<orbslam3_interfaces::msg::Map>(
            ros_atlas->mp_current_map);
    for (orbslam3_interfaces::msg::KeyFrameUpdate &ros_kf_update_message :
         ros_map->msp_keyframes) {
      orbslam3_interfaces::msg::KeyFrameUpdate::SharedPtr ros_kf_update =
          std::make_shared<orbslam3_interfaces::msg::KeyFrameUpdate>(
              ros_kf_update_message);
      ros_kf_update->from_module_id = ros_atlas->from_module_id;
      dslam_kf_subscriber_->InsertNewKeyFrame(ros_kf_update);
    }

    return;
  }

  // Unsupported message types are ignored.
}

void MapHandler::UpdateLocalKFBundle(int kf_batch_size) {
  kf_map_batch_size_ = kf_batch_size;
}

void MapHandler::ResetQueue() {
  unique_lock<mutex> lock(new_map_mutex_);
  unique_lock<mutex> lock2(new_global_map_queue_);

  if (dslam_observer_->GetTaskModule() == 2) {
    orb_slam_atlas_->GetCurrentMap()->ClearUpdatedKFIds();
    orb_slam_atlas_->GetCurrentMap()->ClearUpdatedMPIds();
    orb_slam_atlas_->GetCurrentMap()->ClearErasedData();

    dslam_observer_->all_erased_mp_ids_.clear();
    dslam_observer_->all_erased_kf_ids_.clear();
  }

  orb_global_map_queue_.clear();
  orb_map_queue_.clear();

  {
    unique_lock<mutex> lock3(update_mutex_);
    updated_mp_ids_.clear();
    updated_local_kf_ids_.clear();
  }

  new_ros_maps_.clear();
  new_ros_map_ = std::shared_ptr<orbslam3_interfaces::msg::Map>(NULL);
  new_ros_global_maps_.clear();
  new_ros_global_map_ = std::shared_ptr<orbslam3_interfaces::msg::Atlas>(NULL);
}

void MapHandler::RequestFinish() {
  unique_lock<mutex> lock(finish_mutex_);
  is_finish_requested_ = true;
}

bool MapHandler::CheckFinish() {
  unique_lock<mutex> lock(finish_mutex_);
  return is_finish_requested_;
}

void MapHandler::SetFinish() {
  unique_lock<mutex> lock(finish_mutex_);
  is_finished_ = true;
}

bool MapHandler::IsFinished() {
  unique_lock<mutex> lock(finish_mutex_);
  return is_finished_;
}

void MapHandler::AttachORBSLAMSystem(ORB_SLAM3::System *orb_slam_system) {
  orb_slam_system_ = orb_slam_system;

  orb_slam_tracker_ = orb_slam_system_->GetTrackerPtr();
  orb_slam_local_mapping_ = orb_slam_system_->GetMapperPtr();
  orb_slam_loop_closing_ = orb_slam_system_->GetLoopClosingPtr();
  orb_slam_atlas_ = orb_slam_system_->GetAtlas();
  orb_slam_kf_db_ = orb_slam_system_->GetKeyFrameDatabase();
}

void MapHandler::AttachSLAMNode(std::shared_ptr<SlamWrapperNode> dslam_node) {
  dslam_node_ = dslam_node;
}

void MapHandler::AttachObserver(std::shared_ptr<Observer> dslam_observer) {
  dslam_observer_ = dslam_observer;
}

void MapHandler::AttachKFSubscriber(KeyFrameSubscriber *dslam_kf_subscriber) {
  dslam_kf_subscriber_ = dslam_kf_subscriber;
}
