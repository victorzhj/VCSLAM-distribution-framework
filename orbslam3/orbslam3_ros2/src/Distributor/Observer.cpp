#include "./Observer.hpp"

#include "../slam/slam-wrapper-node.hpp"
#include <chrono>

Observer::Observer(MapHandler *dslam_map_handler,
                   KeyFramePublisher *dslam_kf_publisher,
                   KeyFrameSubscriber *dslam_kf_subscriber)
    : time_since_reset_(0.0), current_max_mp_id_(0), is_map_up_to_date_(true),
      is_reference_kf_updated_(true), update_reference_kf_id_(-1),
      orb_slam_last_kf_(nullptr), last_kf_id_(0) {
  // Map the system ID to its configured task module.
  char *system_id = std::getenv("SLAM_SYSTEM_ID");

  if (string(system_id) == "TR") {
    current_task_module_id_ = 1;
  } else if (string(system_id) == "LM") {
    current_task_module_id_ = 2;
  } else if (string(system_id) == "LC") {
    current_task_module_id_ = 3;
  } else {
    current_task_module_id_ = 0;
  }

  UpdateLastResetTime();
  // System enables Omnet++ integration after construction when requested.
  DisableOmnetSimulation();

  orb_slam_mp_map_ = std::map<std::string, ORB_SLAM3::MapPoint *>();
  orb_slam_mp_set_ = std::set<ORB_SLAM3::MapPoint *>();

  orb_slam_kf_map_ = std::map<unsigned long int, ORB_SLAM3::KeyFrame *>();
  orb_slam_kf_set_ = std::set<ORB_SLAM3::KeyFrame *>();

  orb_slam_maps_ = std::map<unsigned long int, ORB_SLAM3::Map *>();

  // Retain the distributor components used by observer callbacks.
  dslam_kf_publisher_ = dslam_kf_publisher;
  dslam_kf_subscriber_ = dslam_kf_subscriber;
  dslam_map_handler_ = dslam_map_handler;
}

Observer::~Observer() {}

void Observer::AddMapPoint(ORB_SLAM3::MapPoint *orb_slam_mp) {
  {
    unique_lock<std::mutex> lock(mp_mutex_);

    orb_slam_mp_map_[orb_slam_mp->mstrHexId] = orb_slam_mp;
    orb_slam_mp_set_.insert(orb_slam_mp);
  }
}

void Observer::EraseMapPoint(ORB_SLAM3::MapPoint *orb_slam_mp) {
  unique_lock<std::mutex> lock(mp_mutex_);
  if (orb_slam_mp) {
    orb_slam_mp_map_.erase(orb_slam_mp->mstrHexId);
    all_erased_mp_ids_.insert(orb_slam_mp->mstrHexId);
  }
  orb_slam_mp_set_.erase(orb_slam_mp);
}

void Observer::EraseMapPoint(std::string mp_id) {
  unique_lock<std::mutex> lock(mp_mutex_);
  ORB_SLAM3::MapPoint *orb_slam_erased_mp = orb_slam_mp_map_[mp_id];
  if (orb_slam_erased_mp) {
    orb_slam_mp_map_.erase(orb_slam_erased_mp->mstrHexId);
  } else {
    orb_slam_mp_map_.erase(mp_id);
  }

  orb_slam_mp_set_.erase(orb_slam_erased_mp);
  all_erased_mp_ids_.insert(mp_id);
}

bool Observer::CheckIfMapPointExists(ORB_SLAM3::MapPoint *orb_slam_mp) {
  unique_lock<std::mutex> lock(mp_mutex_);
  ORB_SLAM3::MapPoint *found_map_point =
      orb_slam_mp_map_[orb_slam_mp->mstrHexId];

  if (found_map_point)
    return true;
  else
    return false;
}

bool Observer::CheckIfMapPointExists(std::string mp_id) {
  unique_lock<std::mutex> lock(mp_mutex_);
  ORB_SLAM3::MapPoint *found_map_point = orb_slam_mp_map_[mp_id];

  if (found_map_point)
    return true;
  else
    return false;
}

bool Observer::HasMapPointBeenErased(std::string mp_id) {
  return all_erased_mp_ids_.count(mp_id);
}

ORB_SLAM3::MapPoint *Observer::GetMapPoint(std::string mp_id) {
  unique_lock<std::mutex> lock(mp_mutex_);
  ORB_SLAM3::MapPoint *orb_slam_mp = static_cast<ORB_SLAM3::MapPoint *>(NULL);
  if (orb_slam_mp_map_[mp_id])
    return orb_slam_mp_map_[mp_id];
  else
    return orb_slam_mp;
}

void Observer::ClearMapPointsFromMap(ORB_SLAM3::Map *orb_slam_map) {
  for (auto &orb_slam_mp : orb_slam_map->GetAllMapPoints()) {
    EraseMapPoint(orb_slam_mp);
    if (orb_slam_mp->GetMap())
      orb_slam_mp->GetMap()->EraseMapPoint(orb_slam_mp);
    else
      orb_slam_map->EraseMapPoint(orb_slam_mp);
    orb_slam_mp->SetBadFlag();
    orb_slam_mp = static_cast<ORB_SLAM3::MapPoint *>(NULL);
  }
}

std::set<ORB_SLAM3::MapPoint *> &Observer::GetAllMapPointsSet() {
  return orb_slam_mp_set_;
}

std::map<std::string, ORB_SLAM3::MapPoint *> &Observer::GetAllMapPoints() {
  return orb_slam_mp_map_;
}

unsigned long int Observer::GetMaxMPId() {
  unique_lock<std::mutex> lock(mp_mutex_);
  return current_max_mp_id_;
}

void Observer::UpdateMaxMPId(unsigned long int map_point_id) {
  unique_lock<std::mutex> lock(mp_mutex_);
  if (map_point_id > current_max_mp_id_)
    current_max_mp_id_ = map_point_id;
}

// Omnet++ simulation mode.
void Observer::EnableOmnetSimulation() {
  unique_lock<std::mutex> lock(omnet_sim_mutex_);
  is_omnet_sim_enabled_ = true;
}

void Observer::DisableOmnetSimulation() {
  unique_lock<std::mutex> lock(omnet_sim_mutex_);
  is_omnet_sim_enabled_ = false;
}

bool Observer::GetOmnetSimulationStatus() {
  unique_lock<std::mutex> lock(omnet_sim_mutex_);
  return is_omnet_sim_enabled_;
}

void Observer::AddMap(ORB_SLAM3::Map *orb_slam_map) {
  unique_lock<std::mutex> lock(map_mutex_);
  orb_slam_maps_[orb_slam_map->GetId()] = orb_slam_map;
}

void Observer::EraseMap(ORB_SLAM3::Map *orb_slam_map) {
  unique_lock<std::mutex> lock(map_mutex_);
  orb_slam_maps_.erase(orb_slam_map->GetId());
}

void Observer::EraseMap(unsigned long int map_id) {
  unique_lock<std::mutex> lock(map_mutex_);
  orb_slam_maps_.erase(map_id);
}

std::map<unsigned long int, ORB_SLAM3::Map *> &Observer::GetAllMaps() {
  return orb_slam_maps_;
}

void Observer::AddKeyFrame(ORB_SLAM3::KeyFrame *orb_slam_kf) {
  {
    unique_lock<std::mutex> lock(kf_mutex_);
    orb_slam_kf_map_[orb_slam_kf->mnId] = orb_slam_kf;
    orb_slam_kf_set_.insert(orb_slam_kf);
  }
}

void Observer::EraseKeyFrame(unsigned long int kf_id) {
  unique_lock<std::mutex> lock(kf_mutex_);
  ORB_SLAM3::KeyFrame *orb_slam_erased_kf = orb_slam_kf_map_[kf_id];
  orb_slam_kf_set_.erase(orb_slam_erased_kf);
  orb_slam_kf_map_.erase(kf_id);
  all_erased_kf_ids_.insert(kf_id);
}

void Observer::EraseKeyFrame(ORB_SLAM3::KeyFrame *orb_slam_kf) {
  unique_lock<std::mutex> lock(kf_mutex_);
  orb_slam_kf_set_.erase(orb_slam_kf);
  if (orb_slam_kf) {
    orb_slam_kf_map_.erase(orb_slam_kf->mnId);
    all_erased_kf_ids_.insert(orb_slam_kf->mnId);
  }
}

bool Observer::CheckIfKeyFrameExists(ORB_SLAM3::KeyFrame *orb_slam_kf) {
  unique_lock<std::mutex> lock(kf_mutex_);
  std::map<unsigned long int, ORB_SLAM3::KeyFrame *>::iterator it;
  it = orb_slam_kf_map_.find(orb_slam_kf->mnId);

  if (it != orb_slam_kf_map_.end() && it->second)
    return true;
  else
    return false;
}

bool Observer::CheckIfKeyFrameExists(unsigned long int kf_id) {
  unique_lock<std::mutex> lock(kf_mutex_);
  std::map<unsigned long int, ORB_SLAM3::KeyFrame *>::iterator it;
  it = orb_slam_kf_map_.find(kf_id);

  if (it != orb_slam_kf_map_.end() && it->second)
    return true;
  else
    return false;
}

bool Observer::HasKeyFrameBeenErased(unsigned long int kf_id) {
  return all_erased_kf_ids_.count(kf_id);
}

ORB_SLAM3::KeyFrame *Observer::GetKeyFrame(unsigned long int kf_id) {
  unique_lock<std::mutex> lock(kf_mutex_);
  ORB_SLAM3::KeyFrame *orb_slam_kf = static_cast<ORB_SLAM3::KeyFrame *>(NULL);
  if (orb_slam_kf_map_[kf_id])
    return orb_slam_kf_map_[kf_id];
  else
    return orb_slam_kf;
}

void Observer::ClearKeyFramesFromMap(ORB_SLAM3::Map *orb_slam_map) {
  for (auto &orb_slam_kf : orb_slam_map->GetAllKeyFrames()) {
    EraseKeyFrame(orb_slam_kf);
    if (orb_slam_kf->GetMap())
      orb_slam_kf->GetMap()->EraseKeyFrame(orb_slam_kf);
    else
      orb_slam_map->EraseKeyFrame(orb_slam_kf);
    orb_slam_kf->SetBadFlag();
    orb_slam_kf_db_->erase(orb_slam_kf);
    orb_slam_kf = static_cast<ORB_SLAM3::KeyFrame *>(NULL);
  }
}

std::map<unsigned long int, ORB_SLAM3::KeyFrame *> &
Observer::GetAllKeyFrames() {
  unique_lock<std::mutex> lock(kf_mutex_);
  return orb_slam_kf_map_;
}

std::set<ORB_SLAM3::KeyFrame *> &Observer::GetAllKeyFramesSet() {
  unique_lock<std::mutex> lock(kf_mutex_);
  return orb_slam_kf_set_;
}

void Observer::InjectMap(ORB_SLAM3::Map *orb_slam_temp_map,
                         ORB_SLAM3::Map *orb_slam_current_map,
                         const int from_module_id) {
  orb_slam_current_map->UpdateMap(*orb_slam_temp_map, from_module_id);
  delete orb_slam_temp_map;
}

ORB_SLAM3::KeyFrame *
Observer::InjectKeyFrame(ORB_SLAM3::KeyFrame *orb_slam_temp_kf,
                         ORB_SLAM3::KeyFrame *orb_slam_existing_kf,
                         const int from_module_id) {
  orb_slam_existing_kf->UpdateKeyFrame(*orb_slam_temp_kf, from_module_id);
  delete orb_slam_temp_kf;

  return orb_slam_existing_kf;
}

void Observer::InjectMapPoint(ORB_SLAM3::MapPoint *orb_slam_temp_mp,
                              ORB_SLAM3::MapPoint *orb_slam_existing_mp,
                              const bool is_new_mp) {

  if (is_new_mp) {
    orb_slam_atlas_->AddMapPoint(orb_slam_temp_mp);
  } else {
    orb_slam_existing_mp->UpdateMapPoint(*orb_slam_temp_mp);
    orb_slam_atlas_->AddMapPoint(orb_slam_existing_mp);
    delete orb_slam_temp_mp;
  }
}

void Observer::ForwardKeyFrameToTarget(ORB_SLAM3::KeyFrame *orb_slam_kf,
                                       const unsigned int from_module_id,
                                       const bool is_new_kf) {
  if (!orb_slam_kf)
    return;

  if (from_module_id == 2 || from_module_id == 3) {
    orb_slam_kf->ComputeBoW();
  }

  // Workers without a dedicated mapping role keep the KeyFrame in the Atlas.
  if (current_task_module_id_ == 0) {
    orb_slam_atlas_->AddKeyFrame(orb_slam_kf);
    if (from_module_id == 2 && orb_slam_kf->mnNextTarget == 3) {
      orb_slam_kf_db_->add(orb_slam_kf);
    }

  } else if (current_task_module_id_ == 1) {
    orb_slam_atlas_->AddKeyFrame(orb_slam_kf);
    // Tracking shares Maps; KeyFrames pass through to loop closing as needed.
    if (from_module_id == 2 && orb_slam_kf->mnNextTarget == 3) {
      orb_slam_kf_db_->add(orb_slam_kf);
    }
  } else if (current_task_module_id_ == 2) {

    if (from_module_id == 3) {
      AddKeyFrame(orb_slam_kf);
      orb_slam_atlas_->AddKeyFrame(orb_slam_kf);
    }

    if (orb_slam_kf->mnNextTarget == 2) {
      orb_slam_atlas_->AddKeyFrame(orb_slam_kf);
      orb_slam_local_mapping_->InsertKeyframeFromRos(orb_slam_kf);
    }
  } else if (current_task_module_id_ == 3) {
    AddKeyFrame(orb_slam_kf);
    if (orb_slam_kf->GetLastModule() >= 2)
      orb_slam_atlas_->AddKeyFrame(orb_slam_kf);

    if (orb_slam_kf->mnNextTarget == 3) {
      orb_slam_loop_closing_->InsertKeyFrame(orb_slam_kf);
    }
  }

  orb_slam_kf->mnNextTarget = 0;
}

ORB_SLAM3::MapPoint *Observer::ConvertMapPoint(
    const std::shared_ptr<orbslam3_interfaces::msg::MapPointUpdate>
        &ros_map_point_update,
    ORB_SLAM3::MapPoint *orb_slam_existing_mp) {

  ORB_SLAM3::MapPoint *orb_slam_temp_mp =
      static_cast<ORB_SLAM3::MapPoint *>(NULL);
  if (orb_slam_existing_mp) {
    orb_slam_temp_mp = new ORB_SLAM3::MapPoint(*orb_slam_existing_mp);
    Converter::MapPointConverter::RosMapPointUpdateToOrb(ros_map_point_update,
                                                         orb_slam_temp_mp);
  }

  // Associate the converted point with its destination Map when available.
  if (orb_slam_maps_[ros_map_point_update->mp_map_id])
    orb_slam_temp_mp->UpdateMap(
        orb_slam_maps_[ros_map_point_update->mp_map_id]);
  else
    orb_slam_temp_mp->UpdateMap(static_cast<ORB_SLAM3::Map *>(NULL));

  return orb_slam_temp_mp;
}

ORB_SLAM3::MapPoint *Observer::ConvertMapPoint(
    const std::shared_ptr<orbslam3_interfaces::msg::MapPoint> &ros_map_point,
    ORB_SLAM3::MapPoint *orb_slam_existing_mp) {

  ORB_SLAM3::MapPoint *orb_slam_temp_mp =
      static_cast<ORB_SLAM3::MapPoint *>(NULL);
  if (orb_slam_existing_mp) {
    orb_slam_temp_mp = Converter::MapPointConverter::RosMapPointToOrb(
        ros_map_point, orb_slam_existing_mp);
  } else {
    orb_slam_temp_mp = Converter::MapPointConverter::RosMapPointToOrb(
        ros_map_point, orb_slam_existing_mp);
  }

  // Associate the converted point with its destination Map when available.
  if (orb_slam_maps_[ros_map_point->mp_map_id])
    orb_slam_temp_mp->UpdateMap(orb_slam_maps_[ros_map_point->mp_map_id]);
  else
    orb_slam_temp_mp->UpdateMap(static_cast<ORB_SLAM3::Map *>(NULL));

  return orb_slam_temp_mp;
}

void Observer::LoadMapPoint(ORB_SLAM3::MapPoint *orb_slam_mp) {
  unique_lock<std::mutex> key_frame_lock(kf_mutex_);
  unique_lock<std::mutex> map_point_lock(mp_mutex_);
  bool is_key_frame_unprocessed = false;

  bool is_map_merge = false;
  if (dslam_map_handler_->last_global_action_type_ == 0)
    is_map_merge = true;

  const unsigned int task_module_id = GetTaskModule();
  // Restore cross-object links before refreshing derived MapPoint data.
  orb_slam_mp->PostLoad(orb_slam_kf_map_, orb_slam_mp_map_,
                        &is_key_frame_unprocessed, task_module_id,
                        is_map_merge);
  orb_slam_mp->ComputeDistinctiveDescriptors();
  orb_slam_mp->UpdateNormalAndDepth();
}

void Observer::LoadKeyFrame(
    ORB_SLAM3::KeyFrame *orb_slam_kf,
    std::map<unsigned int, ORB_SLAM3::GeometricCamera *> &cameras) {
  unique_lock<std::mutex> map_point_lock(mp_mutex_);
  unique_lock<std::mutex> key_frame_lock(kf_mutex_);
  bool is_key_frame_unprocessed = false;
  bool is_map_merge = false;
  if (dslam_map_handler_->last_global_action_type_ == 0)
    is_map_merge = true;
  const unsigned int task_module_id = GetTaskModule();
  // Restore observations and covisibility after the referenced objects load.
  orb_slam_kf->PostLoad(orb_slam_kf_map_, orb_slam_mp_map_, cameras,
                        &is_key_frame_unprocessed, task_module_id,
                        is_map_merge);
  orb_slam_kf->UpdateBestCovisibles();
}

ORB_SLAM3::KeyFrame *Observer::ConvertKeyFrame(
    const std::shared_ptr<orbslam3_interfaces::msg::KeyFrame> &ros_kf,
    ORB_SLAM3::KeyFrame *orb_slam_existing_kf) {
  ORB_SLAM3::KeyFrame *orb_slam_temp_kf =
      static_cast<ORB_SLAM3::KeyFrame *>(NULL);
  if (orb_slam_existing_kf) {
    orb_slam_temp_kf = orb_slam_existing_kf;
    Converter::KeyFrameConverter::UpdateORBKeyFrame(ros_kf, orb_slam_temp_kf);
    orb_slam_temp_kf->UpdateMap(orb_slam_maps_[ros_kf->mp_map_id]);
  } else {
    orb_slam_temp_kf = Converter::KeyFrameConverter::ROSKeyFrameToORBSLAM3(
        ros_kf, orb_slam_temp_kf);
    orb_slam_temp_kf->SetORBVocabulary(orb_slam_system_->GetORBVocabulary());
    orb_slam_temp_kf->SetKeyFrameDatabase(orb_slam_kf_db_);
    if (orb_slam_maps_[ros_kf->mp_map_id])
      orb_slam_temp_kf->UpdateMap(orb_slam_maps_[ros_kf->mp_map_id]);
    else
      orb_slam_temp_kf->UpdateMap(static_cast<ORB_SLAM3::Map *>(NULL));
  }

  return orb_slam_temp_kf;
}

void Observer::ConvertKeyFrame(
    const std::shared_ptr<orbslam3_interfaces::msg::KeyFrameUpdate>
        &ros_kf_update,
    ORB_SLAM3::KeyFrame *orb_slam_existing_kf) {
  if (orb_slam_existing_kf) {
    Converter::KeyFrameConverter::UpdateORBKeyFrame(ros_kf_update,
                                                    orb_slam_existing_kf);
    orb_slam_existing_kf->UpdateMap(orb_slam_maps_[ros_kf_update->mp_map_id]);
  }
}

double Observer::TimeSinceReset() {
  time_since_reset_ =
      std::chrono::duration_cast<std::chrono::duration<double, std::milli>>(
          std::chrono::system_clock::now() - last_reset_time_)
          .count();
  return time_since_reset_;
}

std::chrono::system_clock::time_point Observer::GetLastResetTime() {
  std::unique_lock<std::mutex> lock(time_mutex_);
  return last_reset_time_;
}

void Observer::UpdateLastResetTime() {
  std::unique_lock<std::mutex> lock(time_mutex_);
  last_reset_time_ = std::chrono::system_clock::now();
}

int Observer::GetTaskModule() {
  std::unique_lock<std::mutex> lock(task_mutex_);
  return current_task_module_id_;
}

void Observer::AttachORBSLAMSystem(ORB_SLAM3::System *orb_slam_system) {
  orb_slam_system_ = orb_slam_system;
}

void Observer::AttachSLAMNode(std::shared_ptr<SlamWrapperNode> dslam_node) {
  dslam_node_ = dslam_node;

  orb_slam_tracker_ = orb_slam_system_->GetTrackerPtr();
  orb_slam_local_mapping_ = orb_slam_system_->GetMapperPtr();
  orb_slam_loop_closing_ = orb_slam_system_->GetLoopClosingPtr();
  orb_slam_atlas_ = orb_slam_system_->GetAtlas();
  orb_slam_kf_db_ = orb_slam_system_->GetKeyFrameDatabase();

  for (const auto map : orb_slam_atlas_->GetAllMaps()) {
    AddMap(map);
  }
}

void Observer::AddNewWorker(unsigned int worker_module_id) {
  unique_lock<std::mutex> lock(worker_mutex_);
  worker_nodes_.insert(worker_module_id);

  if (worker_nodes_.size() >= 3) {
    // Signal that all expected worker modules have connected.
    setenv("CONNECTIONS_COMPLETED", "true", 1);
  }
}

void Observer::RemoveWorker(unsigned int worker_module_id) {
  unique_lock<std::mutex> lock(worker_mutex_);
  worker_nodes_.erase(worker_module_id);
}

int Observer::GetWorkerNumber() {
  unique_lock<std::mutex> lock(worker_mutex_);
  return worker_nodes_.size();
}

bool Observer::CheckIfWorkerExists(const unsigned int target_module_id) {
  unique_lock<std::mutex> lock(worker_mutex_);
  return worker_nodes_.count(target_module_id);
}

// Expose queue counts and the node clock through the ORB-SLAM3 interface.
int Observer::KeyFramesInQueue() {
  return dslam_kf_publisher_->KeyFramesInQueue();
}

int Observer::MapsInQueue() { return dslam_map_handler_->LocalMapsInQueue(); }

double Observer::GetCurrentTime() {
  return (double)(dslam_node_->now().seconds());
}

void Observer::OnNewMap(ORB_SLAM3::Map *orb_slam_map) { AddMap(orb_slam_map); }

void Observer::OnNewKeyFrame(ORB_SLAM3::KeyFrame *orb_slam_kf) {
  AddKeyFrame(orb_slam_kf);
}

void Observer::OnNewMapPoint(ORB_SLAM3::MapPoint *orb_slam_mp) {
  if (!CheckIfMapPointExists(orb_slam_mp)) {
    AddMapPoint(orb_slam_mp);
  }
}

void Observer::OnActiveMapReset(unsigned long int map_id) {
  if (GetWorkerNumber() > 1 && dslam_node_)
    dslam_node_->publishResetActiveMap(map_id);
}

void Observer::OnLMResetRequested() {
  if (GetWorkerNumber() > 1 && dslam_node_)
    dslam_node_->publishLMResetRequested();
}

void Observer::OnLMStopRequest(const bool is_local_mapping_stopped) {
  if (GetWorkerNumber() > 1 && dslam_node_)
    dslam_node_->publishStopLM(is_local_mapping_stopped);
}

void Observer::OnLocaLmappingIsBusy(const bool is_local_mapping_busy) {
  if (GetWorkerNumber() > 1 && dslam_node_)
    dslam_node_->publishLMIsBusy(is_local_mapping_busy);
}

void Observer::OnInterruptBA(const bool is_ba_interrupted) {
  if (GetWorkerNumber() > 1 && dslam_node_)
    dslam_node_->publishInterruptBA(is_ba_interrupted);
  else
    orb_slam_local_mapping_->InterruptBA();
}

void Observer::OnKeyframeAdded(ORB_SLAM3::KeyFrame *orb_slam_kf,
                               std::set<std::string> new_mp_ids) {
  const unsigned int target_module_id = orb_slam_kf->mnNextTarget;
  AddKeyFrame(orb_slam_kf);
  if (GetWorkerNumber() > 1 && dslam_node_) {
    if (CheckIfWorkerExists(target_module_id)) {
      if (target_module_id == 2) {
        dslam_kf_publisher_->InsertNewKeyFrame(orb_slam_kf);
      } else {
        if (orb_slam_local_mapping_->isStopped() ||
            orb_slam_local_mapping_->stopRequested()) {
          // Discard staged MapPoints when local mapping cannot accept work.
          for (std::set<std::string>::iterator map_point_id_it =
                   new_mp_ids.begin();
               map_point_id_it != new_mp_ids.end(); ++map_point_id_it) {
            std::string map_point_id = *map_point_id_it;
            ORB_SLAM3::MapPoint *orb_slam_mp_to_erase =
                GetMapPoint(map_point_id);
            if (orb_slam_mp_to_erase) {
              EraseMapPoint(orb_slam_mp_to_erase);
              orb_slam_mp_to_erase->SetBadFlag();
              if (orb_slam_mp_to_erase->GetMap())
                orb_slam_mp_to_erase->GetMap()->EraseMapPoint(
                    orb_slam_mp_to_erase);
            }
          }

        } else {
          // Bundle changed MapPoints and the KeyFrame into the next local Map.
          for (std::set<std::string>::iterator map_point_id_it =
                   new_mp_ids.begin();
               map_point_id_it != new_mp_ids.end(); ++map_point_id_it) {
            dslam_map_handler_->InsertNewUpdatedLocalMP(*map_point_id_it);
          }

          dslam_map_handler_->InsertNewUpdatedLocalKF(orb_slam_kf);
        }
      }
    } else {
      // Target a local processing module when no remote worker is registered.
      if (target_module_id == 2) {
        orb_slam_local_mapping_->InsertKeyFrame(orb_slam_kf);
      } else if (target_module_id == 3) {
        orb_slam_loop_closing_->AllowExcution(false);
        orb_slam_loop_closing_->InsertKeyFrame(orb_slam_kf);
      }
    }
  } else {
    // Target a local processing module when no remote worker is registered.
    orb_slam_loop_closing_->AllowExcution(true);

    if (target_module_id == 2)
      orb_slam_local_mapping_->InsertKeyFrame(orb_slam_kf);
    else if (target_module_id == 3)
      orb_slam_loop_closing_->InsertKeyFrame(orb_slam_kf);
  }
}

void Observer::OnKeyframeAdded(ORB_SLAM3::KeyFrame *orb_slam_kf) {
  const unsigned int target_module_id = orb_slam_kf->mnNextTarget;
  AddKeyFrame(orb_slam_kf);
  if (GetWorkerNumber() > 1 && dslam_node_) {
    if (CheckIfWorkerExists(target_module_id)) {
      // Module-2 KeyFrames are sent directly; other targets use map updates.
      if (!orb_slam_local_mapping_->isStopped() ||
          !orb_slam_local_mapping_->stopRequested()) {
        if (target_module_id == 2)
          dslam_kf_publisher_->InsertNewKeyFrame(orb_slam_kf);
        else
          dslam_map_handler_->InsertNewUpdatedLocalKF(orb_slam_kf);
      } else {
        if (target_module_id == 2) {
          // Discard the KeyFrame when local mapping is stopped and it targets
          // module 2.
          orb_slam_kf->SetErase();
          EraseKeyFrame(orb_slam_kf);
          orb_slam_kf->SetBadFlag();
          orb_slam_kf_db_->erase(orb_slam_kf);
          if (orb_slam_kf->GetMap())
            orb_slam_kf->GetMap()->EraseKeyFrame(orb_slam_kf);
        }
      }
    } else {
      // Deliver directly when the target worker is not connected.
      if (target_module_id == 2) {
        orb_slam_local_mapping_->InsertKeyFrame(orb_slam_kf);
      } else if (target_module_id == 3) {
        orb_slam_loop_closing_->AllowExcution(false);
        orb_slam_loop_closing_->InsertKeyFrame(orb_slam_kf);
      }
    }
  } else {
    orb_slam_loop_closing_->AllowExcution(true);

    if (target_module_id == 2)
      orb_slam_local_mapping_->InsertKeyFrame(orb_slam_kf);
    else if (target_module_id == 3)
      orb_slam_loop_closing_->InsertKeyFrame(orb_slam_kf);
  }
}

void Observer::OnLocalMapUpdated(ORB_SLAM3::Map *orb_slam_map,
                                 int kf_batch_size) {
  if (GetWorkerNumber() > 1 && dslam_node_) {
    dslam_map_handler_->UpdateLocalKFBundle(kf_batch_size);
    dslam_map_handler_->InsertNewPubLocalMap(orb_slam_map);
  }
}

void Observer::OnGlobalMapUpdated(
    bool is_merged, bool is_loop_closure,
    std::vector<unsigned long int> merged_map_ids) {
  if (GetWorkerNumber() > 1 && dslam_node_) {
    std::tuple<bool, bool, std::vector<unsigned long int>> atlas_update =
        std::tuple<bool, bool, std::vector<unsigned long int>>(
            is_merged, is_loop_closure, merged_map_ids);
    dslam_map_handler_->InsertNewPubGlobalMap(atlas_update);
  }
}

void Observer::PrintMapPointData() {
  std::cout << "orb_slam_mp_map_.size()=" << orb_slam_mp_map_.size()
            << ", orb_slam_mp_set_.size()=" << orb_slam_mp_set_.size()
            << ", KF map=" << orb_slam_kf_map_.size()
            << ", KF set=" << orb_slam_kf_set_.size() << std::endl;
}

void Observer::PrintMapData() {
  auto orb_slam_maps = orb_slam_atlas_->GetAllMaps();
  for (auto orb_slam_map : orb_slam_maps) {
    if (!orb_slam_map)
      continue;

    // Sort by ID to keep diagnostic output stable.
    auto orb_slam_key_frames = orb_slam_map->GetAllKeyFrames();
    sort(orb_slam_key_frames.begin(), orb_slam_key_frames.end(),
         ORB_SLAM3::KeyFrame::lId);
    std::cout << orb_slam_map->GetId()
              << " map. Number of KFs=" << orb_slam_map->KeyFramesInMap()
              << ", number of map points=" << orb_slam_map->MapPointsInMap()
              << std::endl;
    for (auto orb_slam_kf : orb_slam_key_frames) {
      if (orb_slam_kf) {
        std::cout << orb_slam_kf->mnId << ". isBad=" << orb_slam_kf->isBad()
                  << ", last module=" << orb_slam_kf->GetLastModule()
                  << ", has parent=" << (orb_slam_kf->GetParent() != nullptr);
        if (orb_slam_kf->GetParent())
          std::cout << ", ID=" << orb_slam_kf->GetParent()->mnId;
        std::cout << ", has next KF=" << (orb_slam_kf->mNextKF != nullptr);
        if (orb_slam_kf->mNextKF)
          std::cout << ", ID=" << orb_slam_kf->mNextKF->mnId;
        std::cout << ", has prev KF=" << (orb_slam_kf->mPrevKF != nullptr);
        if (orb_slam_kf->mPrevKF)
          std::cout << ", ID=" << orb_slam_kf->mPrevKF->mnId;

        std::cout << ", amount of children=" << orb_slam_kf->GetChilds().size();
        std::cout << std::endl;
      }
    }
  }
}
