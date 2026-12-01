#include "./System.hpp"

#include "../slam/slam-wrapper-node.hpp"
#include "./KeyFramePublisher.hpp"
#include "./KeyFrameSubscriber.hpp"
#include "./MapHandler.hpp"
#include "./Observer.hpp"
#include "./Tracker.hpp"

System::System(std::string stats_save_path, bool is_omnet_sim_enabled)
    : stats_save_path_(stats_save_path),
      is_omnet_sim_enabled_(is_omnet_sim_enabled) {
  // Create the distributor components before connecting them.
  dslam_map_handler_ = new MapHandler();
  dslam_kf_publisher_ = new KeyFramePublisher();
  dslam_kf_subscriber_ = new KeyFrameSubscriber();
  dslam_system_tracker_ = new Tracker();

  // The observer routes objects between the distributor components.
  std::shared_ptr<Observer> dslam_observer(new Observer(
      dslam_map_handler_, dslam_kf_publisher_, dslam_kf_subscriber_));
  dslam_observer_ = dslam_observer;
  if (is_omnet_sim_enabled_)
    dslam_observer_->EnableOmnetSimulation();
  else
    dslam_observer_->DisableOmnetSimulation();

  // Give each component access to the shared routing state.
  if (dslam_observer_) {
    dslam_map_handler_->AttachObserver(dslam_observer_);
    dslam_kf_publisher_->AttachObserver(dslam_observer_);
    dslam_kf_subscriber_->AttachObserver(dslam_observer_);
  }

  if (dslam_kf_subscriber_) {
    dslam_map_handler_->AttachKFSubscriber(dslam_kf_subscriber_);
  }
}

System::~System() {}

void System::UpdateGlobalStartTime(
    std::chrono::system_clock::time_point global_start_time) {
  unique_lock<mutex> lock(time_mutex_);
  global_sim_start_time_ = global_start_time;
  global_wall_start_time_ = std::chrono::steady_clock::now();
}

void System::LoopClosingStats2File() {
  ofstream stats_file;
  string system_id(std::getenv("SLAM_SYSTEM_ID"));
  std::string file_name = stats_save_path_ + "PR_Stats-" + system_id + ".txt";
  stats_file.open(file_name);
  stats_file << fixed << setprecision(6);

  stats_file << "#Start time[ms], Total[ms]" << endl;
  for (int i = 0; i < orb_slam_loop_closing_->vdPRTotal_ms.size(); ++i) {
    double timestamp = orb_slam_loop_closing_->vtStartTimePR_ms[i];
    stats_file << timestamp << "," << orb_slam_loop_closing_->vdPRTotal_ms[i]
               << endl;
  }

  stats_file.close();

  file_name = stats_save_path_ + "Merge_Stats-" + system_id + ".txt";
  stats_file.open(file_name);
  stats_file << fixed << setprecision(6);

  stats_file
      << "#Start time[ms], Merge Maps[ms], Welding BA[ms], Merge Opt.Ess.[ms], "
         "Total[ms], #KFs, #MPs"
      << endl;
  for (int i = 0; i < orb_slam_loop_closing_->vdMergeTotal_ms.size(); ++i) {
    double timestamp = orb_slam_loop_closing_->vtStartTimeMerge_ms[i];
    stats_file << timestamp << "," << orb_slam_loop_closing_->vdMergeMaps_ms[i]
               << "," << orb_slam_loop_closing_->vdWeldingBA_ms[i] << ","
               << orb_slam_loop_closing_->vdMergeOptEss_ms[i] << ","
               << orb_slam_loop_closing_->vdMergeTotal_ms[i] << ","
               << orb_slam_loop_closing_->vnMergeKFs[i] << ","
               << orb_slam_loop_closing_->vnMergeMPs[i] << endl;
  }

  stats_file.close();

  file_name = stats_save_path_ + "LoopClosure_Stats-" + system_id + ".txt";
  stats_file.open(file_name);
  stats_file << fixed << setprecision(6);

  stats_file << "#Start time[ms], Fusion[ms], Opt.Ess.[ms], Total[ms]" << endl;
  for (int i = 0; i < orb_slam_loop_closing_->vdLoopTotal_ms.size(); ++i) {
    double timestamp = orb_slam_loop_closing_->vtStartTimeLoop_ms[i];
    stats_file << timestamp << "," << orb_slam_loop_closing_->vdLoopFusion_ms[i]
               << "," << orb_slam_loop_closing_->vdLoopOptEss_ms[i] << ","
               << orb_slam_loop_closing_->vdLoopTotal_ms[i] << endl;
  }

  stats_file.close();

  file_name = stats_save_path_ + "GBA_Stats-" + system_id + ".txt";
  stats_file.open(file_name);
  stats_file << fixed << setprecision(6);

  stats_file << "#Start time[ms], GBA[ms], Update map[ms], Total[ms]" << endl;
  for (int i = 0; i < orb_slam_loop_closing_->vdFGBATotal_ms.size(); ++i) {
    double timestamp = orb_slam_loop_closing_->vtStartTimeFGBA_ms[i];
    stats_file << timestamp << "," << orb_slam_loop_closing_->vdGBA_ms[i] << ","
               << orb_slam_loop_closing_->vdUpdateMap_ms[i] << ","
               << orb_slam_loop_closing_->vdFGBATotal_ms[i] << endl;
  }

  stats_file.close();
}

std::chrono::system_clock::time_point System::GetGlobalStartTime() {
  return global_sim_start_time_;
}

void System::LocalMapStats2File() {
  ofstream stats_file;
  string system_id(std::getenv("SLAM_SYSTEM_ID"));
  std::string file_name =
      stats_save_path_ + "LocalMapTimeStats-" + system_id + ".txt";
  stats_file.open(file_name);
  stats_file << fixed << setprecision(6);

  stats_file
      << "#Start time[ms], Insert KF[MS], MP culling[ms], MP creation[ms], "
         "LBA[ms], KF culling[ms], Total[ms]"
      << endl;
  for (int i = 0; i < orb_slam_local_mapping_->vdLMTotal_ms.size(); ++i) {
    double timestamp = orb_slam_local_mapping_->vtStartTimeLM_ms[i];
    stats_file << timestamp << "," << orb_slam_local_mapping_->vdKFInsert_ms[i]
               << "," << orb_slam_local_mapping_->vdMPCulling_ms[i] << ","
               << orb_slam_local_mapping_->vdMPCreation_ms[i] << ","
               << orb_slam_local_mapping_->vdLBASync_ms[i] << ","
               << orb_slam_local_mapping_->vdKFCullingSync_ms[i] << ","
               << orb_slam_local_mapping_->vdLMTotal_ms[i] << endl;
  }

  stats_file.close();

  file_name = stats_save_path_ + "LBA_Stats-" + system_id + ".txt";
  stats_file.open(file_name);
  stats_file << fixed << setprecision(6);

  stats_file << "#Start time[ms], LBA time[ms], KF opt[#], KF fixed[#], MP[#], "
                "Edges[#]"
             << endl;
  for (int i = 0; i < orb_slam_local_mapping_->vdLBASync_ms.size(); ++i) {
    double timestamp = orb_slam_local_mapping_->vtStartTimeLBA_ms[i];
    stats_file << timestamp << "," << orb_slam_local_mapping_->vdLBASync_ms[i]
               << "," << orb_slam_local_mapping_->vnLBA_KFopt[i] << ","
               << orb_slam_local_mapping_->vnLBA_KFfixed[i] << ","
               << orb_slam_local_mapping_->vnLBA_MPs[i] << ","
               << orb_slam_local_mapping_->vnLBA_edges[i] << endl;
  }

  stats_file.close();
}

void System::TrackStats2File() {
  ofstream stats_file;
  string system_id(std::getenv("SLAM_SYSTEM_ID"));
  std::string file_name;
  if (dslam_observer_->GetTaskModule() == 1) {
    std::string lost_track_file_name = stats_save_path_ + "LostTrackStats.txt";
    stats_file.open(lost_track_file_name);
    stats_file << fixed << setprecision(6);

    stats_file << "Time[ms]" << endl;

    for (int i = 0; i < orb_slam_tracker_->vtLostTrackTime_ms.size(); ++i) {
      double timestamp = orb_slam_tracker_->vtLostTrackTime_ms[i];
      stats_file << timestamp << endl;
    }

    stats_file.close();
  }

  file_name = stats_save_path_ + "TrackingStats-" + system_id + ".txt";
  stats_file.open(file_name);
  stats_file << fixed << setprecision(6);
  stats_file << "Time from start [ms], ORB Extract[ms], Pose Pred[ms], LM "
                "Track[ms], New KF[ms], Total[ms]"
             << endl;

  const std::size_t sample_count =
      orb_slam_tracker_->vdTrackTotal_ms.size();
  if (orb_slam_tracker_->vtStartTimeTR_ms.size() < sample_count ||
      orb_slam_tracker_->vdORBExtract_ms.size() < sample_count ||
      orb_slam_tracker_->vdPosePred_ms.size() < sample_count ||
      orb_slam_tracker_->vdLMTrack_ms.size() < sample_count ||
      orb_slam_tracker_->vdNewKF_ms.size() < sample_count) {
    std::cerr << "[ERROR] Skipping tracking stats export because timing "
                 "vectors have different lengths: total="
              << sample_count
              << ", start=" << orb_slam_tracker_->vtStartTimeTR_ms.size()
              << ", ORB extract=" << orb_slam_tracker_->vdORBExtract_ms.size()
              << ", pose prediction=" << orb_slam_tracker_->vdPosePred_ms.size()
              << ", local-map track=" << orb_slam_tracker_->vdLMTrack_ms.size()
              << ", new keyframe=" << orb_slam_tracker_->vdNewKF_ms.size()
              << std::endl;
    stats_file.close();
    return;
  }

  for (std::size_t i = 0; i < sample_count; ++i) {
    double timestamp = orb_slam_tracker_->vtStartTimeTR_ms[i];
    stats_file << timestamp << "," << orb_slam_tracker_->vdORBExtract_ms[i]
               << "," << orb_slam_tracker_->vdPosePred_ms[i] << ","
               << orb_slam_tracker_->vdLMTrack_ms[i] << ","
               << orb_slam_tracker_->vdNewKF_ms[i] << ","
               << orb_slam_tracker_->vdTrackTotal_ms[i] << endl;
  }

  stats_file.close();
}

void System::SystemStats2File() {
  ofstream stats_file;
  string system_id(std::getenv("SLAM_SYSTEM_ID"));
  std::string file_name =
      stats_save_path_ + "SystemStats-" + system_id + ".txt";
  stats_file.open(file_name);
  stats_file << fixed << setprecision(6);

  stats_file << "Time from start [ms], #CPU Process[pct], CPU Total[pct], "
                "VMem Process[kb], VMem Current[kb], VMem Total[kb], RAM "
                "Process[kb], RAM Current[kb], RAM Total[kb]"
             << endl;

  for (int i = 0;
       i < dslam_system_tracker_->cpu_process_utilization_pct_.size(); ++i) {
    double timestamp = dslam_system_tracker_->start_timestamps_[i];
    stats_file << timestamp << ","
               << dslam_system_tracker_->cpu_process_utilization_pct_[i] << ","
               << dslam_system_tracker_->cpu_total_utilization_pct_[i] << ","
               << dslam_system_tracker_->virtual_ram_usage_process_kb_[i] << ","
               << dslam_system_tracker_->current_virtual_ram_kb_[i] << ","
               << dslam_system_tracker_->total_virtual_ram_kb_[i] << ","
               << dslam_system_tracker_->ram_usage_process_kb_[i] << ","
               << dslam_system_tracker_->current_ram_kb_[i] << ","
               << dslam_system_tracker_->total_ram_kb_[i] << endl;
  }

  stats_file.close();
}

void System::TimeStats2File() {
  // Record serialization and conversion timings for outgoing messages.
  ofstream stats_file;
  string system_id(std::getenv("SLAM_SYSTEM_ID"));
  std::string file_name =
      stats_save_path_ + "KeyFramePublishTime-" + system_id + ".txt";
  stats_file.open(file_name);
  stats_file << fixed << setprecision(6);

  stats_file
      << "Time from start [ms], KF Conversion[ms], KeyFrame PreSave[ms], "
         "MPs PreSave[ms], Total[ms]"
      << endl;

  for (int i = 0; i < dslam_kf_publisher_->to_ros_kf_processing_ms_.size();
       ++i) {
    double timestamp = dslam_kf_publisher_->start_timestamps_[i];
    stats_file << timestamp << ","
               << dslam_kf_publisher_->to_orb_kf_conversion_ms_[i] << ","
               << dslam_kf_publisher_->pre_save_kf_ms_[i] << ","
               << dslam_kf_publisher_->pre_save_mp_ms_[i] << ","
               << dslam_kf_publisher_->to_ros_kf_processing_ms_[i] << endl;
  }

  stats_file.close();

  file_name = stats_save_path_ + "MapPublishTime-" + system_id + ".txt";
  stats_file.open(file_name);
  stats_file << fixed << setprecision(6);

  stats_file
      << "Time from start [ms], Conversion(KF+MPs)[ms], Presave[ms], Total[ms]"
      << endl;

  for (int i = 0; i < dslam_map_handler_->to_ros_map_processing_ms_.size();
       ++i) {
    double timestamp = dslam_map_handler_->map_pub_stat_timestamps_[i];
    stats_file << timestamp << ","
               << dslam_map_handler_->to_ros_map_conversion_ms_[i] << ","
               << dslam_map_handler_->pre_save_map_ms_[i] << ","
               << dslam_map_handler_->to_ros_map_processing_ms_[i] << endl;
  }

  stats_file.close();

  file_name = stats_save_path_ + "AtlasPublishTime-" + system_id + ".txt";
  stats_file.open(file_name);
  stats_file << fixed << setprecision(6);

  stats_file
      << "Time from start [ms], Conversion(KF+MPs)[ms], Presave[ms], Total[ms]"
      << endl;

  for (int i = 0; i < dslam_map_handler_->to_ros_atlas_processing_ms_.size();
       ++i) {
    double timestamp = dslam_map_handler_->atlas_pub_start_timestamps_[i];
    stats_file << timestamp << ","
               << dslam_map_handler_->to_ros_atlas_conversion_ms_[i] << ","
               << dslam_map_handler_->pre_save_atlas_ms_[i] << ","
               << dslam_map_handler_->to_ros_atlas_processing_ms_[i] << endl;
  }

  stats_file.close();

  // Record conversion and injection timings for incoming KeyFrames.
  file_name = stats_save_path_ + "KeyFrameSubscribeTime-" + system_id + ".txt";
  stats_file.open(file_name);
  stats_file << fixed << setprecision(6);

  stats_file << "Time from start [ms], KF Conversion[ms], Prep data[ms], MPs "
                "Conversion[ms], KF PostLoad[ms], MPs PostLoad[ms], KF "
                "Injection[ms], MPs Injection[ms], Total[ms], #KFs, #MPs, "
                "#New MPs, #Update MPs"
             << endl;

  for (int i = 0; i < dslam_kf_subscriber_->to_orb_kf_processing_ms_.size();
       ++i) {
    double timestamp = dslam_kf_subscriber_->start_timestamps_[i];
    stats_file << timestamp << ","
               << dslam_kf_subscriber_->to_orb_kf_conversion_ms_[i] << ","
               << dslam_kf_subscriber_->prepare_data_kf_ms_[i] << ","
               << dslam_kf_subscriber_->to_orb_mp_conversion_ms_[i] << ","
               << dslam_kf_subscriber_->post_load_kf_ms_[i] << ","
               << dslam_kf_subscriber_->post_load_mp_ms_[i] << ","
               << dslam_kf_subscriber_->inject_kf_ms_[i] << ","
               << dslam_kf_subscriber_->inject_mp_ms_[i] << ","
               << dslam_kf_subscriber_->to_orb_kf_processing_ms_[i] << ","
               << dslam_kf_subscriber_->total_number_of_kfs_[i] << ","
               << dslam_kf_subscriber_->total_number_of_mps_[i] << ","
               << dslam_kf_subscriber_->number_of_new_mps_[i] << ","
               << dslam_kf_subscriber_->number_of_updated_mps_[i] << endl;
  }

  stats_file.close();

  // Record network latency for each message type.
  file_name = stats_save_path_ + "KeyFrameLatencyTime-" + system_id + ".txt";
  stats_file.open(file_name);
  stats_file << fixed << setprecision(6);

  stats_file << "Latency[ms]" << endl;

  for (int i = 0; i < dslam_node_->key_frame_latency_ms_.size(); ++i) {
    stats_file << dslam_node_->key_frame_latency_ms_[i] << endl;
  }

  stats_file.close();

  file_name = stats_save_path_ + "MapLatencyTime-" + system_id + ".txt";
  stats_file.open(file_name);
  stats_file << fixed << setprecision(6);

  stats_file << "Latency[ms]" << endl;

  for (int i = 0; i < dslam_node_->map_latency_ms_.size(); ++i) {
    stats_file << dslam_node_->map_latency_ms_[i] << endl;
  }

  stats_file.close();

  file_name = stats_save_path_ + "AtlasLatencyTime-" + system_id + ".txt";
  stats_file.open(file_name);
  stats_file << fixed << setprecision(6);

  stats_file << "Latency[ms]" << endl;

  for (int i = 0; i < dslam_node_->atlas_latency_ms_.size(); ++i) {
    stats_file << dslam_node_->atlas_latency_ms_[i] << endl;
  }

  stats_file.close();

  // Record serialized message sizes.
  file_name = stats_save_path_ + "KeyFrameMsgSize-" + system_id + ".txt";
  stats_file.open(file_name);
  stats_file << fixed << setprecision(6);

  stats_file << "Size[B]" << endl;

  for (int i = 0; i < dslam_node_->key_frame_message_sizes_bytes_.size(); ++i) {
    stats_file << dslam_node_->key_frame_message_sizes_bytes_[i] << endl;
  }

  stats_file.close();

  file_name = stats_save_path_ + "MapMsgSize-" + system_id + ".txt";
  stats_file.open(file_name);
  stats_file << fixed << setprecision(6);

  stats_file << "Size[B]" << endl;

  for (int i = 0; i < dslam_node_->map_message_sizes_bytes_.size(); ++i) {
    stats_file << dslam_node_->map_message_sizes_bytes_[i] << endl;
  }

  stats_file.close();

  file_name = stats_save_path_ + "AtlasMsgSize-" + system_id + ".txt";
  stats_file.open(file_name);
  stats_file << fixed << setprecision(6);

  stats_file << "Size[B]" << endl;

  for (int i = 0; i < dslam_node_->atlas_message_sizes_bytes_.size(); ++i) {
    stats_file << dslam_node_->atlas_message_sizes_bytes_[i] << endl;
  }

  stats_file.close();
}

template <typename T> double calcAverage(vector<T> v_times) {
  double accum = 0;
  size_t total = 0;
  for (double value : v_times) {
    accum += static_cast<double>(value);
    total++;
  }

  return total > 0 ? accum / static_cast<double>(total) : 0.0;
}

template <typename T> double calcDeviation(vector<T> v_times, double average) {
  double accum = 0;
  for (double value : v_times) {
    double diff = static_cast<double>(value) - average;
    accum += pow(diff, 2);
  }

  return v_times.empty()
             ? 0.0
             : std::sqrt(accum / static_cast<double>(v_times.size()));
}

void System::PrintTimeStats() {
  /************************************************/
  /*              PUBLISH                         */
  /************************************************/

  std::cout << std::endl << "TIME STATS in ms (mean$\\pm$std)" << std::endl;
  std::cout << "---------------------------" << std::endl;
  std::cout << "Publish" << std::setprecision(5) << std::endl << std::endl;
  double average, deviation;
  std::cout << "KeyFrame" << std::endl;
  average = calcAverage(dslam_kf_publisher_->to_orb_kf_conversion_ms_);
  deviation =
      calcDeviation(dslam_kf_publisher_->to_orb_kf_conversion_ms_, average);
  std::cout << "KF ORB_SLAM3->ROS2: " << average << "$\\pm$" << deviation
            << std::endl;

  average = calcAverage(dslam_kf_publisher_->pre_save_kf_ms_);
  deviation = calcDeviation(dslam_kf_publisher_->pre_save_kf_ms_, average);
  std::cout << "KF PreSave: " << average << "$\\pm$" << deviation << std::endl;

  average = calcAverage(dslam_kf_publisher_->pre_save_mp_ms_);
  deviation = calcDeviation(dslam_kf_publisher_->pre_save_mp_ms_, average);
  std::cout << "MPs PreSave: " << average << "$\\pm$" << deviation << std::endl;

  average = calcAverage(dslam_kf_publisher_->to_ros_kf_processing_ms_);
  deviation =
      calcDeviation(dslam_kf_publisher_->to_ros_kf_processing_ms_, average);
  std::cout << "Total KeyFrame: " << average << "$\\pm$" << deviation
            << std::endl;

  std::cout << std::endl;
  std::cout << "Local Map" << std::endl;
  average = calcAverage(dslam_map_handler_->to_ros_map_conversion_ms_);
  deviation =
      calcDeviation(dslam_map_handler_->to_ros_map_conversion_ms_, average);
  std::cout << "Map ORB_SLAM3->ROS2: " << average << "$\\pm$" << deviation
            << std::endl;

  average = calcAverage(dslam_map_handler_->pre_save_map_ms_);
  deviation = calcDeviation(dslam_map_handler_->pre_save_map_ms_, average);
  std::cout << "Map PreSave: " << average << "$\\pm$" << deviation << std::endl;

  average = calcAverage(dslam_map_handler_->to_ros_map_processing_ms_);
  deviation =
      calcDeviation(dslam_map_handler_->to_ros_map_processing_ms_, average);
  std::cout << "Total Map: " << average << "$\\pm$" << deviation << std::endl;

  std::cout << std::endl;
  std::cout << "Global Map" << std::endl;
  average = calcAverage(dslam_map_handler_->to_ros_atlas_conversion_ms_);
  deviation =
      calcDeviation(dslam_map_handler_->to_ros_atlas_conversion_ms_, average);
  std::cout << "Atlas ORB_SLAM3->ROS2: " << average << "$\\pm$" << deviation
            << std::endl;

  average = calcAverage(dslam_map_handler_->pre_save_atlas_ms_);
  deviation = calcDeviation(dslam_map_handler_->pre_save_atlas_ms_, average);
  std::cout << "Atlas PreSave: " << average << "$\\pm$" << deviation
            << std::endl;

  average = calcAverage(dslam_map_handler_->to_ros_atlas_processing_ms_);
  deviation =
      calcDeviation(dslam_map_handler_->to_ros_atlas_processing_ms_, average);
  std::cout << "Total Atlas: " << average << "$\\pm$" << deviation << std::endl;

  std::cout << std::endl << std::endl;
  std::cout << "---------------------------" << std::endl;
  std::cout << "KeyFrames published: "
            << dslam_kf_publisher_->to_ros_kf_processing_ms_.size()
            << std::endl;
  std::cout << "Local Maps published: "
            << dslam_map_handler_->to_ros_map_processing_ms_.size()
            << std::endl;
  std::cout << "Global Maps published: "
            << dslam_map_handler_->to_ros_atlas_processing_ms_.size()
            << std::endl;

  /************************************************/
  /*              SUBSCRIPTION                    */
  /************************************************/

  // Subscription time stats
  std::cout << std::endl << std::endl << std::endl;
  std::cout << "---------------------------" << std::endl;
  std::cout << "Subscription" << std::endl << std::endl;

  std::cout << "KeyFrame" << std::endl;
  average = calcAverage(dslam_kf_subscriber_->to_orb_kf_conversion_ms_);
  deviation =
      calcDeviation(dslam_kf_subscriber_->to_orb_kf_conversion_ms_, average);
  std::cout << "KF ROS2->ORB_SLAM3: " << average << "$\\pm$" << deviation
            << std::endl;

  average = calcAverage(dslam_kf_subscriber_->to_orb_mp_conversion_ms_);
  deviation =
      calcDeviation(dslam_kf_subscriber_->to_orb_mp_conversion_ms_, average);
  std::cout << "MPs ROS2->ORB_SLAM3: " << average << "$\\pm$" << deviation
            << std::endl;

  average = calcAverage(dslam_kf_subscriber_->post_load_kf_ms_);
  deviation = calcDeviation(dslam_kf_subscriber_->post_load_kf_ms_, average);
  std::cout << "KF PostLoad: " << average << "$\\pm$" << deviation << std::endl;

  average = calcAverage(dslam_kf_subscriber_->post_load_mp_ms_);
  deviation = calcDeviation(dslam_kf_subscriber_->post_load_mp_ms_, average);
  std::cout << "MPs PostLoad: " << average << "$\\pm$" << deviation
            << std::endl;

  average = calcAverage(dslam_kf_subscriber_->inject_kf_ms_);
  deviation = calcDeviation(dslam_kf_subscriber_->inject_kf_ms_, average);
  std::cout << "KF Injection: " << average << "$\\pm$" << deviation
            << std::endl;

  average = calcAverage(dslam_kf_subscriber_->inject_mp_ms_);
  deviation = calcDeviation(dslam_kf_subscriber_->inject_mp_ms_, average);
  std::cout << "MPs Injection: " << average << "$\\pm$" << deviation
            << std::endl;

  average = calcAverage(dslam_kf_subscriber_->to_orb_kf_processing_ms_);
  deviation =
      calcDeviation(dslam_kf_subscriber_->to_orb_kf_processing_ms_, average);
  std::cout << "Total KeyFrame: " << average << "$\\pm$" << deviation
            << std::endl;

  std::cout << std::endl;

  std::cout << "Local Map" << std::endl;
  average = calcAverage(dslam_map_handler_->post_load_map_mp_ms_);
  deviation = calcDeviation(dslam_map_handler_->post_load_map_mp_ms_, average);
  std::cout << "MPs PostLoad: " << average << "$\\pm$" << deviation
            << std::endl;

  average = calcAverage(dslam_map_handler_->post_load_map_kf_ms_);
  deviation = calcDeviation(dslam_map_handler_->post_load_map_kf_ms_, average);
  std::cout << "KFs PostLoad: " << average << "$\\pm$" << deviation
            << std::endl;

  average = calcAverage(dslam_map_handler_->to_orb_map_data_conversion_ms_);
  deviation = calcDeviation(dslam_map_handler_->to_orb_map_data_conversion_ms_,
                            average);
  std::cout << "KFs+MPs Conversion: " << average << "$\\pm$" << deviation
            << std::endl;

  average = calcAverage(dslam_map_handler_->inject_map_mp_ms_);
  deviation = calcDeviation(dslam_map_handler_->inject_map_mp_ms_, average);
  std::cout << "MPs Injection: " << average << "$\\pm$" << deviation
            << std::endl;

  average = calcAverage(dslam_map_handler_->inject_map_kf_ms_);
  deviation = calcDeviation(dslam_map_handler_->inject_map_kf_ms_, average);
  std::cout << "KFs Injection: " << average << "$\\pm$" << deviation
            << std::endl;

  average = calcAverage(dslam_map_handler_->update_only_map_ms_);
  deviation = calcDeviation(dslam_map_handler_->update_only_map_ms_, average);
  std::cout << "Map update (conversion, postload, injection): " << average
            << "$\\pm$" << deviation << std::endl;

  average = calcAverage(dslam_map_handler_->to_orb_process_map_ms_);
  deviation =
      calcDeviation(dslam_map_handler_->to_orb_process_map_ms_, average);
  std::cout << "Total Map: " << average << "$\\pm$" << deviation << std::endl;

  std::cout << std::endl;

  std::cout << "Global Map" << std::endl;

  average = calcAverage(dslam_map_handler_->post_load_atlas_mp_ms_);
  deviation =
      calcDeviation(dslam_map_handler_->post_load_atlas_mp_ms_, average);
  std::cout << "MPs PostLoad: " << average << "$\\pm$" << deviation
            << std::endl;

  average = calcAverage(dslam_map_handler_->post_load_atlas_kf_ms_);
  deviation =
      calcDeviation(dslam_map_handler_->post_load_atlas_kf_ms_, average);
  std::cout << "KFs PostLoad: " << average << "$\\pm$" << deviation
            << std::endl;

  average = calcAverage(dslam_map_handler_->to_orb_atlas_data_conversion_);
  deviation =
      calcDeviation(dslam_map_handler_->to_orb_atlas_data_conversion_, average);
  std::cout << "KFs+MPs Conversion: " << average << "$\\pm$" << deviation
            << std::endl;

  average = calcAverage(dslam_map_handler_->inject_atlas_mp_ms_);
  deviation = calcDeviation(dslam_map_handler_->inject_atlas_mp_ms_, average);
  std::cout << "MPs Injection: " << average << "$\\pm$" << deviation
            << std::endl;

  average = calcAverage(dslam_map_handler_->inject_atlas_kf_ms_);
  deviation = calcDeviation(dslam_map_handler_->inject_atlas_kf_ms_, average);
  std::cout << "KFs Injection: " << average << "$\\pm$" << deviation
            << std::endl;

  average = calcAverage(dslam_map_handler_->update_only_atlas_ms_);
  deviation = calcDeviation(dslam_map_handler_->update_only_atlas_ms_, average);
  std::cout << "Atlas update (conversion, postload, injection): " << average
            << "$\\pm$" << deviation << std::endl;

  average = calcAverage(dslam_map_handler_->to_orb_atlas_processing_ms_);
  deviation =
      calcDeviation(dslam_map_handler_->to_orb_atlas_processing_ms_, average);
  std::cout << "Total Atlas: " << average << "$\\pm$" << deviation << std::endl;

  std::cout << std::endl << std::endl;
  std::cout << "---------------------------" << std::endl;
  std::cout << "KeyFrames received: "
            << dslam_kf_subscriber_->to_orb_kf_processing_ms_.size()
            << std::endl;
  std::cout << "Local Maps received: "
            << dslam_map_handler_->to_orb_process_map_ms_.size() << std::endl;
  std::cout << "Global Maps received: "
            << dslam_map_handler_->to_orb_atlas_processing_ms_.size()
            << std::endl;

  std::cout << std::endl << std::endl << std::endl;

  /************************************************/
  /*                    SYSTEM                    */
  /************************************************/

  std::cout << std::endl
            << "SYSTEM UTILIZATION STATS (mean$\\pm$std)" << std::endl;
  std::cout << "---------------------------" << std::endl;
  std::cout << "CPU in percent" << std::setprecision(5) << std::endl;

  average = calcAverage(dslam_system_tracker_->cpu_process_utilization_pct_);
  deviation = calcDeviation(dslam_system_tracker_->cpu_process_utilization_pct_,
                            average);
  std::cout << "Current process: " << average << "$\\pm$" << deviation
            << std::endl;

  average = calcAverage(dslam_system_tracker_->cpu_total_utilization_pct_);
  deviation =
      calcDeviation(dslam_system_tracker_->cpu_total_utilization_pct_, average);
  std::cout << "Total: " << average << "$\\pm$" << deviation << std::endl;

  std::cout << std::endl;
  std::cout << "Virtual Memory in kb" << std::endl;

  average = calcAverage(dslam_system_tracker_->virtual_ram_usage_process_kb_);
  deviation = calcDeviation(
      dslam_system_tracker_->virtual_ram_usage_process_kb_, average);
  std::cout << "Current Process: " << average << "$\\pm$" << deviation
            << std::endl;

  average = calcAverage(dslam_system_tracker_->current_virtual_ram_kb_);
  deviation =
      calcDeviation(dslam_system_tracker_->current_virtual_ram_kb_, average);
  std::cout << "Current: " << average << "$\\pm$" << deviation << std::endl;

  average = calcAverage(dslam_system_tracker_->total_virtual_ram_kb_);
  deviation =
      calcDeviation(dslam_system_tracker_->total_virtual_ram_kb_, average);
  std::cout << "Total: " << average << "$\\pm$" << deviation << std::endl;

  std::cout << std::endl;
  std::cout << "Physical Memory in kb" << std::endl;

  average = calcAverage(dslam_system_tracker_->ram_usage_process_kb_);
  deviation =
      calcDeviation(dslam_system_tracker_->ram_usage_process_kb_, average);
  std::cout << "Current Process: " << average << "$\\pm$" << deviation
            << std::endl;

  average = calcAverage(dslam_system_tracker_->current_ram_kb_);
  deviation = calcDeviation(dslam_system_tracker_->current_ram_kb_, average);
  std::cout << "Current: " << average << "$\\pm$" << deviation << std::endl;

  average = calcAverage(dslam_system_tracker_->total_ram_kb_);
  deviation = calcDeviation(dslam_system_tracker_->total_ram_kb_, average);
  std::cout << "Total: " << average << "$\\pm$" << deviation << std::endl;

  /************************************************/
  /*              MESSAGE SIZES                   */
  /************************************************/

  std::cout << std::endl << "MESSAGE SIZES (mean$\\pm$std)" << std::endl;
  std::cout << "---------------------------" << std::endl;
  std::cout << "Length of serialized messages in MB" << std::setprecision(5)
            << std::endl;

  average = calcAverage(dslam_node_->key_frame_message_sizes_bytes_);
  deviation =
      calcDeviation(dslam_node_->key_frame_message_sizes_bytes_, average);
  std::cout << "KFs: " << average / 1e+6 << "$\\pm$" << deviation / 1e+6
            << std::endl;

  average = calcAverage(dslam_node_->map_message_sizes_bytes_);
  deviation =
      calcDeviation(dslam_node_->map_message_sizes_bytes_, average);
  std::cout << "Maps: " << average / 1e+6 << "$\\pm$" << deviation / 1e+6
            << std::endl;

  average = calcAverage(dslam_node_->atlas_message_sizes_bytes_);
  deviation =
      calcDeviation(dslam_node_->atlas_message_sizes_bytes_, average);
  std::cout << "Atlas: " << average / 1e+6 << "$\\pm$" << deviation / 1e+6
            << std::endl;

  /************************************************/
  /*                    NETWORK                   */
  /************************************************/

  std::cout << std::endl << "NETWORK STATS (mean$\\pm$std)" << std::endl;
  std::cout << "---------------------------" << std::endl;
  std::cout << "Latency in ms" << std::setprecision(5) << std::endl;

  average = calcAverage(dslam_node_->key_frame_latency_ms_);
  deviation = calcDeviation(dslam_node_->key_frame_latency_ms_, average);
  std::cout << "KFs: " << average << "$\\pm$" << deviation << std::endl;

  average = calcAverage(dslam_node_->map_latency_ms_);
  deviation = calcDeviation(dslam_node_->map_latency_ms_, average);
  std::cout << "Maps: " << average << "$\\pm$" << deviation << std::endl;

  average = calcAverage(dslam_node_->atlas_latency_ms_);
  deviation = calcDeviation(dslam_node_->atlas_latency_ms_, average);
  std::cout << "Atlas: " << average << "$\\pm$" << deviation << std::endl;
}

void System::ShutDown() {
  // Ask workers to stop before exporting the statistics they've collected.
  dslam_map_handler_->RequestFinish();
  dslam_kf_subscriber_->RequestFinish();
  dslam_kf_publisher_->RequestFinish();
  dslam_system_tracker_->RequestFinish();

  TrackStats2File();
  LoopClosingStats2File();
  LocalMapStats2File();
  TimeStats2File();
  SystemStats2File();

  PrintTimeStats();
}

void System::LaunchThreads() {
  // Run each distributor component independently.
  dslam_map_handler_thread_ = new thread(&MapHandler::Run, dslam_map_handler_);
  dslam_kf_publisher_thread_ =
      new thread(&KeyFramePublisher::Run, dslam_kf_publisher_);
  dslam_kf_subscriber_thread_ =
      new thread(&KeyFrameSubscriber::Run, dslam_kf_subscriber_);
  dslam_system_tracker_thread_ =
      new thread(&Tracker::Run, dslam_system_tracker_);
}
MapHandler *System::GetMapHandler() { return dslam_map_handler_; }

KeyFrameSubscriber *System::GetKeyFrameSubscriber() {
  return dslam_kf_subscriber_;
}

KeyFramePublisher *System::GetKeyFramePublisher() {
  return dslam_kf_publisher_;
}

void System::AttachORBSLAMSystem(ORB_SLAM3::System *orb_slam_system) {
  orb_slam_system_ = orb_slam_system;

  // Retain ORB-SLAM3 components whose statistics are exported at shutdown.
  orb_slam_tracker_ = orb_slam_system_->GetTrackerPtr();
  orb_slam_local_mapping_ = orb_slam_system_->GetMapperPtr();
  orb_slam_loop_closing_ = orb_slam_system_->GetLoopClosingPtr();

  // Share the ORB-SLAM3 system with the distributor components.
  dslam_observer_->AttachORBSLAMSystem(orb_slam_system);
  dslam_map_handler_->AttachORBSLAMSystem(orb_slam_system);
  dslam_kf_publisher_->AttachORBSLAMSystem(orb_slam_system);
  dslam_kf_subscriber_->AttachORBSLAMSystem(orb_slam_system);
}

void System::AttachSLAMNode(std::shared_ptr<SlamWrapperNode> dslam_node) {
  dslam_node_ = dslam_node;

  // Share the ROS node with components that publish, subscribe, or track data.
  dslam_observer_->AttachSLAMNode(dslam_node);
  dslam_map_handler_->AttachSLAMNode(dslam_node);
  dslam_kf_publisher_->AttachSLAMNode(dslam_node);
  dslam_kf_subscriber_->AttachSLAMNode(dslam_node);
  dslam_system_tracker_->AttachSLAMNode(dslam_node);
}

std::shared_ptr<Observer> System::GetObserver() { return dslam_observer_; }
