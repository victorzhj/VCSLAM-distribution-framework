#pragma once

#include "Observer.h"

#include "./KeyFramePublisher.hpp"
#include "./KeyFrameSubscriber.hpp"
#include "./MapHandler.hpp"

#include "Converter.h"
#include "Frame.h"
#include "GeometricCamera.h"
#include "KeyFrame.h"
#include "KeyFrameDatabase.h"
#include "Map.h"
#include "MapPoint.h"
#include "System.h"
#include "Tracking.h"

class SlamWrapperNode;
class KeyFramePublisher;
class KeyFrameSubscriber;
class MapHandler;
class System;

/**
 * @brief Tracks distributed SLAM objects and routes updates between modules.
 */
class Observer : public ORB_SLAM3::Distributor {
public:
  /**
   * @brief Creates an observer connected to the distributor components.
   * @param dslam_map_handler Handler for local-map and Atlas updates.
   * @param dslam_kf_publisher Publisher for outgoing KeyFrames.
   * @param dslam_kf_subscriber Subscriber for incoming KeyFrames.
   */
  Observer(MapHandler *dslam_map_handler, KeyFramePublisher *dslam_kf_publisher,
           KeyFrameSubscriber *dslam_kf_subscriber);

  /**
   * @brief Destroys the observer.
   */
  ~Observer();

  /**
   * @brief Routes an applied KeyFrame to its next module or worker.
   * @param orb_slam_kf KeyFrame to route.
   * @param from_module_id Module that supplied the KeyFrame.
   * @param is_new_kf Whether the KeyFrame is new to this worker.
   */
  void ForwardKeyFrameToTarget(ORB_SLAM3::KeyFrame *orb_slam_kf,
                               const unsigned int from_module_id,
                               const bool is_new_kf);

  /**
   * @brief Applies a converted Map to the current Map and releases the copy.
   * @param orb_slam_temp_map Converted Map to apply.
   * @param orb_slam_current_map Destination Map.
   * @param from_module_id Module that supplied the Map.
   */
  void InjectMap(ORB_SLAM3::Map *orb_slam_temp_map,
                 ORB_SLAM3::Map *orb_slam_current_map,
                 const int from_module_id);

  /**
   * @brief Adds a new MapPoint or updates its existing instance.
   * @param orb_slam_temp_mp Converted MapPoint.
   * @param orb_slam_existing_mp Existing MapPoint, if any.
   * @param is_new_mp Whether the converted MapPoint is new.
   */
  void InjectMapPoint(ORB_SLAM3::MapPoint *orb_slam_temp_mp,
                      ORB_SLAM3::MapPoint *orb_slam_existing_mp,
                      const bool is_new_mp);

  /**
   * @brief Applies a converted KeyFrame to its existing instance.
   * @param orb_slam_temp_kf Converted KeyFrame to apply.
   * @param orb_slam_existing_kf Existing KeyFrame to update.
   * @param from_module_id Module that supplied the KeyFrame.
   * @return The updated KeyFrame.
   */
  ORB_SLAM3::KeyFrame *InjectKeyFrame(ORB_SLAM3::KeyFrame *orb_slam_temp_kf,
                                      ORB_SLAM3::KeyFrame *orb_slam_existing_kf,
                                      const int from_module_id);

  /**
   * @brief Converts a MapPoint update using an existing MapPoint as a base.
   * @param ros_mp_update MapPoint update message.
   * @param orb_slam_existing_mp Existing MapPoint to copy and update.
   * @return The converted MapPoint.
   */
  ORB_SLAM3::MapPoint *ConvertMapPoint(
      const std::shared_ptr<orbslam3_interfaces::msg::MapPointUpdate>
          &ros_mp_update,
      ORB_SLAM3::MapPoint *orb_slam_existing_mp);

  /**
   * @brief Converts a full MapPoint message.
   * @param ros_mp Full MapPoint message.
   * @param orb_slam_existing_mp Existing MapPoint to update, if any.
   * @return The converted MapPoint.
   */
  ORB_SLAM3::MapPoint *ConvertMapPoint(
      const std::shared_ptr<orbslam3_interfaces::msg::MapPoint> &ros_mp,
      ORB_SLAM3::MapPoint *orb_slam_existing_mp);

  /**
   * @brief Converts a full KeyFrame message.
   * @param ros_kf Full KeyFrame message.
   * @param orb_slam_existing_kf Existing KeyFrame to update, if any.
   * @return The converted KeyFrame.
   */
  ORB_SLAM3::KeyFrame *ConvertKeyFrame(
      const std::shared_ptr<orbslam3_interfaces::msg::KeyFrame> &ros_kf,
      ORB_SLAM3::KeyFrame *orb_slam_existing_kf);

  /**
   * @brief Applies a KeyFrame update to an existing KeyFrame.
   * @param ros_kf_update KeyFrame update message.
   * @param orb_slam_existing_kf KeyFrame to update.
   */
  void ConvertKeyFrame(
      const std::shared_ptr<orbslam3_interfaces::msg::KeyFrameUpdate>
          &ros_kf_update,
      ORB_SLAM3::KeyFrame *orb_slam_existing_kf);

  /**
   * @brief Resolves a KeyFrame's references and recomputes its covisibility.
   * @param orb_slam_kf KeyFrame to load.
   * @param cameras Geometric cameras indexed by camera ID.
   */
  void
  LoadKeyFrame(ORB_SLAM3::KeyFrame *orb_slam_kf,
               std::map<unsigned int, ORB_SLAM3::GeometricCamera *> &cameras);

  /**
   * @brief Resolves a MapPoint's references and refreshes its derived data.
   * @param orb_slam_mp MapPoint to load.
   */
  void LoadMapPoint(ORB_SLAM3::MapPoint *orb_slam_mp);

  /**
   * @brief Adds a MapPoint to the observer's registries.
   * @param orb_slam_mp MapPoint to register.
   */
  void AddMapPoint(ORB_SLAM3::MapPoint *orb_slam_mp);

  /**
   * @brief Removes a MapPoint from the observer's registries.
   * @param orb_slam_mp MapPoint to remove.
   */
  void EraseMapPoint(ORB_SLAM3::MapPoint *orb_slam_mp);

  /**
   * @brief Removes a MapPoint by ID and records its erasure.
   * @param mp_id MapPoint ID.
   */
  void EraseMapPoint(std::string mp_id);

  /**
   * @brief Checks whether a MapPoint is registered.
   * @param orb_slam_mp MapPoint to find.
   * @return True if the MapPoint is registered.
   */
  bool CheckIfMapPointExists(ORB_SLAM3::MapPoint *orb_slam_mp);

  /**
   * @brief Checks whether a MapPoint ID is registered.
   * @param mp_id MapPoint ID.
   * @return True if the ID is registered.
   * @note Currently unused; callers use the overload that accepts a MapPoint.
   */
  bool CheckIfMapPointExists(std::string mp_id);

  /**
   * @brief Checks whether a MapPoint ID has been erased.
   * @param mp_id MapPoint ID.
   * @return True if the ID is in the erased-ID set.
   * @note Currently unused; no call sites were found.
   */
  bool HasMapPointBeenErased(std::string mp_id);

  /**
   * @brief Gets a registered MapPoint by ID.
   * @param mp_id MapPoint ID.
   * @return The MapPoint, or null if the ID is not registered.
   */
  ORB_SLAM3::MapPoint *GetMapPoint(std::string mp_id);

  /**
   * @brief Removes and marks bad every MapPoint belonging to a Map.
   * @param orb_slam_map Map whose MapPoints should be cleared.
   */
  void ClearMapPointsFromMap(ORB_SLAM3::Map *orb_slam_map);

  /**
   * @brief Gets the MapPoint registry keyed by ID.
   * @return Mutable reference to the MapPoint registry.
   */
  std::map<std::string, ORB_SLAM3::MapPoint *> &GetAllMapPoints();

  /**
   * @brief Gets the set of registered MapPoints.
   * @return Mutable reference to the MapPoint set.
   * @note Currently unused; callers access the ID-keyed registry instead.
   */
  std::set<ORB_SLAM3::MapPoint *> &GetAllMapPointsSet();

  /**
   * @brief Adds a KeyFrame to the observer's registries.
   * @param orb_slam_kf KeyFrame to register.
   */
  void AddKeyFrame(ORB_SLAM3::KeyFrame *orb_slam_kf);

  /**
   * @brief Removes a KeyFrame from the observer's registries.
   * @param orb_slam_kf KeyFrame to remove.
   */
  void EraseKeyFrame(ORB_SLAM3::KeyFrame *orb_slam_kf);

  /**
   * @brief Removes a KeyFrame by ID and records its erasure.
   * @param kf_id KeyFrame ID.
   */
  void EraseKeyFrame(unsigned long int kf_id);

  /**
   * @brief Gets a registered KeyFrame by ID.
   * @param kf_id KeyFrame ID.
   * @return The KeyFrame, or null if the ID is not registered.
   */
  ORB_SLAM3::KeyFrame *GetKeyFrame(unsigned long int kf_id);

  /**
   * @brief Checks whether a KeyFrame is registered.
   * @param orb_slam_kf KeyFrame to find.
   * @return True if the KeyFrame is registered.
   */
  bool CheckIfKeyFrameExists(ORB_SLAM3::KeyFrame *orb_slam_kf);

  /**
   * @brief Checks whether a KeyFrame ID is registered.
   * @param kf_id KeyFrame ID.
   * @return True if the ID is registered.
   * @note Currently unused; callers use the overload that accepts a KeyFrame.
   */
  bool CheckIfKeyFrameExists(unsigned long int kf_id);

  /**
   * @brief Checks whether a KeyFrame ID has been erased.
   * @param kf_id KeyFrame ID.
   * @return True if the ID is in the erased-ID set.
   * @note Currently unused; no call sites were found.
   */
  bool HasKeyFrameBeenErased(unsigned long int kf_id);

  /**
   * @brief Removes and marks bad every KeyFrame belonging to a Map.
   * @param orb_slam_map Map whose KeyFrames should be cleared.
   */
  void ClearKeyFramesFromMap(ORB_SLAM3::Map *orb_slam_map);

  /**
   * @brief Gets the KeyFrame registry keyed by ID.
   * @return Mutable reference to the KeyFrame registry.
   */
  std::map<unsigned long int, ORB_SLAM3::KeyFrame *> &GetAllKeyFrames();

  /**
   * @brief Gets the set of registered KeyFrames.
   * @return Mutable reference to the KeyFrame set.
   * @note Currently unused; callers access the ID-keyed registry instead.
   */
  std::set<ORB_SLAM3::KeyFrame *> &GetAllKeyFramesSet();

  /**
   * @brief Adds a Map to the observer's registry.
   * @param orb_slam_map Map to register.
   */
  void AddMap(ORB_SLAM3::Map *orb_slam_map);

  /**
   * @brief Removes a Map from the observer's registry.
   * @param orb_slam_map Map to remove.
   */
  void EraseMap(ORB_SLAM3::Map *orb_slam_map);

  /**
   * @brief Removes a Map by ID from the observer's registry.
   * @param map_id Map ID.
   */
  void EraseMap(unsigned long int map_id);

  /**
   * @brief Gets the Map registry keyed by ID.
   * @return Mutable reference to the Map registry.
   */
  std::map<unsigned long int, ORB_SLAM3::Map *> &GetAllMaps();

  /**
   * @brief Registers a worker module ID.
   * @param worker_module_id Worker module ID.
   */
  void AddNewWorker(unsigned int worker_module_id);

  /**
   * @brief Gets the time elapsed since the last reset, in milliseconds.
   * @return Elapsed milliseconds.
   * @note Currently unused; no call sites were found.
   */
  double TimeSinceReset();

  /**
   * @brief Gets the timestamp of the last reset.
   * @return Last reset time.
   * @note Currently unused; no call sites were found.
   */
  std::chrono::system_clock::time_point GetLastResetTime();

  /**
   * @brief Sets the last reset timestamp to the current system time.
   */
  void UpdateLastResetTime();

  /**
   * @brief Attaches the ORB-SLAM3 system.
   * @param orb_slam_system System that owns the SLAM components.
   */
  void AttachORBSLAMSystem(ORB_SLAM3::System *orb_slam_system);

  /**
   * @brief Attaches the ROS node, caches SLAM components, and registers Maps.
   * @param dslam_node Node used for publication and timestamps.
   */
  void AttachSLAMNode(std::shared_ptr<SlamWrapperNode> dslam_node);

  /**
   * @brief Attaches the publisher used for outgoing KeyFrames.
   * @param dslam_kf_publisher KeyFrame publisher.
   * @note Currently unused; it has no implementation or call sites.
   */
  void AttachKeyFramePublisher(KeyFramePublisher *dslam_kf_publisher);

  // Latest tracked KeyFrame and its ID.
  ORB_SLAM3::KeyFrame *orb_slam_last_kf_;
  unsigned long int last_kf_id_;

  // IDs of erased objects retained for outgoing map updates.
  std::set<unsigned long int> all_erased_kf_ids_;
  std::set<std::string> all_erased_mp_ids_;

  // Distributed map state and reference-KeyFrame tracking.
  bool is_map_up_to_date_;
  bool is_reference_kf_updated_;
  long int update_reference_kf_id_;

  /**
   * @brief Gets the largest MapPoint ID observed by this worker.
   * @return Maximum MapPoint ID.
   * @note Currently unused; no call sites were found.
   */
  unsigned long int GetMaxMPId();

  /**
   * @brief Updates the largest observed MapPoint ID when needed.
   * @param map_point_id MapPoint ID to compare with the current maximum.
   * @note Currently unused; no call sites were found.
   */
  void UpdateMaxMPId(unsigned long int map_point_id);

  /**
   * @brief Prints counts and KeyFrame relationships for all Maps.
   * @note Currently unused; no call sites were found.
   */
  void PrintMapData();

  /**
   * @brief Prints the sizes of the MapPoint and KeyFrame registries.
   * @note Currently unused; no call sites were found.
   */
  void PrintMapPointData();

  /**
   * @brief Enables Omnet++ simulation handling.
   */
  void EnableOmnetSimulation();

  /**
   * @brief Disables Omnet++ simulation handling.
   */
  void DisableOmnetSimulation();

  /**
   * @brief Checks whether Omnet++ simulation handling is enabled.
   * @return True if Omnet++ simulation handling is enabled.
   */
  bool GetOmnetSimulationStatus();

  /**
   * @brief Registers a newly created Map.
   * @param orb_slam_map Map to register.
   */
  void OnNewMap(ORB_SLAM3::Map *orb_slam_map) override;

  /**
   * @brief Registers a newly created KeyFrame.
   * @param orb_slam_kf KeyFrame to register.
   */
  void OnNewKeyFrame(ORB_SLAM3::KeyFrame *orb_slam_kf) override;

  /**
   * @brief Registers a new MapPoint if it is not already known.
   * @param orb_slam_mp MapPoint to register.
   */
  void OnNewMapPoint(ORB_SLAM3::MapPoint *orb_slam_mp) override;

  /**
   * @brief Publishes a reset request for the active Map.
   * @param map_id ID of the active Map.
   */
  void OnActiveMapReset(unsigned long int map_id) override;

  /**
   * @brief Publishes whether local mapping is busy.
   * @param is_local_mapping_busy Whether local mapping is busy.
   */
  void OnLocaLmappingIsBusy(const bool is_local_mapping_busy) override;

  /**
   * @brief Publishes a bundle-adjustment interrupt or interrupts locally.
   * @param is_ba_interrupted Whether bundle adjustment was interrupted.
   */
  void OnInterruptBA(const bool is_ba_interrupted) override;

  /**
   * @brief Publishes a local-mapping reset request.
   */
  void OnLMResetRequested() override;

  /**
   * @brief Publishes the local-mapping stopped state.
   * @param is_local_mapping_stopped Whether local mapping is stopped.
   */
  void OnLMStopRequest(const bool is_local_mapping_stopped) override;

  /**
   * @brief Routes a new KeyFrame to its target module.
   * @param orb_slam_kf New KeyFrame.
   */
  void OnKeyframeAdded(ORB_SLAM3::KeyFrame *orb_slam_kf) override;

  /**
   * @brief Routes a new KeyFrame with its changed MapPoint IDs.
   * @param orb_slam_kf New KeyFrame.
   * @param new_mp_ids IDs of MapPoints changed with the KeyFrame.
   */
  void OnKeyframeAdded(ORB_SLAM3::KeyFrame *orb_slam_kf,
                       std::set<std::string> new_mp_ids) override;

  /**
   * @brief Queues a local-map update for publication.
   * @param orb_slam_map Map containing the accumulated changes.
   * @param kf_batch_size Maximum KeyFrame count for each batch.
   */
  void OnLocalMapUpdated(ORB_SLAM3::Map *orb_slam_map,
                         int kf_batch_size) override;

  /**
   * @brief Queues an Atlas update for publication.
   * @param is_merged Whether the update contains a map merge.
   * @param is_loop_closure Whether the update contains loop closure.
   * @param merged_map_ids IDs of the maps involved in a merge.
   */
  void
  OnGlobalMapUpdated(bool is_merged, bool is_loop_closure,
                     std::vector<unsigned long int> merged_map_ids) override;

  /**
   * @brief Gets the number of KeyFrames queued for publication.
   * @note Required by ORB_SLAM3::Distributor, but no active callers were
   *     found. The ORB-SLAM3 call sites are commented out.
   */
  int KeyFramesInQueue() override;

  /**
   * @brief Gets the number of local Maps queued for publication.
   * @note Required by ORB_SLAM3::Distributor, but no active callers were
   *     found.
   */
  int MapsInQueue() override;

  /**
   * @brief Gets the current ROS node time in seconds.
   */
  double GetCurrentTime() override;

  /**
   * @brief Gets this worker's task-module ID.
   */
  int GetTaskModule() override;

  /**
   * @brief Gets the number of registered workers.
   */
  int GetWorkerNumber() override;

  /**
   * @brief Removes a worker module ID.
   * @param worker_module_id Worker module ID to remove.
   */
  void RemoveWorker(unsigned int worker_module_id) override;

protected:
  /**
   * @brief Checks whether a target worker is registered.
   * @param target_module_id Target worker module ID.
   * @return True if the worker is registered.
   */
  bool CheckIfWorkerExists(const unsigned int target_module_id);

  // Registered worker modules.
  std::set<unsigned int> worker_nodes_;
  std::mutex worker_mutex_;

  // Current task module and its mutex.
  std::mutex task_mutex_;
  int current_task_module_id_;

  // Omnet++ simulation state.
  std::mutex omnet_sim_mutex_;
  bool is_omnet_sim_enabled_;

  // Maps indexed by ORB-SLAM3 Map ID.
  std::map<unsigned long int, ORB_SLAM3::Map *> orb_slam_maps_;
  std::mutex map_mutex_;

  // MapPoints indexed by ID and as a pointer set.
  unsigned long int current_max_mp_id_;
  std::map<std::string, ORB_SLAM3::MapPoint *> orb_slam_mp_map_;
  std::set<ORB_SLAM3::MapPoint *> orb_slam_mp_set_;
  std::mutex mp_mutex_;

  // KeyFrames indexed by ID and as a pointer set.
  std::map<unsigned long int, ORB_SLAM3::KeyFrame *> orb_slam_kf_map_;
  std::set<ORB_SLAM3::KeyFrame *> orb_slam_kf_set_;
  std::mutex kf_mutex_;

  // Reset time and its mutex.
  double time_since_reset_;
  std::chrono::system_clock::time_point last_reset_time_;
  std::mutex time_mutex_;

private:
  // ROS and distributor components used by the observer callbacks.
  std::shared_ptr<SlamWrapperNode> dslam_node_;

  System *dslam_system_;
  KeyFramePublisher *dslam_kf_publisher_;
  KeyFrameSubscriber *dslam_kf_subscriber_;
  MapHandler *dslam_map_handler_;

  // ORB-SLAM3 system components used to route and apply updates.
  ORB_SLAM3::System *orb_slam_system_;
  ORB_SLAM3::Tracking *orb_slam_tracker_;
  ORB_SLAM3::LocalMapping *orb_slam_local_mapping_;
  ORB_SLAM3::LoopClosing *orb_slam_loop_closing_;
  ORB_SLAM3::Atlas *orb_slam_atlas_;
  ORB_SLAM3::KeyFrameDatabase *orb_slam_kf_db_;
};
