#pragma once

#include "Converter.hpp"

namespace Converter {

class MapConverter {
  using map_point = orbslam3_interfaces::msg::MapPoint;

  using orb_map_point = ORB_SLAM3::MapPoint;
  using orb_map = ORB_SLAM3::Map;
  using orb_keyframe = ORB_SLAM3::KeyFrame;

public:
  static orbslam3_interfaces::msg::Map::SharedPtr OrbMapToRosMap(orb_map *opM) {
    std::mutex mMutexNewMP;
    std::lock_guard<std::mutex> lock(mMutexNewMP);

    orbslam3_interfaces::msg::Map::SharedPtr mpRosMap =
        std::make_shared<orbslam3_interfaces::msg::Map>();
    mpRosMap->system_id = std::getenv("SLAM_SYSTEM_ID");
    mpRosMap->mv_backup_keyframe_origins_id =
        opM->mvBackupKeyFrameOriginsId; // vector<unsigned long int>
                                        // mvBackupKeyFrameOriginsId;
    if (opM->mpFirstRegionKF != nullptr)
      mpRosMap->mp_first_region_kf_id = opM->mpFirstRegionKF->mnId;
    mpRosMap->mb_fail = opM->mbFail; // bool mbFail;

    // Size of the thumbnail (always in power of 2)
    mpRosMap->thumb_width =
        opM->THUMB_WIDTH; // static const int THUMB_WIDTH = 512;
    mpRosMap->thumb_height =
        opM->THUMB_HEIGHT; // static const int THUMB_HEIGHT = 512;

    mpRosMap->n_next_id = opM->nNextId; // static long unsigned int nNextId;

    // DEBUG: show KFs which are used in LBA
    // mpRosMap->ms_opt_kfs = opM->GetOptKFs();                       //
    // std::set<long unsigned int> msOptKFs; mpRosMap->ms_fixed_kfs =
    // opM->GetFixedKFs();                     // std::set<long unsigned int>
    // msFixedKFs;

    // protected:

    mpRosMap->mn_id = opM->GetId(); // long unsigned int mnId;

    std::set<std::string> mspUpdatedMapPointIds = opM->GetUpdatedMPIds();
    std::vector<std::string> mvpUpdatedMPIds(mspUpdatedMapPointIds.size());

    std::set<unsigned long int> mspUpdatedKFIds = opM->GetUpdatedKFIds();

    std::set<unsigned long int> mspErasedKFIds = opM->GetErasedKFIds();
    std::vector<unsigned long int> mvpErasedKFIds(mspErasedKFIds.size());
    for (std::set<unsigned long int>::iterator it = mspErasedKFIds.begin();
         it != mspErasedKFIds.end(); ++it) {
      mvpErasedKFIds[std::distance(mspErasedKFIds.begin(), it)] = *it;
    }

    std::set<std::string> mspErasedMPIds = opM->GetErasedMPIds();
    std::vector<std::string> mvpErasedMPIds(mspErasedMPIds.size());
    for (std::set<std::string>::iterator it = mspErasedMPIds.begin();
         it != mspErasedMPIds.end(); ++it) {
      mvpErasedMPIds[std::distance(mspErasedMPIds.begin(), it)] = *it;
    }

    std::vector<orbslam3_interfaces::msg::KeyFrameUpdate> mvRosKFUpdates;
    mvRosKFUpdates.reserve(opM->GetAllKeyFrames().size());
    if (opM->GetAllKeyFrames().size() > 0) {
      const std::vector<ORB_SLAM3::KeyFrame *> &mvpAllKeyFrames =
          opM->GetAllKeyFrames();
      for (ORB_SLAM3::KeyFrame *kf : mvpAllKeyFrames) {
        if (kf && !kf->isBad()) {

          if (!mspUpdatedKFIds.empty()) {
            if (mspUpdatedKFIds.find(kf->mnId) != mspUpdatedKFIds.end()) {
              kf->PreSave();
              mvRosKFUpdates.push_back(
                  Converter::KeyFrameConverter::
                      ORBSLAM3KeyFrameToROSKeyFrameUpdate(
                          kf, mspUpdatedMapPointIds, mspErasedMPIds, false));
            }

          } else {
            kf->PreSave();
            mvRosKFUpdates.push_back(
                Converter::KeyFrameConverter::
                    ORBSLAM3KeyFrameToROSKeyFrameUpdate(
                        kf, mspUpdatedMapPointIds, mspErasedMPIds, false));
          }
        }
        kf->mnNextTarget = 0;
      }
    }
    mpRosMap->msp_keyframes = mvRosKFUpdates;

    mpRosMap->mvp_backup_keyframes_ids =
        opM->GetBackupKeyFrames(); // std::vector<KeyFrame*> mvpBackupKeyFrames;

    mpRosMap->mvp_erased_keyframe_ids = mvpErasedKFIds;

    mpRosMap->mvp_erased_mappoint_ids = mvpErasedMPIds;

    // KeyFrame mp_kf_initial                    // KeyFrame* mpKFinitial;
    // KeyFrame mp_kf_lower_id                   // KeyFrame* mpKFlowerID;
    mpRosMap->mn_backup_kf_initial_id =
        opM->GetInitKFid(); // unsigned long int mnBackupKFinitialID;
    mpRosMap->mn_backup_kf_lower_id =
        opM->GetBackupKFLowerID(); // unsigned long int mnBackupKFlowerID;

    mpRosMap->mvp_reference_map_points_id =
        opM->GetBackupReferenceMapPointsId(); // std::vector<MapPoint*>
                                              // mvpReferenceMapPoints;

    mpRosMap->mb_imu_initialized =
        opM->GetImuInitialized(); // bool mbImuInitialized;

    mpRosMap->mn_map_change = opM->GetMapChange(); // int mnMapChange;
    mpRosMap->mn_map_change_notified =
        opM->GetMapChangeNotified(); // int mnMapChangeNotified;

    mpRosMap->mn_init_kf_id =
        opM->GetInitKFid();                     // long unsigned int mnInitKFid;
    mpRosMap->mn_max_kf_id = opM->GetMaxKFid(); // long unsigned int mnMaxKFid;
    // long unsigned int mnLastLoopKFid;

    // Index related to a big change in the map (loop closure, global BA)
    mpRosMap->mn_big_change_idx =
        opM->GetLastBigChangeIdx(); // int mnBigChangeIdx;

    // std::cout << "before bools" << std::endl;
    mpRosMap->m_is_in_use = opM->IsInUse();          // bool mIsInUse;
    mpRosMap->m_has_thumbnail = opM->HasThumbnail(); // bool mHasTumbnail;
    mpRosMap->m_bad = opM->GetIsBad();               // bool mbBad = false;

    mpRosMap->mb_is_inertial = opM->IsInertial();  // bool mbIsInertial;
    mpRosMap->mb_imu_ba1 = opM->GetIniertialBA1(); // bool mbIMU_BA1;
    mpRosMap->mb_imu_ba2 = opM->GetIniertialBA2(); // bool mbIMU_BA2;

    return mpRosMap;
  }

  static orbslam3_interfaces::msg::Map::SharedPtr OrbMapToRosMap(
      orb_map *opM, std::set<unsigned long int> &msUpdatedKFs,
      std::set<std::string> &msUpdatedMPs,
      std::set<unsigned long int> &msErasedKFs,
      std::set<std::string> &msErasedMPs,
      std::map<unsigned long int, ORB_SLAM3::KeyFrame *> &mOrbKeyFrames,
      std::map<std::string, ORB_SLAM3::MapPoint *> &mOrbMapPoints,
      const bool mbProcessMapPoints = false) {
    std::mutex mMutexNewMP;
    std::lock_guard<std::mutex> lock(mMutexNewMP);

    orbslam3_interfaces::msg::Map::SharedPtr mpRosMap =
        std::make_shared<orbslam3_interfaces::msg::Map>();
    mpRosMap->system_id = std::getenv("SLAM_SYSTEM_ID");
    mpRosMap->mv_backup_keyframe_origins_id =
        opM->mvBackupKeyFrameOriginsId; // vector<unsigned long int>
                                        // mvBackupKeyFrameOriginsId;
    if (opM->mpFirstRegionKF != nullptr)
      mpRosMap->mp_first_region_kf_id =
          opM->mpFirstRegionKF->mnId; // KeyFrame* mpFirstRegionKF;
                                      // std::mutex mMutexMapUpdate;
    mpRosMap->mb_fail = opM->mbFail;  // bool mbFail;

    // Size of the thumbnail (always in power of 2)
    mpRosMap->thumb_width =
        opM->THUMB_WIDTH; // static const int THUMB_WIDTH = 512;
    mpRosMap->thumb_height =
        opM->THUMB_HEIGHT; // static const int THUMB_HEIGHT = 512;

    mpRosMap->n_next_id = opM->nNextId; // static long unsigned int nNextId;

    // DEBUG: show KFs which are used in LBA
    // mpRosMap->ms_opt_kfs = opM->GetOptKFs();                       //
    // std::set<long unsigned int> msOptKFs; mpRosMap->ms_fixed_kfs =
    // opM->GetFixedKFs();                     // std::set<long unsigned int>
    // msFixedKFs;

    // protected:

    mpRosMap->mn_id = opM->GetId(); // long unsigned int mnId;

    std::set<std::string> mspUpdatedMapPointIds;

    std::set<unsigned long int> &mspUpdatedKFIds = msUpdatedKFs;

    std::vector<std::string> mvpErasedMPIds;
    mvpErasedMPIds.reserve(msErasedMPs.size());
    for (std::set<std::string>::iterator it = msErasedMPs.begin();
         it != msErasedMPs.end(); ++it) {
      mvpErasedMPIds.push_back(*it);
    }

    std::vector<unsigned long int> mvpErasedKFIds;
    mvpErasedKFIds.reserve(msErasedKFs.size());

    for (std::set<unsigned long int>::iterator it = msErasedKFs.begin();
         it != msErasedKFs.end(); ++it) {
      mvpErasedKFIds.push_back(*it);
    }

    std::vector<orbslam3_interfaces::msg::KeyFrameUpdate> mvRosKFUpdates;
    mvRosKFUpdates.reserve(opM->GetAllKeyFrames().size());

    std::vector<orbslam3_interfaces::msg::MapPoint> mvpMapPoints;
    mvpMapPoints.reserve(5000);

    if (opM->GetAllKeyFrames().size() > 0 && !msUpdatedKFs.empty()) {

      for (std::set<unsigned long int>::iterator it = msUpdatedKFs.begin();
           it != msUpdatedKFs.end(); ++it) {
        ORB_SLAM3::KeyFrame *pKFi = mOrbKeyFrames[*it];
        if (pKFi && pKFi->GetMap()) //&& !pKFi->isBad())
        {
          pKFi->PreSave();
          if (pKFi->isBad()) {
            mvpErasedKFIds.push_back(pKFi->mnId);
            msErasedKFs.insert(pKFi->mnId);
          }

          const orbslam3_interfaces::msg::KeyFrameUpdate &msgKf =
              Converter::KeyFrameConverter::ORBSLAM3KeyFrameToROSKeyFrameUpdate(
                  pKFi, msUpdatedMPs, msErasedMPs,
                  false); // = FormDefaultKeyFrameMessage();
          mvRosKFUpdates.push_back(msgKf);
          for (const auto &mpMsg : msgKf.mvp_map_points) {
            if (mpMsg.mb_bad) {
              msErasedMPs.insert(mpMsg.m_str_hex_id);
              mvpErasedMPIds.push_back(mpMsg.m_str_hex_id);
              msUpdatedMPs.erase(mpMsg.m_str_hex_id);
            } else {
              mspUpdatedMapPointIds.insert(mpMsg.m_str_hex_id);
              msUpdatedMPs.erase(mpMsg.m_str_hex_id);
            }
          }
          pKFi->mnNextTarget = 0;
        }
      }
    }

    if (mbProcessMapPoints && !msUpdatedMPs.empty()) {
      for (std::set<std::string>::iterator it = msUpdatedMPs.begin();
           it != msUpdatedMPs.end();) {
        ORB_SLAM3::MapPoint *pMPi = mOrbMapPoints[*it];
        if (pMPi && !pMPi->isBad()) {
          pMPi->PreSave();

          mvpMapPoints.emplace_back(
              MapPointConverter::ORBSLAM3MapPointToROS(pMPi));
          if (pMPi->isBad()) {
            mvpErasedMPIds.push_back(pMPi->mstrHexId);
            msErasedMPs.insert(pMPi->mstrHexId);
          }
          it = msUpdatedMPs.erase(it);
        } else {
          mvpErasedMPIds.push_back(*it);
          msErasedMPs.insert(*it);
          it = msUpdatedMPs.erase(it);
        }
      }
    }

    mpRosMap->msp_map_points = mvpMapPoints;
    mpRosMap->msp_keyframes = mvRosKFUpdates;
    mpRosMap->mvp_backup_keyframes_ids =
        opM->GetBackupKeyFrames(); // std::vector<KeyFrame*> mvpBackupKeyFrames;

    mpRosMap->mvp_erased_keyframe_ids = mvpErasedKFIds;
    mpRosMap->mvp_erased_mappoint_ids = mvpErasedMPIds;

    // KeyFrame mp_kf_initial                    // KeyFrame* mpKFinitial;
    // KeyFrame mp_kf_lower_id                   // KeyFrame* mpKFlowerID;
    mpRosMap->mn_backup_kf_initial_id =
        opM->GetInitKFid(); // unsigned long int mnBackupKFinitialID;
    mpRosMap->mn_backup_kf_lower_id =
        opM->GetBackupKFLowerID(); // unsigned long int mnBackupKFlowerID;

    mpRosMap->mvp_reference_map_points_id =
        opM->GetBackupReferenceMapPointsId(); // std::vector<MapPoint*>
                                              // mvpReferenceMapPoints;

    mpRosMap->mb_imu_initialized =
        opM->GetImuInitialized(); // bool mbImuInitialized;

    mpRosMap->mn_map_change = opM->GetMapChange(); // int mnMapChange;
    mpRosMap->mn_map_change_notified =
        opM->GetMapChangeNotified(); // int mnMapChangeNotified;

    mpRosMap->mn_init_kf_id =
        opM->GetInitKFid();                     // long unsigned int mnInitKFid;
    mpRosMap->mn_max_kf_id = opM->GetMaxKFid(); // long unsigned int mnMaxKFid;
    // Index related to a big change in the map (loop closure, global BA)
    mpRosMap->mn_big_change_idx =
        opM->GetLastBigChangeIdx(); // int mnBigChangeIdx;

    mpRosMap->m_is_in_use = opM->IsInUse();          // bool mIsInUse;
    mpRosMap->m_has_thumbnail = opM->HasThumbnail(); // bool mHasTumbnail;
    mpRosMap->m_bad = opM->GetIsBad();               // bool mbBad = false;

    mpRosMap->mb_is_inertial = opM->IsInertial();  // bool mbIsInertial;
    mpRosMap->mb_imu_ba1 = opM->GetIniertialBA1(); // bool mbIMU_BA1;
    mpRosMap->mb_imu_ba2 = opM->GetIniertialBA2(); // bool mbIMU_BA2;
    return mpRosMap;
  }

  static orb_map *RosMapToOrbMap(const map::SharedPtr &rM, orb_map *mpPrevMap) {

    const bool mbFail = rM->mb_fail;
    std::vector<unsigned long int> &mvOptKFs = rM->ms_opt_kfs;
    const std::set<unsigned long int> msOptKFs(mvOptKFs.begin(),
                                               mvOptKFs.end());
    std::vector<unsigned long int> &mvFixedKFs = rM->ms_fixed_kfs;
    const std::set<unsigned long int> msFixedKFs(mvFixedKFs.begin(),
                                                 mvFixedKFs.end());
    const long unsigned int mnId = rM->mn_id;
    const std::vector<std::string> &mvpBackupMapPointsId =
        rM->mvp_backup_map_points_ids;
    const std::vector<unsigned long int> &mvpBackupKeyFramesId =
        rM->mvp_backup_keyframes_ids;

    std::vector<std::string> &mvUpdatedMPIds = rM->mvp_updated_map_points_ids;
    const std::set<std::string> msUpdatedMPIds(mvUpdatedMPIds.begin(),
                                               mvUpdatedMPIds.end());

    std::vector<unsigned long int> &mvUpdatedKFIds =
        rM->mvp_updated_keyframes_ids;
    const std::set<unsigned long int> msUpdatedKFIds(mvUpdatedKFIds.begin(),
                                                     mvUpdatedKFIds.end());

    const vector<unsigned long int> &mvBackupKeyFrameOriginsId =
        rM->mv_backup_keyframe_origins_id; // vector<unsigned long int>
                                           // mvBackupKeyFrameOriginsId;
    const unsigned long int mnBackupKFinitialID = rM->mn_backup_kf_initial_id;
    const unsigned long int mnBackupKFlowerID = rM->mn_backup_kf_lower_id;
    const std::vector<std::string> &mvpBackupReferenceMapPointsId =
        rM->mvp_reference_map_points_id;
    const bool mbImuInitialized = rM->mb_imu_initialized;
    const int mnMapChange = rM->mn_map_change;
    const int mnMapChangeNotified = rM->mn_map_change_notified;
    const long unsigned int mnInitKFid = rM->mn_init_kf_id;
    const long unsigned int mnMaxKFid = rM->mn_max_kf_id;
    const int mnBigChangeIdx = rM->mn_big_change_idx;
    const bool mIsInUse = rM->m_is_in_use;
    const bool mHasTumbnail = rM->m_has_thumbnail;
    const bool mbBad = rM->m_bad;
    const bool mbIsInertial = rM->mb_is_inertial;
    const bool mbIMU_BA1 = rM->mb_imu_ba1;
    const bool mbIMU_BA2 = rM->mb_imu_ba2;

    std::vector<unsigned long int> &mvErasedKFIds = rM->mvp_erased_keyframe_ids;
    const std::set<unsigned long int> msErasedKFIds(mvErasedKFIds.begin(),
                                                    mvErasedKFIds.end());

    std::vector<std::string> &mvErasedMPIds = rM->mvp_erased_mappoint_ids;
    const std::set<std::string> msErasedMPIds(mvErasedMPIds.begin(),
                                              mvErasedMPIds.end());

    if (mpPrevMap) {
      mpPrevMap->UpdateMap(
          mbFail, msOptKFs, msFixedKFs, mnId, mvpBackupMapPointsId,
          mvpBackupKeyFramesId, msUpdatedKFIds, msUpdatedMPIds,
          mvBackupKeyFrameOriginsId, mnBackupKFinitialID, mnBackupKFlowerID,
          mvpBackupReferenceMapPointsId, mbImuInitialized, mnMapChange,
          mnMapChangeNotified, mnInitKFid, mnMaxKFid, mnBigChangeIdx, mIsInUse,
          /*mHasTumbnail,*/ mbBad, msErasedKFIds,
          msErasedMPIds /*, mbIsInertial, mbIMU_BA1, mbIMU_BA2*/);
      return mpPrevMap;
    } else {
      return new orb_map(
          mbFail, msOptKFs, msFixedKFs, mnId, mvpBackupMapPointsId,
          mvpBackupKeyFramesId, mvBackupKeyFrameOriginsId, mnBackupKFinitialID,
          mnBackupKFlowerID, mvpBackupReferenceMapPointsId, mbImuInitialized,
          mnMapChange, mnMapChangeNotified, mnInitKFid, mnMaxKFid,
          mnBigChangeIdx, mIsInUse, mHasTumbnail, mbBad, mbIsInertial,
          mbIMU_BA1, mbIMU_BA2, msErasedKFIds, msErasedMPIds);
    }
  }
};

}; // namespace Converter
