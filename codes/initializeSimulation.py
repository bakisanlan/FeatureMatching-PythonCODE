# Brief: Settings, flight log, initial INS state and objects of droneMPF_DEMO.py.
#        droneMPF_DEMO.py calls initializeSimulation() once and then runs only the simulation loop.
#        Change the settings of the demo in this file.

import numpy as np
from StateEstimatorMPF import StateEstimatorMPF
from AerialImageModel import AerialImageModel
from DataBaseScanner import DatabaseScanner
from UAVCamera import UAVCamera
from INSBot import INSbot
from utils import getLogData, wrap2_180, eul2quat, quat2rotm
from VisualOdometry import VisualOdometry
from FeatureDetectorMatcher import FeatureDetectorMatcher


def initializeSimulation():
    """
    Settings, flight log, initial INS state and objects of droneMPF_DEMO.py.

    simSettings, data_dict, hINS, hAIM, hUAVCamera, hDB, hStateEstimatorMPF, hVisualOdometry = initializeSimulation()
      simSettings        : dict with all settings below (key = variable name); the simulation loop reads its settings from it
      data_dict          : dict with the part of the flight log (utils.getLogData)
      hINS               : INSbot, INS of the UAV with the IMU model
      hAIM               : AerialImageModel, satellite image with its features
      hUAVCamera         : UAVCamera, frames of the flight video and their features
      hDB                : DatabaseScanner, map scanner of the filter
      hStateEstimatorMPF : StateEstimatorMPF with hDB and the IMU parameters of hINS
      hVisualOdometry    : VisualOdometry, used only when simSettings['useVO'] is True

    The statements run in a fixed order, so the random numbers of the initial particles
    come in the same order at each call.
    """
    # ----- Simulation settings ---------------------------------------------------
    # Simulation timing, mapping and IMU type selection
    Tf      = 120
    num_level = 8
    ReferenceFrame = 'NED'
    MAP            = 'itu'  #unity_fl1
    IMUtype = 2  # 1: tactical grade, 2: commercial grade, other: perfect IMU

    # ----- Extract log data -----------------------------------------------------
    # Load CSV log and compute average dt between timestamps
    csv_path = "data/log/winter_flight.csv"
    # start_idx = 1306  #for itu video2
    # end_idx   = 2622
    start_idx = 4465  #for itu winter
    end_idx   = 6000
    data_dict = getLogData(csv_path, start_row=start_idx, end_row=end_idx)

    #Get dt
    timestamps_ms = data_dict['timestamp']
    dt_array = np.diff(timestamps_ms) / 1000.0  # convert to seconds
    # Mean sample time
    dt = np.mean(dt_array)

    # ----- Initial state from XKF (used as "ground truth" / reference) ----------
    # Position, velocity and attitude initialization (convert degrees to radians and to quaternion)
    # UAV_init_NED_pos_rel_img_ref  = ...
    UAV_init_NED_pos_rel_img_ref    = np.array([-405.8719, 171.2249, 0],dtype= float) # start point of the ITU winter video (LLA = [41.1004505, 29.0252685]), relative to the center of the satellite image
    pos0 = UAV_init_NED_pos_rel_img_ref

    # Read first XKF state as starting reference for position and velocity
    pN_init,pE_init, pD_init       = data_dict['XKF']['PN'][0] , data_dict['XKF']['PE'][0] , data_dict['XKF']['PD'][0]
    pos0_org = np.array([pN_init, pE_init, 0])

    vN_init, vE_init, vD_init      = data_dict['XKF']['VN'][0] , data_dict['XKF']['VE'][0] , data_dict['XKF']['VD'][0]
    V0 = np.array([vN_init, vE_init, vD_init])

    # Convert Euler (deg) to radians and to quaternion (order ZYX -> yaw, pitch, roll)
    roll_deg, pitch_deg, yaw_deg   = data_dict['XKF']['Roll'][0] , data_dict['XKF']['Pitch'][0] , data_dict['XKF']['Yaw'][0]
    # Wrap and convert angles to radians
    roll_rad  = np.deg2rad(wrap2_180(roll_deg))
    pitch_rad = np.deg2rad(wrap2_180(pitch_deg))
    yaw_rad   = np.deg2rad(wrap2_180(yaw_deg))
    # Reorder for ZYX => [yaw, pitch, roll]
    eul_angles_init = np.array([yaw_rad, pitch_rad, roll_rad])
    quat0       = eul2quat(eul_angles_init)  # [w, x, y, z]

    # Noise / bias placeholders for IMU (can be tuned)
    acc_bias  = np.zeros(3)     # initial accelerometer bias
    gyro_bias = np.zeros(3)     # initial gyroscope bias
    # Concatenate initial INS state vector passed to INSbot
    init_state = np.concatenate((pos0,V0,quat0,acc_bias,gyro_bias),axis=0)

    # ----- Initialize INS, Feature DM, Aerial Image Model, Camera, DB Scanner ----
    # Create INSbot instance (dead-reckoning + corrections)
    hINS = INSbot(init_state, dt=dt, ReferenceFrame=ReferenceFrame, IMUtype=IMUtype)

    # Feature detector / matcher configuration
    detector_opt = {'type' : 'SP', 'params' : {'max_num_keypoints': 1024}}
    matcher_opt  = {'type' : 'LightGlue' ,  'params' : {'depth_confidence' : 0.9, 'width_confidence' : 0.95}}
    # detector_opt = {'type' : 'ORB'}
    hFeatureDM = FeatureDetectorMatcher(detector_opt=detector_opt, matcher_opt= matcher_opt)

    # Aerial image database/model (provides map, feature locations and utilities)
    preFeatureFlag = True
    hAIM = AerialImageModel(MAP, FeatureDM = hFeatureDM, preFeatureFlag= preFeatureFlag)
    # hAIM.visualizeFeaturesAerialImage()
    snapDim = (300,300) # initial patch size (px); the loop sets it at each step
    fps = 60             # frame rate of the flight video
    # time_offset controls the starting frame/time offset into the video stream
    time_offset = 10     # start time in the video (s): from here the altitude is constant in the ITU winter video

    # UAV Camera settings (video input or preprocessed frames, GAN toggle)
    useGAN                  = False
    showFeatures            = True
    showFrame               = True
    rawVideoName            = 'itu_winter.mp4'
    PreProcessedVideoReal   = 'data/cyclegan/turbo/frames_generated/itu_winter_org.npy' 
    PreProcessedVideoFake   = 'data/cyclegan/turbo/frames_generated/data_itu_fake_sat_16001.npy'  # GAN frames; None: features from the raw frames
    # PreProcessedVideoFake       = None
    hUAVCamera              = UAVCamera(FeatureDM = hFeatureDM, dt = dt, snapDim = snapDim, fps = fps, cropFlag = True, 
                                        resizeFlag = True, time_offset= time_offset, useGAN = useGAN,
                                        PreProcessedVideoReal = PreProcessedVideoReal, 
                                        PreProcessedVideoFake = PreProcessedVideoFake,videoName= rawVideoName)

    # Database Scanner (retrieves candidate map patches and features)
    batch_mode = False
    hDB = DatabaseScanner(FeatureDM = hFeatureDM, AIM=hAIM,snapDim=snapDim, 
                          showFeatures= showFeatures, showFrame= showFrame,
                          batch_mode = batch_mode)

    # ----- MPF (Marginalized Particle Filter) estimator setup ---------------------
    # Configure particles, Kalman parts and initialize the MPF estimator
    useMPF = True
    N = 100  # Number of particles
    mu_part  = np.array([0,0,0])
    std_part = np.array([20,20,0])
    mu_kalman  = np.zeros(12)
    cov_kalman = np.zeros((12,12))
    v = 0.1   # exponent parameter of the likelihood function
    dt_mpf_meas_update = 1
    gimballedCamera = True
    KLDsamplingFlag = False  # If True, use KLD sampling for particle resampling
    closedLoop        = False  # If True, the MPF estimate corrects the INS nominal state (closed loop)
    predPerclosedLoop = 1      # Number of steps for each closed-loop correction
    hStateEstimatorMPF = StateEstimatorMPF(N,mu_part,std_part,mu_kalman,cov_kalman,dt,dt_mpf_meas_update,v, gimballedCamera = gimballedCamera, KLDsamplingFlag= KLDsamplingFlag)
    # Attach auxiliary data sources to the estimator
    hStateEstimatorMPF.DataBaseScanner = hDB
    hStateEstimatorMPF.Accelerometer   = hINS.IMU.Accelerometer
    hStateEstimatorMPF.Gyroscope       = hINS.IMU.Gyroscope

    # ----- Visual Odometry (optional) -----------------------------------------
    # Camera-to-body and body-to-inertia rotations for VO initial orientation
    useVO = False
    dt_vo = dt
    cam2body = quat2rotm(eul2quat([np.pi/2, 0,0]))
    body2inertia = quat2rotm(quat0)
    cam2inertia = body2inertia @ cam2body
    # Camera intrinsics (example values, replace with calibrated ones)
    fx, fy = 2889.99*(256/2210), 2889.99*(256/2210)
    cx, cy = 128, 128
    K = np.array([[fx, 0, cx],
                  [0, fy, cy],
                  [0,  0,  1]])
    hVisualOdometry = VisualOdometry(K = K, nfeatures = 1000,nlevels= num_level, type = 'SIFT', t = pos0, R = cam2inertia)

    # ----- Settings for the simulation loop ------------------------------------
    simSettings = {
        'Tf'                          : Tf,
        'num_level'                   : num_level,
        'ReferenceFrame'              : ReferenceFrame,
        'MAP'                         : MAP,
        'IMUtype'                     : IMUtype,
        'csv_path'                    : csv_path,
        'start_idx'                   : start_idx,
        'end_idx'                     : end_idx,
        'dt'                          : dt,
        'UAV_init_NED_pos_rel_img_ref': UAV_init_NED_pos_rel_img_ref,
        'pos0'                        : pos0,
        'pos0_org'                    : pos0_org,
        'V0'                          : V0,
        'quat0'                       : quat0,
        'acc_bias'                    : acc_bias,
        'gyro_bias'                   : gyro_bias,
        'init_state'                  : init_state,
        'detector_opt'                : detector_opt,
        'matcher_opt'                 : matcher_opt,
        'preFeatureFlag'              : preFeatureFlag,
        'snapDim'                     : snapDim,
        'fps'                         : fps,
        'time_offset'                 : time_offset,
        'useGAN'                      : useGAN,
        'showFeatures'                : showFeatures,
        'showFrame'                   : showFrame,
        'rawVideoName'                : rawVideoName,
        'PreProcessedVideoReal'       : PreProcessedVideoReal,
        'PreProcessedVideoFake'       : PreProcessedVideoFake,
        'batch_mode'                  : batch_mode,
        'useMPF'                      : useMPF,
        'N'                           : N,
        'mu_part'                     : mu_part,
        'std_part'                    : std_part,
        'mu_kalman'                   : mu_kalman,
        'cov_kalman'                  : cov_kalman,
        'v'                           : v,
        'dt_mpf_meas_update'          : dt_mpf_meas_update,
        'gimballedCamera'             : gimballedCamera,
        'KLDsamplingFlag'             : KLDsamplingFlag,
        'closedLoop'                  : closedLoop,
        'predPerclosedLoop'           : predPerclosedLoop,
        'useVO'                       : useVO,
        'dt_vo'                       : dt_vo,
        'fx'                          : fx,
        'fy'                          : fy,
        'cx'                          : cx,
        'cy'                          : cy,
        'K'                           : K,
    }
    return simSettings, data_dict, hINS, hAIM, hUAVCamera, hDB, hStateEstimatorMPF, hVisualOdometry
