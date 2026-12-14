# Brief: Simulation script that runs a marginalized particle filter (MPF) state estimator for a UAV using
#        IMU log data and image measurements from a dataset; visualizes results and saves states.
#        initializeSimulation.py makes the settings, reads the flight log and creates the objects.

import os
import numpy as np
import matplotlib.pyplot as plt
from Timer import Timer
from plotter import plot_positions,PlotCamera,combineFrame,DynamicErrorPlot, TwoDynamicPlotter
from utils import *
from initializeSimulation import initializeSimulation

# ----- Initialization (settings, flight log, initial state, objects) ---------
# The settings are in initializeSimulation.py
simSettings, data_dict, hINS, hAIM, hUAVCamera, hDB, hStateEstimatorMPF, hVisualOdometry = initializeSimulation()

# Settings that the simulation loop uses
Tf                           = simSettings['Tf']
dt                           = simSettings['dt']
UAV_init_NED_pos_rel_img_ref = simSettings['UAV_init_NED_pos_rel_img_ref']
pos0_org                     = simSettings['pos0_org']
acc_bias                     = simSettings['acc_bias']
useGAN                       = simSettings['useGAN']
showFeatures                 = simSettings['showFeatures']
showFrame                    = simSettings['showFrame']
useVO                        = simSettings['useVO']
dt_vo                        = simSettings['dt_vo']
fx, cx                       = simSettings['fx'], simSettings['cx']
closedLoop                   = simSettings['closedLoop']
predPerclosedLoop            = simSettings['predPerclosedLoop']
simTime                      = 0     # simulation time (s)
n_VO                         = 1e-5  # counter of the visual odometry steps

# ----- Prepare storage lists for logging states and outputs ----------------
gt_position_list           = []
gt_velocity_list           = []
gt_euler_list              = []
gtState_list               = []

# Estimated states and particles
PF_position_list           = [] 
PF_velocity_list           = []
PF_euler_list              = []
PF_particles_position_list = []
estState_list              = []

# ----- Plotters & flags ----------------------------------------------------
useFramePlotter = True
sim_per_plot = 10
flagErrorPlot = True
flagFramePlot = True
if flagErrorPlot:
    ErrorPlotter = DynamicErrorPlot()
if flagFramePlot:
    CamPlotter = PlotCamera(useFramePlotter= useFramePlotter)

# ----- Main simulation loop ------------------------------------------------
# Iterate until simTime reaches the simulation time Tf
# The loop reads GT, IMU, runs INS predict, snaps camera images, optionally runs VO,
# performs MPF update and stores results for plotting and saving.
num_samples = len(data_dict['timestamp'])
idx = 0         # row of the log part (step index k)
# Show the figure
plt.show(block = False)
while simTime < Tf:
   with Timer('Simulation Elapsed Time', printFlag = False):
        # ~~~ XKF1 estimate of the autopilot as the ground truth ~~~
        # Read ground-truth position/velocity/attitude from XKF log and offset to image/map frame
        gt_pN, gt_pE, gt_pD = data_dict['XKF']['PN'][idx], data_dict['XKF']['PE'][idx], data_dict['XKF']['PD'][idx]
        gt_POS = np.array([gt_pN, gt_pE, gt_pD] ,dtype=float) - pos0_org + UAV_init_NED_pos_rel_img_ref  #offset UAV position relative to center of the image

        gt_vN, gt_vE, gt_vD = data_dict['XKF']['VN'][idx], data_dict['XKF']['VE'][idx], data_dict['XKF']['VD'][idx]
        gt_V = np.array([gt_vN, gt_vE, gt_vD], dtype=float)

        gt_roll, gt_pitch, gt_yaw = wrap2_180(data_dict['XKF']['Roll'][idx]), wrap2_180(data_dict['XKF']['Pitch'][idx]), wrap2_180(data_dict['XKF']['Yaw'][idx])
        gt_eul = np.array([np.deg2rad(gt_yaw), np.deg2rad(gt_pitch), np.deg2rad(gt_roll)], dtype=float)  # ZYX order
        gt_quat = eul2quat(gt_eul)  # [w, x, y, z]
        
        gt_GyroBiasX ,gt_GyroBiasY, gt_GyroBiasZ = data_dict['XKF']['GX'][idx], data_dict['XKF']['GY'][idx], data_dict['XKF']['GZ'][idx],
        gt_GyroBias = np.deg2rad(np.array([gt_GyroBiasX ,gt_GyroBiasY, gt_GyroBiasZ], dtype=float))

        # Compose the full GT state vector used for comparisons/updates
        gtState = np.concatenate((gt_POS,gt_V,gt_quat,acc_bias,gt_GyroBias),axis=0)
        
        # Map border check (not active): stop when the nominal position leaves the map
        # if (hINS.NomState[0] > 8900) | (hINS.NomState[0] < -8900) | (hINS.NomState[1] > 8900) | (hINS.NomState[1] < -8900):
        #     print('UAV went outside of map border')
        #     break
        
        
        # ~~~ Get IMU data (body-frame) from the log IMU ~~~
        # Read accelerometer and gyroscope from the logged IMU and package them for MPF input
        accX, accY, accZ = data_dict['IMU']['AccX'][idx], data_dict['IMU']['AccY'][idx], data_dict['IMU']['AccZ'][idx]
        gyrX, gyrY, gyrZ = data_dict['IMU']['GyrX'][idx], data_dict['IMU']['GyrY'][idx], data_dict['IMU']['GyrZ'][idx]
        acc_body  = np.array([accX, accY, accZ], dtype=float)
        gyro_body = np.array([gyrX, gyrY, gyrZ], dtype=float)
        inputParticle = [acc_body, gyro_body]  # store IMU measurement for input to MPF

        # ~~~ Predict INS states (dead-reckoning) ~~~
        # Propagate the INS with the IMU reading. The next lines set the known states to the ground truth.
        hINS.predictIMU(acc_body, gyro_body, useVO)
        # The vertical position, the vertical velocity and the orientation are known
        hINS.NomState[2]    = gtState[2]
        hINS.NomState[5]    = gtState[5]
        hINS.NomState[6:10] = gtState[6:10]
        # Set X/Y velocity with small noise around GT velocity (to simulate uncertainty)
        hINS.NomState[3:5]  = gtState[3:5] + 1*np.random.normal(loc=0.0, scale=1.0, size=2)   # set velocity to GT velocity
        
        # UAV camera image (measurement of the filter)
        with Timer('UAV Cam', printFlag = False):  
            # Update patch size based on altitude and map resolution
            hStateEstimatorMPF.DataBaseScanner.snapDim = int(((-gtState[2]/fx) * 2 * cx) * (1/hAIM.mp)), int(((-gtState[2]/fx) * 2 * cx) * (1/hAIM.mp))
            hUAVCamera.snapDim                         = hStateEstimatorMPF.DataBaseScanner.snapDim
            # Request a camera snapshot (real or GAN-generated frame). Returns keypoints and descriptors.
            UAVFrame, UAVFakeFrame, UAVKp, UAVDesc = hUAVCamera.snapUAVImage(DB = hStateEstimatorMPF.DataBaseScanner, showFeatures=showFeatures, showFrame=showFrame)
            # Select which frame to use for MPF depending on GAN switch
            if useGAN:
                UAVFrameMPF = UAVFakeFrame
            else:
                UAVFrameMPF = UAVFrame     
                  
                
        ### Visual Odometry Estimation
        if useVO and (simTime % (dt_vo*n_VO) <= dt):
            frameVO = hUAVCamera.curr_frame
            if frameVO is not None:
                
                V_IMU_norm = np.linalg.norm(gtState[3:6])
                scale = V_IMU_norm * dt_vo
                
                R_cam, t_cam = hVisualOdometry.process_vo_frame(frameVO, scale)
                
                if t_cam is not None:
                    hINS.VO_update(gtState[0:3])
            
                n_VO += 1
        
        #### MPF Estimation
        
        # Build visualization frame coordinates for particles and GT
        particlesPos = hStateEstimatorMPF.particles + hINS.NomState[0:3].reshape(-1, 1) # shape 3,N
        pxGT  = ned2px(gt_POS                , hAIM.leftupperNED, hAIM.mp, hDB.pxRned).squeeze()
        pxINS = ned2px(hINS.NomState[0:3]    , hAIM.leftupperNED, hAIM.mp, hDB.pxRned).squeeze()
        pxPF  = ned2px(particlesPos.T.copy() , hAIM.leftupperNED, hAIM.mp, hDB.pxRned)   
        pxPF_with_weights = np.hstack((pxPF, hStateEstimatorMPF.weights.reshape(-1, 1)))
        
        # Call the MPF estimator to get parameter updates (using IMU + image measurements)
        with Timer('MPF', printFlag = False):
            param = hStateEstimatorMPF.getEstimate(inputParticle, hINS.NomState, UAVKp, UAVDesc, closedLoop= closedLoop, predPerclosedLoop= predPerclosedLoop , UAVframe= UAVFrameMPF)
        
        # Apply corrections from estimator back to INS
        estState = hINS.correctINS(param["State"], closedLoop= closedLoop, predPerclosedLoop = predPerclosedLoop)
        particlesPos = hStateEstimatorMPF.particles + hINS.NomState[0:3].reshape(-1, 1) # shape 3,N

        FramemostLikelihoodPart = hStateEstimatorMPF.FramemostLikelihoodPart
        
        # Storing values for later plotting and saving
        gt_position_list.append(gt_POS)
        PF_position_list.append(estState[0:3].copy())
        PF_particles_position_list.append(particlesPos.T.copy())
        
        # Plotting (periodic)
        if ((simTime % (dt * sim_per_plot)) < 0.1):
            # Update error plots
            if flagErrorPlot:
                ErrorPlotter.update(gtState[0:16],hINS.NomState[0:16], estState[0:16], timeConstant = dt*sim_per_plot)
            # Update frame visualization (UAV, generated SAT image, particle SAT view and combined frame)
            if flagFramePlot:
                combinedFrame = combineFrame(hAIM.I, pxGT, None, pxPF_with_weights)
                CamPlotter.snapNow(
                                (UAVFrame                 , 'UAV Camera'                         , f'Flight time is {simTime:.2f} s '), # \n Detected Features: {UAVKp.shape[0]}'),
                                (UAVFakeFrame             , 'Generated Fake SAT Img'             , f'Detected Features: {UAVKp.shape[0]}'),
                                (FramemostLikelihoodPart  , 'Most likelihood Particle SAT View'  , f'Detected Features: {list(hStateEstimatorMPF.DataBaseScanner.partInfo.values())[0]} \n Matched features:  {list(hStateEstimatorMPF.DataBaseScanner.partInfo.values())[1]}'),
                                (combinedFrame            , 'Particles, Ground Truth in Map'     , f'Position XY RMSE: {np.sqrt(np.mean((gt_POS[0:2] - estState[0:2])**2)):.2f} m'),)
        
        # if t_cam is not None:
        #     TwoPlotter.update_plots(t_cam,gt_POS)
        
        gtState_list.append(gtState)
        estState_list.append(estState)
        
        # Time update and loop index increment
        simTime += dt
        idx += 1

# Plot and save the recorded GT and estimated state arrays
plot_positions(ground_truth= gt_position_list,
               estimated_position = PF_position_list,
               particles_positions = PF_particles_position_list,
               plot_2d= True)

# Output folder of the saved state arrays (relative to the working folder: run the script in ImageMatchingPYTHON)
output_dir = "data/output"
os.makedirs(output_dir, exist_ok=True)

frames_array = np.stack(gtState_list, axis=0)
np.save(os.path.join(output_dir, "data_GT.npy"), frames_array)

frames_array = np.stack(estState_list, axis=0)
np.save(os.path.join(output_dir, "data_EST_nogan.npy"), frames_array)
