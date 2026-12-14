import numpy as np
from scipy.spatial.transform import Rotation as R
from utils import *

# Brief: Inertial Navigation System (INS) implementation for dead-reckoning navigation.
#        Includes IMU sensor modeling with configurable noise characteristics,
#        kinematic state propagation, and correction mechanisms for external measurements.

# ---------------------------------------------------------
# Helper Classes for IMU Specs (similar to accelparams, gyroparams)
# ---------------------------------------------------------
class AccelParams:
    """
    Stores accelerometer noise/bias parameters for IMU sensor modeling.
    These parameters define the error characteristics of the accelerometer.
    """
    def __init__(self,
                 ConstantBias=0.0,
                 BiasInstability=0.0,
                 NoiseDensity=0.0,
                 RandomWalk = 0.0):
        """
        Parameters:
         - ConstantBias: Fixed bias offset in m/s^2
         - BiasInstability: Slow-varying bias (random walk) in m/s^2
         - NoiseDensity: White noise density in m/s^2 / sqrt(Hz)
         - RandomWalk: Random walk coefficient for bias drift
        """
        self.ConstantBias = ConstantBias
        self.BiasInstability = BiasInstability
        self.NoiseDensity = NoiseDensity
        self.RandomWalk = RandomWalk

class GyroParams:
    """
    Stores gyroscope noise/bias parameters for IMU sensor modeling.
    These parameters define the error characteristics of the gyroscope.
    """
    def __init__(self,
                 ConstantBias=0.0,
                 BiasInstability=0.0,
                 NoiseDensity=0.0,
                 RandomWalk = 0.0):
        """
        Parameters:
         - ConstantBias: Fixed bias offset in rad/s
         - BiasInstability: Slow-varying bias (random walk) in rad/s
         - NoiseDensity: White noise density in rad/s / sqrt(Hz)
         - RandomWalk: Random walk coefficient for bias drift
        """
        self.ConstantBias = ConstantBias
        self.BiasInstability = BiasInstability
        self.NoiseDensity = NoiseDensity
        self.RandomWalk   = RandomWalk


# ---------------------------------------------------------
# IMUSensor: Python approximation of MATLAB imuSensor
# ---------------------------------------------------------
class IMUSensor:
    """
    Pythonic approximation of MATLAB's imuSensor('accel-gyro') object.
    This class is callable: IMUSensor(acc, gyro, rot_matrix).
    It outputs biased + noisy IMU readings in the body frame,
    given true accelerations and angular velocities in the inertial frame.
    
    Models realistic IMU sensor behavior including:
    - Constant bias offsets
    - Bias instability (slow random walk)
    - White noise
    - Random walk noise
    """
    def __init__(self, ReferenceFrame='ENU', SampleRate=100.0):
        self.ReferenceFrame = ReferenceFrame
        self.SampleRate = SampleRate
        
        # Gravity vector sign convention (depends on reference frame)
        if ReferenceFrame == 'NED':
            self.g = np.array([0.0, 0.0, 9.8022])  #[41.1010349, 29.0254601, 160]
        elif ReferenceFrame == 'ENU':
            self.g = np.array([0.0, 0.0, -9.8022])
        else:
            raise ValueError("ReferenceFrame must be 'NED' or 'ENU'.")
        
        # Default perfect IMU params (no noise/bias)
        self.Accelerometer = AccelParams()
        self.Gyroscope     = GyroParams()

        # Noise state variables for bias modeling
        self.accumulatedAccelBias = 0.0
        self.Accb1 = 0 #Additive Noise by BiasInstability
        self.Accb2 = 0 #Additive Noise by NoiseDensity
        self.Accb3 = 0 #Additive Noise by RandomWalk
        
        self.accumulatedGyroBias  = 0.0
        self.Gyrob1 = 0
        self.Gyrob2 = 0
        self.Gyrob3 = 0
        
        # For reproducible random or controlled seeds:
        # self.rng = np.random.default_rng()

    def __call__(self, trueAcceleration, trueAngularVelocity, inertiaROTbody):
        """
        Generate IMU readings based on the true linear acceleration
        and true angular velocity in the inertial frame.
        Applies sensor errors (bias, noise) to simulate realistic IMU output.

        Input:
          - trueAcceleration: shape (3,) in [m/s^2], inertial frame
          - trueAngularVelocity: shape (3,) in [rad/s], inertial frame
          - inertiaROTbody: 3x3 rotation matrix from inertial frame to body frame
        
        Returns:
          (accReading_body, gyroReading_body): Noisy/biased body-frame measurements
        """
        # Transform inertial-frame measurements to body frame
        body_acc = inertiaROTbody @ (trueAcceleration - self.g)
        body_gyro = inertiaROTbody @ trueAngularVelocity

        # Add constant bias (fixed offset for this sensor)
        body_acc  += self.Accelerometer.ConstantBias
        body_gyro += self.Gyroscope.ConstantBias

        # Add time-varying noise components (three types)
        # 1) Bias instability: slow random walk (Gauss-Markov process approximation)
        self.Accb1 = self.Accb1/2 + np.random.normal(loc=0,scale=1,size = (3,)) * self.Accelerometer.BiasInstability
        # 2) White noise: proportional to square root of sample rate
        self.Accb2 = np.random.normal(loc=0,scale=1,size = (3,)) * np.sqrt(self.SampleRate/2) * self.Accelerometer.NoiseDensity
        # 3) Random walk: integrated white noise
        self.Accb3 = self.Accb3 + np.random.normal(loc=0,scale=1,size = (3,)) * (self.Accelerometer.RandomWalk/np.sqrt(self.SampleRate/2))
        
        # Same noise model for gyroscope
        self.Gyrob1 = self.Gyrob1/2 + np.random.normal(loc=0,scale=1,size = (3,)) * self.Gyroscope.BiasInstability
        self.Gyrob2 = np.random.normal(loc=0,scale=1,size = (3,)) * np.sqrt(self.SampleRate/2) * self.Gyroscope.NoiseDensity
        self.Gyrob3 = self.Gyrob3 + np.random.normal(loc=0,scale=1,size = (3,)) * (self.Gyroscope.RandomWalk/np.sqrt(self.SampleRate/2))
        
        body_acc  += self.Accb1 + self.Accb2 + self.Accb3
        body_gyro += self.Gyrob1 + self.Gyrob2 + self.Gyrob3

        # Return as row vectors to match MATLAB style
        return (body_acc, body_gyro)


# ---------------------------------------------------------
# INSbot Class
# ---------------------------------------------------------
class INSbot:
    """
    Python equivalent of the MATLAB INSbot class. 
    Implements a strapdown Inertial Navigation System with:
    - IMU-based dead-reckoning propagation
    - Error state Kalman filtering framework
    - Support for external measurement corrections (e.g., Visual Odometry)
    - Configurable IMU sensor grades (perfect, commercial, tactical)
    """

    def __init__(self, initialState, dt, ReferenceFrame='ENU', IMUtype=3):
        """
        Constructor for the INSbot class.

        Inputs:
         - initialState: array-like (16 x 1) state vector:
                         [position(3), velocity(3), quaternion(4), accel_bias(3), gyro_bias(3)]
         - dt: float, time step between IMU samples
         - ReferenceFrame: 'NED' or 'ENU' coordinate system convention
         - IMUtype: 1 => Tactical grade, 2 => Commercial grade, 3 => Perfect IMU
        """
        # Gravity vector sign convention
        if ReferenceFrame == 'NED':
            self.g = np.array([0.0, 0.0, 9.8022])
        elif ReferenceFrame == 'ENU':
            self.g = np.array([0.0, 0.0, -9.8022])
        else:
            raise ValueError("ReferenceFrame must be 'NED' or 'ENU'.")

        self.ReferenceFrame = ReferenceFrame
        self.dt = dt
        self.imuFs = 1.0 / dt  # IMU sampling frequency

        # Initialize nominal state (used for dead-reckoning)
        initialState = np.array(initialState, dtype=float).flatten()
        self.NomState = initialState.copy()

        # True kinematic state: [pN, pE, pD, yaw, pitch, roll]
        kinquat0 = quat2eul(initialState[6:10])
        self.TrueKinState = np.concatenate([initialState[0:3],kinquat0])  #pos,rot
        # True quaternion from initialState(7:10)
        self.TrueKinQuat  = initialState[6:10].copy()                     #quat

        # True state with 16 elements (same layout as the nominal state)
        # starts at the initial state:
        self.TrueState = initialState.copy()

        # Create two IMU instances: one with noise (for estimation), one perfect (for ground truth)
        self.IMU      = IMUSensor(ReferenceFrame, SampleRate=self.imuFs)
        self.IMUTruth = IMUSensor(ReferenceFrame, SampleRate=self.imuFs)
        
        # Set up IMU parameters depending on IMUtype
        if IMUtype == 1:  # Tactical Grade (high-quality military/aerospace IMU)
            # parameters of the tactical-grade IMU:
            DataSheetAccel = AccelParams(
                ConstantBias=1.7*9.81e-4,
                BiasInstability=9.81e-6,
                NoiseDensity=1e-12
            )
            DataSheetGyro = GyroParams(
                ConstantBias=7*np.pi/180/3600,
                BiasInstability=1.45*1e-8,
                NoiseDensity=5.81*1e-7
            )
        elif IMUtype == 2:  # Commercial Grade (consumer MEMS IMU, less accurate)
            DataSheetAccel = AccelParams(
                BiasInstability= np.array([60*abs(self.g[2])*1e-3, 60*abs(self.g[2])*1e-3, 80*abs(self.g[2])*1e-3 ]),
                NoiseDensity   = 300*abs(self.g[2])*1e-6 * np.ones(3)
            )
            DataSheetGyro = GyroParams(
                BiasInstability= 5*(np.pi/180) * np.ones(3),
                NoiseDensity   = 0.01*(np.pi/180) * np.ones(3)
            )
        else:
            # Perfect IMU (no noise, no bias) - for debugging/ideal case
            DataSheetAccel = AccelParams()
            DataSheetGyro  = GyroParams()

        # Assign sensor parameters to estimation IMU
        self.IMU.Accelerometer = DataSheetAccel
        self.IMU.Gyroscope     = DataSheetGyro
        self.NomState[10:13] = self.IMU.Accelerometer.ConstantBias * np.ones(3)
        self.NomState[13:16] = self.IMU.Gyroscope.ConstantBias     * np.ones(3)

        # IMUTruth is perfect (for generating ground truth trajectories)
        self.IMUTruth.Accelerometer = AccelParams()
        self.IMUTruth.Gyroscope     = GyroParams()

        # Initialize placeholders
        self.IMUreading      = [np.zeros(3), np.zeros(3)]
        self.IMUTruthreading = [np.zeros(3), np.zeros(3)]
        self.inertiaROTbody  = np.eye(3)
        self.prevTrueVelocity= np.concatenate([np.array(initialState[3:6]),np.zeros(3)])  # store [vel(3), angVel(3)] for finite difference

        # Counter for closed-loop correction timing
        self.predCount_bofore_closedLoop = 0

        # Error state covariance matrix (for EKF/error-state filtering)
        self.P = np.eye(15) * 1e-3  # small initial uncertainty
        
        # Visual Odometry measurement noise covariance
        self.VO_R_meas = np.eye(3) * 0.05  # variance 0.05 m^2 for each axis 
        
        # Print initialization summary
        print(f'INS initialized with initial states... \n [pos] : {initialState[0:3]},\n [vel] : {initialState[3:6]},\n [quat] : {initialState[6:10]},\n [acc_bias] : {initialState[10:13]},\n [gyro_bias] : {initialState[13:16]}')
        print(f'ReferenceFrame={self.ReferenceFrame}, IMUtype={IMUtype}')


    def move(self, u):
        """
        MOVE the UAV kinematic model based on the provided input commands.
        Uses a simplified coordinated-turn model for UAV dynamics.
        
        Inputs:
          u[0] = velocity (airspeed)
          u[1] = bank angle (roll) for turning maneuvers
        
        States are:
          [ pN, pE, pD, heading, flight_path_angle, bank_angle ]
        """

        g_val = np.linalg.norm(self.g)  # Gravity magnitude ~9.81 m/s^2
        velocity   = u[0]
        bank_angle = u[1]

        # Extract current attitude
        heading     = self.TrueKinState[3]
        flight_path = self.TrueKinState[4]

        ng = 1.0/np.cos(bank_angle)  # Load factor (g-load)

        # Kinematic equations of motion for UAV (coordinated turn model)
        dx = np.zeros(6)
        dx[0] =  velocity * np.cos(heading) * np.cos(flight_path)  # North velocity
        dx[1] =  velocity * np.sin(heading) * np.cos(flight_path)  # East velocity
        dx[2] = -velocity * np.sin(flight_path)                    # Down velocity (NED convention)
        dx[3] =  (g_val * ng / velocity) * (np.sin(bank_angle)/np.cos(flight_path))  # Heading rate
        dx[4] =  (g_val / velocity) * (ng*np.cos(bank_angle) - np.cos(flight_path))  # Flight path angle rate
        dx[5] =  0.0  # Bank angle rate (assume commanded directly)

        # Compute body-to-inertial rotation matrix from current quaternion
        self.inertiaROTbody = quat2rotm(self.TrueKinQuat).T    # Transpose for ENU convention

        # Convert Euler rates to body angular rates
        angular_vel_inertia = np.array([dx[5], dx[4], dx[3]])  # [roll_rate, pitch_rate, yaw_rate]
        angular_vel_body    = self.inertiaROTbody @ angular_vel_inertia

        # Update quaternion using small-angle rotation (exponential map)
        dq = exp_quat(angular_vel_body * self.dt)  # Incremental quaternion [w, x, y, z]
        self.TrueKinQuat = quatmultiply(self.TrueKinQuat,dq)
        # Convert updated quaternion back to Euler angles
        eul = quat2eul(self.TrueKinQuat)
        self.TrueKinState[3:6] = eul

        # Integrate position using Euler method
        self.TrueKinState[0:3] += dx[0:3] * self.dt

        # Post-move velocity in inertial frame
        trans_vel_post = np.array([
             velocity*np.cos(self.TrueKinState[3])*np.cos(self.TrueKinState[4]),
             velocity*np.sin(self.TrueKinState[3])*np.cos(self.TrueKinState[4]),
            -velocity*np.sin(self.TrueKinState[4])
        ])

        # Generate IMU sensor readings and propagate INS
        self.updateSensorReadings(np.concatenate([trans_vel_post, angular_vel_inertia]))

    def moveINS(self, GroundTruthFlag = True):
        """
        moveINS: Propagate the Nominal INS States using biased/noisy IMU readings
                 and optionally the TrueState using perfect IMU (for comparison).
        Implements standard strapdown INS mechanization equations.
        """
        # 1) Dead reckoning motion using the biased/noisy IMU readings
        RotM = quat2rotm(self.NomState[6:10]) # Body-to-inertial rotation matrix
        
        # Extract IMU measurements
        acc_m  =  self.IMUreading[0]
        gyro_m =  self.IMUreading[1]

        # Subtract estimated biases to get "corrected" measurements
        acc_nom  = acc_m  - self.NomState[10:13]
        gyro_nom = gyro_m - self.NomState[13:16]

        # Strapdown INS propagation equations
        V = self.NomState[3:6].copy()
        #V[2] = 0.0  # Optional: ignore vertical velocity if altitude is known
        # Position update: p = p + v*dt + 0.5*a*dt^2
        self.NomState[0:3]  += self.dt * (V + 0.5*(RotM@acc_nom + self.g)*self.dt)
        # Velocity update: v = v + a*dt
        self.NomState[3:6]  += self.dt * (RotM@acc_nom + self.g)
        # Quaternion update: q = q * dq (multiplicative update)
        self.NomState[6:10]  = quatmultiply(self.NomState[6:10], exp_quat(gyro_nom*self.dt))
        # Bias states remain constant (random walk model)
        self.NomState[10:13] = self.NomState[10:13] # Acc biases
        self.NomState[13:16] = self.NomState[13:16] # Gyro biases

        # 2) Ground Truth propagation using perfect IMU (if enabled)
        if GroundTruthFlag:
            RotM_truth = quat2rotm(self.TrueState[6:10])
            acc_m_truth  = self.IMUTruthreading[0]
            gyro_m_truth = self.IMUTruthreading[1]

            # No bias correction needed for perfect IMU
            acc_true  = acc_m_truth  - 0.0
            gyro_true = gyro_m_truth - 0.0

            Vt = self.TrueState[3:6]
            # Same INS equations for ground truth
            self.TrueState[0:3]  += self.dt*(Vt + 0.0*0.5*(RotM_truth@acc_true + self.g)*self.dt)
            self.TrueState[3:6]  += self.dt*(RotM_truth@acc_true + self.g)
            self.TrueState[6:10]  = quatmultiply(self.TrueState[6:10], exp_quat(gyro_true*self.dt))
            self.TrueState[10:13] = self.TrueState[10:13]
            self.TrueState[13:16] = self.TrueState[13:16]

    def correctINS(self, dx, closedLoop = False, predPerclosedLoop = 1):
        """
        Correct the INS nominal state using MPF error state solution 'dx'.
        'dx' is a 15x1 error state vector: [pos(3), vel(3), rot(3), acc_bias(3), gyro_bias(3)]
        
        For quaternion: multiplicative correction (quaternion product).
        For other states: additive correction.
        
        Parameters:
        - dx: Error state estimate from MPF/filter
        - closedLoop: If True, apply correction to nominal state (feedback correction)
        - predPerclosedLoop: Number of steps between corrections
        
        Returns:
        - CorrectedState: Full 16-element corrected state vector
        """
        dx = np.array(dx, dtype=float).flatten()

        # Multiplicative correction on quaternion from orientation error
        dq = exp_quat(dx[6:9])  # Convert small-angle error to quaternion
        qt = quatmultiply(self.NomState[6:10], dq)

        # Extract non-quaternion parts of error state
        dx_noRot   = np.concatenate([dx[0:6], dx[9:15]])
        Xnom_noRot = np.concatenate([self.NomState[0:6], self.NomState[10:16]])

        # Additive correction for position, velocity, and biases
        CorrectedState_noRot = Xnom_noRot + dx_noRot
        # Reassemble full corrected state
        CorrectedState = np.concatenate([CorrectedState_noRot[0:6], qt, CorrectedState_noRot[6:12]])
        
        # Apply closed-loop feedback correction (correct nominal state)
        if closedLoop and (self.predCount_bofore_closedLoop == predPerclosedLoop):
            self.NomState = CorrectedState.copy()
            self.predCount_bofore_closedLoop = 0
        
        self.predCount_bofore_closedLoop += 1
        return CorrectedState

    def updateSensorReadings(self, trueVelocity):
        """
        Update IMU readings given translational and angular velocity from
        the UAV kinematic model in the inertial frame.
        
        Uses finite-difference approximation for acceleration.
        
        Parameters:
        - trueVelocity: 6x1 array => [linear_vel(3), angular_vel(3)] in inertial frame
        """
        # Extract velocity components
        trueTranslationalVelocity = trueVelocity[0:3]
        trueAngularVelocity       = trueVelocity[3:6]

        # Approximate acceleration via finite difference
        prevVel = self.prevTrueVelocity[0:3]
        trueAcceleration = (trueTranslationalVelocity - prevVel)/self.dt
        self.prevTrueVelocity = trueVelocity.copy()

        # Generate biased/noisy body-frame IMU readings
        accelReading_body, gyroReading_body = self.IMU(trueAcceleration, trueAngularVelocity, self.inertiaROTbody)
        self.IMUreading = [accelReading_body, gyroReading_body]

        # Generate perfect IMU readings for ground truth
        accelReading_body_truth, gyroReading_body_truth = self.IMUTruth(trueAcceleration, trueAngularVelocity, self.inertiaROTbody)
        self.IMUTruthreading = [accelReading_body_truth, gyroReading_body_truth]

        # Propagate INS equations using these readings
        self.moveINS()

    def predictIMU(self, bodyAcceleration, bodyAngularVelocity, useV0 = False):
        """
        Predict the nominal state using given body-frame IMU measurements.
        This is the main interface for external IMU data (e.g., from log files).
        
        Inputs:
        - bodyAcceleration: (3x1) array of linear acceleration in body frame [m/s^2]
        - bodyAngularVelocity: (3x1) array of angular velocity in body frame [rad/s]
        - useV0: Flag to enable error-state EKF propagation (covariance update)
        """
        # Set IMU readings from external source
        self.IMUreading      = [bodyAcceleration, bodyAngularVelocity]
        
        # Propagate INS nominal state using these readings
        self.moveINS(GroundTruthFlag = False)
        
        # Optionally propagate error-state covariance (EKF prediction step)
        if useV0:
            self.predictErrorState(bodyAcceleration, bodyAngularVelocity)
        
    def predictErrorState(self, acc_m, gyro_m):
        """
        Error-state Extended Kalman Filter (EKF) prediction step.
        Propagates the error-state covariance matrix P using linearized dynamics.
        
        This implements the standard EKF prediction for INS error states:
        P(k+1) = F*P(k)*F' + G*Q*G'
        
        where F is the state transition matrix and Q is process noise covariance.
        """
        # Bias-corrected IMU measurements
        acc_nom = acc_m   - self.NomState[10:13]  
        gyro_nom = gyro_m - self.NomState[13:16] 

        # Rotation matrix from nominal quaternion
        rotM_nom = quat2rotm(self.NomState[6:10])

        # Skew-symmetric matrix for cross-product operations
        acc_nom_skew = np.array([
            [0.0,         -acc_nom[2],  acc_nom[1]],
            [acc_nom[2],   0.0,        -acc_nom[0]],
            [-acc_nom[1],  acc_nom[0],  0.0]
        ])
        
        # Build state transition matrix F (15x15)
        # Block structure: [pos, vel, att, acc_bias, gyro_bias]
        block_pos  = np.hstack([np.eye(3)      , np.eye(3) * self.dt ,  np.zeros((3,3))                   ,  np.zeros((3,3))    ,  np.zeros((3,3))])
        block_vel  = np.hstack([np.zeros((3,3)), np.eye(3)           , -rotM_nom @ acc_nom_skew * self.dt , -rotM_nom * self.dt ,  np.zeros((3,3))])
        block_ang  = np.hstack([np.zeros((3,3)), np.zeros((3, 3))    ,  exp_rot(gyro_nom * self.dt).T     ,  np.zeros((3,3))    , -np.eye(3) * self.dt])
        block_accb = np.hstack([np.zeros((3,3)), np.zeros((3, 3))    ,  np.zeros((3,3))                   ,  np.eye(3)          ,  np.zeros((3,3))])
        block_gyrb = np.hstack([np.zeros((3,3)), np.zeros((3, 3))    ,  np.zeros((3,3))                   ,  np.zeros((3,3))    ,  np.eye(3)])
        
        Fx = np.vstack([block_pos, block_vel, block_ang, block_accb, block_gyrb])
    
        # Process noise covariance Q (12x12) for [vel_noise, att_noise, acc_bias_noise, gyro_bias_noise]
        Q = np.zeros((12, 12))
        Q[0:3,   0:3]   = (self.IMU.Accelerometer.BiasInstability ** 2) * self.dt ** 2
        Q[3:6,   3:6]   = (self.IMU.Gyroscope.BiasInstability ** 2)     * self.dt ** 2
        Q[6:9,  6:9]  = (self.IMU.Accelerometer.NoiseDensity ** 2)    * self.dt 
        Q[9:12, 9:12] = (self.IMU.Gyroscope.NoiseDensity ** 2)        * self.dt 
        
        # Noise input matrix G (15x12) - maps process noise to state errors
        Fi = np.vstack([np.zeros((3,12)),  np.eye(12)])
        
        # Propagate covariance: P = F*P*F' + G*Q*G'
        self.P = Fx @ self.P @ Fx.T + Fi @ Q @ Fi.T
        
    def VO_update(self, VO_pos):
        """
        Update the INS filter with a Visual Odometry position measurement.
        Implements a standard Kalman filter measurement update (correction step).
        
        Parameters:
          VO_pos : measured position from VO (3D numpy array)
        """
        # Measurement matrix H (3x15): only position states are observed
        H = np.zeros((3, 15))
        H[0:3, 0:3] = np.eye(3)

        # Innovation (measurement residual)
        p_est = self.NomState[0:3]
        y = VO_pos - p_est
        
        # Innovation covariance S = H*P*H' + R
        S = H @ self.P @ H.T + self.VO_R_meas
        
        # Kalman gain K = P*H' * inv(S)
        K = self.P @ H.T @ np.linalg.inv(S)
        
        # Compute error state update (15x1 vector)
        delta_x = K @ y
        
        # Covariance update using Joseph form for numerical stability
        # P = (I - K*H)*P*(I - K*H)' + K*R*K'
        I_KH = np.eye(15) - K @ H
        self.P = I_KH @ self.P @ I_KH.T + K @ self.VO_R_meas @ K.T
        
        # Apply state corrections (additive for position/velocity, multiplicative for attitude)
        self.NomState[0:2]   += delta_x[0:2]  # XY position correction
        self.NomState[3:5]   += delta_x[3:5]  # XY velocity correction
        # Note: Attitude and bias corrections are commented out (can be enabled if needed)
        # self.NomState[6:10]   = quatmultiply(self.NomState[6:10], exp_quat(delta_x[6:9])) 
        # self.NomState[10:13] += delta_x[9:12]
        # self.NomState[13:16] += delta_x[12:15]