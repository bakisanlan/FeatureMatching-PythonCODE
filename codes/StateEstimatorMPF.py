# Brief: Marginalized Particle Filter (MPF) implementation for UAV state estimation.
#        Combines Monte Carlo particle filtering for nonlinear position states with
#        Kalman filtering for linear states (velocity, orientation, biases).
#        Uses image-based feature matching for measurement updates.

import numpy as np
from scipy.spatial.transform import Rotation as R
from utils import *
from scipy.stats import norm
from math import ceil


class StateEstimatorMPF:
    """
    This is the Python translation of the MATLAB StateEstimatorMPF class.

    Main property of MPF: states of filter is divided into two parts: nonlinear and linear.
    Nonlinear states represent the Monte Carlo filtering procedure. Particles are updated
    via a measurement function that depends on position/orientation (highly nonlinear).
    
    Linear states (velocity, orientation, accelerometer bias, gyroscope bias) are updated 
    via Kalman Filtering. It combines Monte Carlo for nonlinear states and KF for linear states.
    """
    def __init__(
        self, N, mu_part, std_part, mu_kalman, cov_kalman, dt, dt_mpf_meas_update, v,
        gimballedCamera = False, KLDsamplingFlag = False, 
        KLDparams = {'epsilon': 0.15, 'delta': 0.01, 'binSize': 5.00, 'nMax': 500,  'nMin': 10}):
        """
        Constructor for the MPF object.

        Parameters
        ----------
        N : int
            Number of particles
        mu_part : ndarray of shape (3,)
            Mean of position error states (nonlinear states)
        std_part : ndarray of shape (3,)
            Std dev of position error states (nonlinear states)
        mu_kalman : ndarray of shape (12,)
            Mean of linear states (velocity error(3), orientation error(3), accel bias(3), gyro bias(3))
        cov_kalman : ndarray of shape (12, 12)
            Covariance matrix of linear states
        dt : float
            IMU sampling timestep
        dt_mpf_meas_update : float
            Time interval between measurement updates (can be slower than IMU rate)
        v : float
            Likelihood exponentiel parameter for weighting particles
        gimballedCamera : bool
            Flag indicating if camera is gimballed (stabilized) or body-fixed
        KLDsamplingFlag : bool
            Enable adaptive KLD-sampling for dynamic particle count
        KLDparams : dict
            Parameters for KLD-sampling algorithm
        """
        # MPF parameters
        self.N = N                              # Number of particles
        self.dt = dt                             # Time step for state propagation
        self.dt_mpf_meas_update = dt_mpf_meas_update  # Measurement update interval
        self.v = v                               # Likelihood sharpening parameter
        self.n_nonlin = len(mu_part)            # Dimension of nonlinear states (position: 3)
        self.n_lin = len(mu_kalman)             # Dimension of linear states (12)
        self.gimballedCamera = gimballedCamera  # Camera mounting configuration
        
        # KLD adaptive sampling parameters
        self.KLDsamplingFlag = KLDsamplingFlag
        self.KLDparam        = KLDparams 
            
        # Estimation counter for triggering measurement updates
        self.count_est = 0

        # Full error-state estimate (3 nonlinear + 12 linear = 15 total)
        self.X = np.zeros((15, 1))              # Combined state estimate
        self.P = np.diag(np.zeros(15))          # Combined covariance matrix

        # Initialize the particle set, weights, linear KF states, etc.
        self._mpf_initialize(mu_part, std_part, mu_kalman, cov_kalman)

        # Placeholders for IMU sensor models; set these externally
        self.Accelerometer = None
        self.Gyroscope = None
        self.FramemostLikelihoodPart = None     # Frame from most likely particle for visualization

        # Placeholder for database scanner (provides map-based measurements)
        self.DataBaseScanner = None

        # Likelihood values for each particle (updated during measurement)
        self.likelihood = np.ones(self.N)
        
        # Counter for closed-loop correction timing
        self.predCount_bofore_closedLoop = 0

    def getEstimate(self, u, X_nom, UAVKp, UAVDesc , closedLoop = False, predPerclosedLoop = 1 , UAVframe = None):
        """
        Main estimation loop of MPF:
            1) Predict error states based on IMU signals
            2) Compute likelihood of each particle based on image matching
            3) Update (weights) with that likelihood (Bayes)
            4) Estimate the final states
            5) Possibly resample the particles

        Parameters
        ----------
        u : list [accel(3), gyro(3)]
            IMU signals: body-frame acceleration and angular velocity
        X_nom : ndarray of shape (16,)
            Nominal INS states (position, velocity, quaternion, biases, etc.)
            - Position(3), Velocity(3), Quaternion(4), Accel_bias(3), Gyro_bias(3)
        UAVKp : ndarray
            UAV image keypoints for feature matching
        UAVDesc : ndarray or dict
            UAV image descriptors for feature matching
        closedLoop : bool
            Enable closed-loop error state correction
        predPerclosedLoop : int
            Number of prediction steps before applying closed-loop correction
        UAVframe : ndarray (optional)
            UAV camera frame for visualization

        Returns
        -------
        param_estimate : dict
            Dictionary containing:
                "State":      (15,)  the combined MPF error-state estimate
                "Covariance": (15,15) the combined MPF error-state covariance
        """
        self.count_est += 1

        # 1) Predict: Propagate particles and Kalman states using IMU
        self._predict(u, X_nom)

        # Only perform measurement update at specified intervals (can be slower than IMU rate)
        if self.count_est % (round(self.dt_mpf_meas_update / self.dt)) == 0:

            # 2) Likelihood: Compare each particle's view with UAV image via feature matching
            self._find_likelihood_particles(X_nom , UAVKp, UAVDesc, UAVframe)

            # 3) Measurement update: Adjust particle weights based on likelihood (Bayesian update)
            self._update_weights()

        # 4) Estimate: Compute weighted mean and covariance from particle set
        self._estimate(closedLoop, predPerclosedLoop)

        # 5) Resample: Prevent particle degeneracy by resampling when effective N is low
        self._resample()

        # Prepare output dictionary with current state estimate
        param_estimate = {
            "State":      self.X.copy(),  # (15,1)
            "Covariance": self.P.copy()   # (15,15)
        }
        return param_estimate

    # ---------------------------------------------------------------------
    #  Internal methods (leading underscore)
    # ---------------------------------------------------------------------
    def _mpf_initialize(self, mu_part, std_part, mu_kalman, cov_kalman):
        """
        Initializes the particle set, weights, and per-particle linear KF states.
        Creates Gaussian-distributed particles around the initial position estimate.
        Each particle maintains its own Kalman filter for linear states.
        """
        
        # Store the initialization parameters for potential reset
        if self.count_est == 0:
            self.mu_part    = mu_part
            self.std_part   = std_part
            self.mu_kalman  = mu_kalman
            self.cov_kalman = cov_kalman
        
        # Create gaussian distributed particles around aircraft position
        # shape: (3, N) - each column is a particle's position error
        mu_part_2d = np.tile(mu_part.reshape(-1, 1), (1, self.N))
        std_part_2d = np.tile(std_part.reshape(-1, 1), (1, self.N))
        self.particles = mu_part_2d + std_part_2d * np.random.randn(self.n_nonlin, self.N)

        # Initialize weights uniformly (all particles equally likely initially)
        self.weights = np.ones((self.N,)) / self.N

        # Create linear Kalman Filter states for each particle
        # Each particle has its own 12D linear state and 12x12 covariance
        if mu_kalman is not None:
            mu_kalman_2d = np.tile(mu_kalman.reshape(-1, 1), (1, self.N))  # shape (12, N)
            cov_kalman_3d = np.tile(cov_kalman[:, :, np.newaxis], (1, 1, self.N))  # shape (12,12,N)
            self.KalmanFiltersState = mu_kalman_2d
            self.KalmanFiltersCovariance = cov_kalman_3d
        
    def _predict(self, u, X_nom):
        """
        Propagate error states' kinematic equations based on IMU vector u (body accel & gyro).
        Uses the error-state formulation that tracks the deviations from the nominal trajectory.
        Applies process noise and propagates both nonlinear (particle) and linear (Kalman) states.
        """
        if self.Accelerometer is None or self.Gyroscope is None:
            raise ValueError(
                "Accelerometer or Gyroscope objects have not been set. "
                "Please set them before calling `getEstimate`."
            )

        n = self.n_nonlin
        l = self.n_lin

        # Extract IMU measurements from input array
        acc_m =  u[0]   # Body-frame acceleration measurement
        gyro_m = u[1]   # Body-frame angular velocity measurement

        # Compute nominal (bias-corrected) IMU outputs
        # Subtract estimated biases from measurements
        acc_nom = acc_m  - (X_nom[10:13]  + self.X[9:12].T.squeeze())
        # acc_nom[2] = 0  # Optional: ignore Z acceleration if altitude is known

        gyro_nom = gyro_m - (X_nom[13:16] + self.X[12:15].T.squeeze())

        # Rotation matrix from nominal quaternion (body to inertial frame)
        rotM_nom = quat2rotm(X_nom[6:10])  # X_nom(7:10) in MATLAB

        # Create skew-symmetric matrix of acceleration
        acc_nom_skew = np.array([
            [0.0,         -acc_nom[2],  acc_nom[1]],
            [acc_nom[2],   0.0,        -acc_nom[0]],
            [-acc_nom[1],  acc_nom[0],  0.0]
        ])

        # Nonlinear state transition matrix (identity for position errors)
        f_nonlin = np.eye(n)
        # Coupling matrix: how linear states affect nonlinear state prediction
        # Only velocity errors (first 3 of 12 linear states) directly affect position
        A_nonlin = np.hstack([np.eye(n) * self.dt, np.zeros((n, l - n))])

        # Linear state transition matrix A_lin (12x12) built from 4 blocks
        # Block 1: Velocity error dynamics (affected by rotation and acceleration errors)
        block_1 = np.hstack([np.eye(3)        , -rotM_nom @ acc_nom_skew * self.dt  , -rotM_nom * self.dt  ,  np.zeros((3, 3))])
        # Block 2: Orientation error dynamics (affected by gyro bias errors)
        block_2 = np.hstack([np.zeros((3, 3)) ,  exp_rot(gyro_nom * self.dt).T      ,  np.zeros((3, 3))    , -np.eye(3) * self.dt])
        # Block 3: Accelerometer bias dynamics (random walk model)
        block_3 = np.hstack([np.zeros((3, 3)) ,  np.zeros((3, 3))                   ,  np.eye(3)           ,  np.zeros((3, 3))])
        # Block 4: Gyroscope bias dynamics (random walk model)
        block_4 = np.hstack([np.zeros((3, 3)) ,  np.zeros((3, 3))                   ,  np.zeros((3, 3))    ,  np.eye(3)])
 
        A_lin = np.vstack([block_1, block_2, block_3, block_4])
        f_lin = np.zeros((l,n))

        # Measurement matrix C of the linear states (not used)
        # C = np.zeros((1, l))

        # Process noise terms for the nonlinear (Qn), linear (Ql), and cross-cov (Qnl)
        # Qn is a 3x3 for the particle position exploration
        noise_rate = 100 
        V = np.linalg.norm(X_nom[3:6]) + 1e-6  # Current velocity magnitude
        Qn = np.diag([V/noise_rate,V/noise_rate, 0.0001])   # Lateral noise proportional to velocity for particles exploration

        Qnl = np.zeros((n, l))  # Cross-covariance (typically zero for decoupled noise)
        
        # Ql: Process noise for linear states (IMU sensor noise characteristics)
        Ql = np.diag(np.hstack([
                               (self.Accelerometer.BiasInstability ** 2)                 * self.dt ** 2,      # Accel bias random walk (3,)
                               (self.Gyroscope.BiasInstability  ** 2)                    * self.dt ** 2,      # Gyro bias random walk (3,)
                               (self.Accelerometer.NoiseDensity ** 2)                    * self.dt     ,      # Accel white noise (3,)
                               (self.Gyroscope.NoiseDensity  ** 2)                       * self.dt            # Gyro white noise (3,)
                               ]))

        # Perform the per-particle propagation (MPF loop)
        c = 3  # Exponent for non-Gaussian noise distribution (more outlier-robust)
        for i in range(self.N):
            # 1) Nonlinear state update (particle position error propagation)
            particle_current = self.particles[:, i].copy()

            # Predicted noise covariance for this particle
            noise_part = (A_nonlin @ self.KalmanFiltersCovariance[:, :, i] @ A_nonlin.T + Qn)
            
            # Particle dynamics: deterministic propagation + stochastic diffusion
            self.particles[:, i] = (
                                    f_nonlin @ particle_current              +                              # Previous position error
                                    A_nonlin @ self.KalmanFiltersState[:, i] +                              # Contribution from velocity error
                                    np.sign(noise_part)*(np.abs(noise_part))**(1 / c) @ np.random.randn(3)  # noise(exploration)
                                   )
            # Force zero altitude error if altitude is known from other sensors
            self.particles[2, i] = 0

            # 2) Linear state update (Kalman filter for each particle)
            A_lin_t = A_lin  # - Qnl'/Qn*A_nonlin  # Optional cross-coupling term
            Ql_t = Ql        # - Qnl'/Qn*Qnl       # Optional cross-coupling term

            # Compute Kalman gain-like term for particle-conditioned update
            N_ = A_nonlin @ self.KalmanFiltersCovariance[:, :, i] @ A_nonlin.T + Qn
            L_ = A_lin_t  @ self.KalmanFiltersCovariance[:, :, i] @ A_nonlin.T @ np.linalg.inv(N_)
            Z_ = self.particles[:, i] - f_nonlin @ particle_current  # Innovation for this particle

            # Update each particle's linear KF state (velocity, orientation, biases)
            self.KalmanFiltersState[:, i] = (
                                            A_lin_t @ self.KalmanFiltersState[:, i]              +  # Predicted linear state
                                            L_ @ (Z_ - A_nonlin @ self.KalmanFiltersState[:, i]) +  # Correction from particle
                                            f_lin @ particle_current
                                            )

            # Zero out known states (if velocity is measured/known from other sensors)
            self.KalmanFiltersState[0:3, i] = 0.0  # Velocity error
                        
            # Zero out rotation error states if orientation is known from other sensors
            self.KalmanFiltersState[3:6, i] = 0.0

            # Update each particle's linear covariance (Riccati-like equation)
            self.KalmanFiltersCovariance[:, :, i] = (
                                                    A_lin_t @ self.KalmanFiltersCovariance[:, :, i] @ A_lin_t.T +
                                                    Ql_t                                                        -
                                                    L_ @ N_ @ L_.T
                                                    )

    def _find_likelihood_particles(self, X_nom, UAVKp, UAVDesc, UAVFrame):
        """
        Find likelihood of each particle via image matching:
          - Build hypothetical positions by adding (INS nominal + position error)
          - Orientation error is assumed small or known => the nominal yaw plus the error is used
          - Compute geometric transformation for non-gimballed camera
          - Then call `self.DataBaseScanner.find_likelihood` for each particle.
        """
        if self.DataBaseScanner is None:
            raise ValueError(
                "No DataBaseScanner object attached (self.DataBaseScanner). "
                "Cannot perform image-based likelihood."
            )
        
        # Hypothetical position of each particle => nominal position + particle error
        pos_hypo =  X_nom[0:3].reshape(-1, 1) + self.particles  # shape (3, N)

        # Hypothetical orientation: nominal quaternion + rotation error from Kalman state
        # Linear error states KalmanFiltersState(4:6) are small rotation angles
        q_dt = exp_quat(self.KalmanFiltersState[3:6, :])  # (4, N) - error quaternions
        qcor = quatmultiply(X_nom[6:10].T, q_dt.T)        # (N,4) - corrected quaternions
        rot_hypo = quat2eul(qcor).reshape(-1,3)           # (N,3) - [yaw, pitch, roll]
        
        # Calculate position offset due to camera rotation (for body-fixed camera)
        if not self.gimballedCamera:
            rotM_hypo               = quat2rotm(qcor)                           # Rotation matrices (N, 3, 3)
            range_fimder_body       = np.array([0, 0, 1])                       # Downward-looking camera vector
            range_finder_world      = rotM_hypo @ range_fimder_body             # Rotated camera vector (N, 3)
            scale                   = abs(X_nom[2]) / range_finder_world[:, 2]  # Scale factor for altitude (N,)
            delta_pos               = range_finder_world * scale.reshape(-1,1)  # Position offset (N, 3)
            print('altitude', abs(X_nom[2]))
            print('euler angles', np.rad2deg(rot_hypo[0,:]))
            print("delta_pos", delta_pos[0,:])
            delta_pos[:,2] = 0 # Set deltaZ to zero (ignore vertical offset)
            
        else:
            delta_pos = np.zeros((self.N, 3))  # No offset for gimballed camera
        
        # Build the hypothetical state array for all particles
        X_hypo = pos_hypo.T  # shape (N, 3)
        # Apply position correction for camera rotation
        PartXYZ = X_hypo[:, 0:3] + delta_pos
        yaw = rot_hypo[:,0]  # Extract yaw angle for each particle

        # Call database scanner to compute likelihood via feature matching
        # Returns the frame of the most likely particle and match counts for all particles
        self.FramemostLikelihoodPart, numMatchedFeaturePart = self.DataBaseScanner.find_likelihood(UAVKp, UAVDesc, np.atleast_2d(PartXYZ), yaw)
        
        # Convert match counts to likelihood values using logistic function
        self.likelihood = self._likelihood_func(numMatchedFeaturePart)
        
    def _update_weights(self):
        """
        Particle Filter measurement update on weights:
          weights = weights * likelihood
          then normalize to sum to 1
        """
        # Bayesian update: multiply prior weights by newly computed likelihood
        w_new = self.weights * self.likelihood

        # Avoid zero-division or underflow
        w_new += 1e-300
        w_new /= np.sum(w_new)  # Normalize to form valid probability distribution

        self.weights = w_new

    def _estimate(self, closedLoop, predPerclosedLoop):
        """
        Compute the weighted mean and covariance of the full MPF error-state 
        (3D nonlinear + 12D linear = 15D total).
        Optionally apply closed-loop correction by resetting error states to zero.
        """
        # Nonlinear states: shape (3, N)  (particle positions)
        xn = self.particles
        w  = self.weights
        w_sum = np.sum(w)

        # Weighted mean of nonlinear states (3,) - expected position error
        xn_est = np.sum(xn * w[np.newaxis, :], axis=1) / w_sum

        # Weighted covariance for the 3D position error (diagonal approximation)
        diff_n = xn - xn_est.reshape(-1, 1)
        Pn_est = np.sum((diff_n**2) * w[np.newaxis, :], axis=1) / w_sum
        Pn_est_mat = np.diag(Pn_est)

        # Linear states: shape (12, N) - velocity, orientation, biases
        xl = self.KalmanFiltersState
        xl3d = xl.reshape(self.n_lin, 1, self.N)  # Shape: (12, 1, N)
        xl_est = np.sum(xl * self.weights, axis=1, keepdims=True) / np.sum(self.weights)  # Shape: (12, 1)
        
        # Weighted covariance for linear part: includes particle spread + individual KF uncertainties
        diff_l = xl3d - xl_est[:, :, np.newaxis] # Shape: (12, 1, N)
        Xl_expected = diff_l * diff_l.transpose(1, 0, 2)  # Outer product
        
        weights_reshaped = self.weights.reshape(1, 1, self.N)  # Shape: (1, 1, N)
        Pl_est = np.sum((self.KalmanFiltersCovariance + Xl_expected) * weights_reshaped, axis=2) / np.sum(self.weights)  # Shape: (12, 12)

        # Combine into full 15D error-state estimate
        self.X = np.hstack([xn_est, xl_est.reshape(-1)])

        # Combine the blocks into a 15x15 covariance matrix
        # [ Pn_est_mat,    0
        #        0,     Pl_est ]
        self.P = np.block([
            [Pn_est_mat,                             np.zeros((self.n_nonlin, self.n_lin))],
            [np.zeros((self.n_lin, self.n_nonlin)),  Pl_est]
        ])
        
        # Closed-loop correction: reset error states after applying correction to nominal state
        if closedLoop and (self.predCount_bofore_closedLoop == predPerclosedLoop):
            self.particles          = self.particles - xn_est.reshape(-1, 1)  # Re-center particles around zero
            self.KalmanFiltersState = self.KalmanFiltersState - xl_est        # Reset linear errors to zero
            
            self.predCount_bofore_closedLoop = 0

        self.predCount_bofore_closedLoop += 1

    def _resample(self):
        """
        Systematic resampling if effective N < N/2.
        Prevents particle degeneracy by duplicating high-weight particles
        and discarding low-weight ones.
        """
        n_eff = self._neff()
        if n_eff < self.N / 2:  # Trigger resampling when particle set becomes degenerate
        # if False:
            # Systematic resampling algorithm (low-variance sampling)
            indices = self._resample_systematic()
            
            # Optional: Trigger adaptive KLD resampling for dynamic particle count
            if self.KLDsamplingFlag:
                np.random.shuffle(indices)  # Randomize order for KLD sampling
                indices = self.KLDsampling(indices)

            # Resample particles and their associated Kalman states
            self.particles               = self.particles[:, indices]
            self.KalmanFiltersState      = self.KalmanFiltersState[:, indices]
            self.KalmanFiltersCovariance = self.KalmanFiltersCovariance[:, :, indices]

            # Reset weights uniformly after resampling
            self.weights = np.ones(self.N) / self.N

            # Closed-loop reset of the linear states (not active):
            # self.KalmanFiltersState = np.zeros_like(self.KalmanFiltersState)
            print("---------------------------------------")
            print("--------------Resampled----------------")
            print("---------------------------------------")

    def _resample_systematic(self):
        """
        Systematic resampling of particles according to weights.
        Low-variance sampling method that deterministically spreads samples
        across the cumulative weight distribution.
        
        Returns
        -------
        indices : ndarray of shape (N,)
            The new indices of particles to keep (with possible duplicates).
        """
        # Cumulative sum of weights
        cum_sum = np.cumsum(self.weights)
        # The random start (single random number for all samples)
        step = 1.0 / self.N
        T = np.linspace(0, 1 - step, self.N) + np.random.rand() * step
        # Make sure the last element is exactly 1
        T = np.append(T, 1.0)

        indices = np.zeros(self.N, dtype=int)
        i, j = 0, 0
        while i < self.N and j < self.N:
            if T[i] < cum_sum[j]:
                indices[i] = j
                i += 1
            else:
                j += 1
        return indices

    def _neff(self):
        """
        Effective number of particles. 
        Measures particle set degeneracy (how many particles effectively contribute).
        If n_eff < N/2, the particle set is considered degenerate and needs resampling.
        """
        return 1.0 / np.sum(self.weights**2)
    
    def _likelihood_func(self,numMatchedFeaturePart):
        """
        Calculate likelihood value of each particle based on number of matched features.
        Uses logistic function to convert match counts to likelihood values.
        
        Parameters:
        v : float
            Hyper parameter of likelihood function. Larger values create sharper distinctions,
            eliminating more particles even with relatively high match counts.
        numMatchedFeaturePart : array-like
            Number of matched features for each particle.
            
        Returns:
        likelihood : ndarray
            Likelihood value for each particle (range 0-1).
        """
        
        v = self.v 

        # Skip likelihood update if maximum matches are too low (insufficient information)
        if np.max(numMatchedFeaturePart) <= 100:
        # if False:
            # self._resetDistribution()
            print(f"Skipping measurement update due to insufficient number of matches")
            return  np.ones(self.N)  # Return uniform likelihood (no information)
            
        else:
            numMatchedFeaturePart = np.array(numMatchedFeaturePart) + 1e-5 # Force to numpy array and add small epsilon for numerical stability
            
            # Statistics for debugging
            mean = np.mean(numMatchedFeaturePart)
            min = np.min(numMatchedFeaturePart)
            max = np.max(numMatchedFeaturePart)
            
            # Normalize the match counts with a maximum expected match count
            max_nMatch = 300
            numMatchedFeaturePart = numMatchedFeaturePart / max_nMatch
            
            # Logistic function with power transformation for likelihood shaping
            # Formula: sigmoid(10*(x-0.5))^(1/v) / sigmoid(-5)^(1/v)
            # This creates S-shaped likelihood curve centered at 0.5 (150 matches)
            likelihood = (1 / (1 + np.exp(-10 * (numMatchedFeaturePart - 0.5))) ** (1 / v)) / (1 / (1 + np.exp(-5)) ** (1 / v))
            
            # Statistics for monitoring likelihood distribution
            mean_l = np.mean(likelihood)
            min_l = np.min(likelihood)
            max_l = np.max(likelihood)
            
            print(f"mean_l: {mean_l}  mean: {mean}")
            print(f"min_l: {min_l},  min: {min}")
            print(f"max_l: {max_l},  max: {max}")
            
            return likelihood
            # return numMatchedFeaturePart
        

            # numMatchedFeaturePart = np.array(numMatchedFeaturePart) + 1e-5 # Force to be numpy array and add small number for preventing division by zero 
            # numMatchedFeaturePart = numMatchedFeaturePart / max(numMatchedFeaturePart) # Normalize number of matched point to [0,1]
            # return (1 / (1 + np.exp(-10 * (numMatchedFeaturePart - 0.5))) ** (1 / v)) / (1 / (1 + np.exp(-5)) ** (1 / v))


    def KLDsampling(self, indices):
        """
        Adaptive KLD sampling of *resampled* indices.
        Dynamically determines the required number of particles based on
        the complexity of the posterior distribution (measured by occupied bins).
        
        Args:
            indices (array-like of int): initial list of particle-indices to draw from,
                                        typically sorted by weight descending.
        Returns:
            new_indices (List[int]): adaptively chosen subset (length M) of indices.
        """
        new_indices = []
        bins = set()           # set of occupied bins (as tuples) - tracks posterior complexity
        part_count = 0         # how many particles we've drawn so far
        N_upt = 1              # how many we *should* draw (updates as bins fill)
        k = 0                  # number of occupied bins

        # get KLD parameters
        N       = self.N
        nMin    = self.KLDparam['nMin']   # Minimum particles regardless of KLD
        nMax    = self.KLDparam['nMax']   # Maximum particles to prevent explosion
        binSize = self.KLDparam['binSize'] # Spatial resolution for binning
        epsilon = self.KLDparam['epsilon'] # KLD error bound
        delta   = self.KLDparam['delta']   # Confidence parameter

        while (((part_count < N_upt) and (part_count < nMax)) or (part_count < nMin)):

            # 1) Pick a particle index (cycle through indices, then random if exhausted)
            if part_count <= N-1:
                p_idx = indices[part_count]
            else:
                p_idx = np.random.choice(indices)

            # 2) Bin the particle's position (first two dimensions only)
            p = self.particles[0:2, p_idx]              # shape (2,)
            b = tuple(np.floor(p / binSize).astype(int))

            # 3) If this bin is new, update k and recompute required particle count
            if b not in bins:
                bins.add(b)
                k = len(bins)
                # Compute required particles using Wilson–Hilferty chi-squared approximation
                n_req = self.KLDcomputeRequiredParticleCount(k, epsilon, delta)
                N_upt = min(n_req, nMax)

            # 4) Accept this sample
            new_indices.append(p_idx)
            part_count += 1


        self.N  = len(new_indices)
        print(f'Adaptive resampled {self.N} particles (k = {k} bins occupied)\n')

        return new_indices
    
    def KLDcomputeRequiredParticleCount(self, k, epsilon, delta):
        """
        Compute the required number of particles for KLD-sampling using
        the Wilson–Hilferty–transformed chi-squared approximation:

            n = ceil( ((k-1)/(2*ε)) * [1 - 2/(9(k-1)) + sqrt(2/(9(k-1))) * z]^3 )

        where z = norm.ppf(1 - delta).
        
        Parameters:
        k : int
            Number of occupied bins (measure of posterior complexity)
        epsilon : float
            Maximum allowed KL divergence between true and approximate distribution
        delta : float
            Confidence level (1-delta is the confidence)
            
        Returns:
        n : int
            Required number of particles
        """
        if k <= 1:
            return 2

        # (1-δ)-quantile of standard normal
        z = norm.ppf(1 - delta)

        a = 1 - 2.0 / (9 * (k - 1))
        b = np.sqrt(2.0 / (9 * (k - 1))) * z
        factor = (a + b) ** 3

        n = ceil(((k - 1) / (2 * epsilon)) * factor)
        return n
    
    def _resetDistribution(self):
        """
        Reset particle distribution to initial state.
        Used when measurements are unreliable or ambiguous.
        """
        self._mpf_initialize(self.mu_part, self.std_part, None, self.cov_kalman)