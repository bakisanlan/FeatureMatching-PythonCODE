# Brief: Database Scanner module for extracting synthetic views from satellite imagery.
#        Extract keypoints/descriptors for particle hypotheses and perform feature matching
#        Supports efficient spatial filtering and rotation-aware keypoint extraction.

import numpy as np
import torch
torch.set_grad_enabled(False)
import cv2
from utils import ned2px, extract_rotated_patch_optimized, drawKeypoints
from Timer import Timer
from LightGlue.lightglue import LightGlue
from LightGlue.lightglue.utils import rbd,numpy_image_to_torch

def estgeotform2d(src_points, dst_points, transform_type="similarity", ransacReprojThreshold=5.0):
    """
    Rough Python approximation of MATLAB's 'estgeotform2d(...,"similarity")'.
    Uses OpenCV's estimateAffinePartial2D to compute inlier matches using RANSAC.
    
    Parameters:
    - src_points: Source points (particle/map features)
    - dst_points: Destination points (UAV camera features)
    - transform_type: Type of geometric transformation (currently only "similarity" supported)
    - ransacReprojThreshold: RANSAC inlier threshold in pixels
    
    Returns:
    - M: 2x3 affine transformation matrix
    - inlier_mask: Boolean array marking inliers
    - status: Placeholder for compatibility (None)
    """
    if len(src_points) < 3 or len(dst_points) < 3:
        # Not enough points to estimate a transform
        return None, np.array([], dtype=bool), None

    # OpenCV expects points as (x, y) float32
    src_pts = np.array(src_points, dtype=np.float32).reshape(-1, 1, 2)
    dst_pts = np.array(dst_points, dtype=np.float32).reshape(-1, 1, 2)

    # For 'similarity', we can use estimateAffinePartial2D (rotation + scale + translation)
    M, inlier_mask = cv2.estimateAffinePartial2D(src_pts, dst_pts, method=cv2.RANSAC,
                                                 ransacReprojThreshold=ransacReprojThreshold)
    if inlier_mask is None:
        return None, np.array([], dtype=bool), None

    inlier_mask = inlier_mask.ravel().astype(bool)
    return M, inlier_mask, None

class DatabaseScanner:
    """
    Python equivalent of the MATLAB DatabaseScanner class.

    This class is used by State Estimators (e.g., PF/MPF) for
    getting measurements (images) of UAV or particles through
    scanning an offline database (satellite image).
    
    Key functionality:
    - Extracts synthetic views from satellite imagery based on hypothetical positions
    - Performs rotation-aware feature filtering for each particle hypothesis
    - Computes feature match counts as likelihood measurements for particle filtering
    - Supports both batch and sequential processing modes
    """

    def __init__(self, FeatureDM = None, snapDim=(400, 400), AIM=None, 
                 showFeatures = False, showFrame = True,
                 batch_mode = True):
        """
        Constructor. Initializes database scanner with feature detector/matcher and aerial image model.
        
        Parameters:
        - FeatureDM:    Feature Detector/Matcher object for keypoint extraction and matching
        - snapDim:      Tuple (width, height) for extracted image patches
        - AIM:          Aerial Image Model containing the satellite map and precomputed features
        - showFeatures: Flag to visualize detected features on frames
        - showFrame:    Flag to enable frame rendering/display
        - batch_mode:   Flag for batch processing of multiple particles (currently under development)
        """
        self.snapDim = snapDim       # Snapped image dimension [W, H]
        self.AIM = AIM               # AerialImageModel-like object (expects .I and .mp, etc.)
        
        # Rotation matrix for NED (North-East-Down) to pixel coordinate transformation
        # 90-degree rotation to align coordinate frames
        self.pxRned =  np.array([
                                [ np.cos(np.pi/2), np.sin(np.pi/2), 0],
                                [-np.sin(np.pi/2), np.cos(np.pi/2), 0],
                                [ 0              , 0              , 1]
                                ])
        self.showFeatures = showFeatures
        self.showFrame = showFrame
        
        # Placeholder image for particles that fall outside map boundaries
        self.outmapFrame = cv2.imread('data/particles_out_map.png')
        self.outmapFrame = cv2.cvtColor(self.outmapFrame, cv2.COLOR_BGR2RGB)
        
        self.batch_mode = batch_mode
        
        # Dictionary to store statistics about most likely particle
        self.partInfo = {'nMostKp': None , 'nMostMatchedKp': None} 

        # Initialize the feature detector and matcher
        self.FeatureDM = FeatureDM

    def find_likelihood(self, UAVKp, UAVDesc, partImgCenterWorldPos, partYaw):
        """
        Compute likelihood measurements for all particles via feature matching.
        This is the main interface called by particle filters during measurement updates.
        
        Algorithm:
        1) Extract features for each particle's hypothetical view (spatial and rotation filtering)
        2) Match UAV camera features with each particle's features
        3) Count inlier matches as likelihood measure
        4) Return match counts and visualization of most likely particle
        
        Parameters:
        - UAVKp: UAV camera keypoints (Nx2 array or feature dict)
        - UAVDesc: UAV camera descriptors (corresponding to UAVKp)
        - partImgCenterWorldPos: NED positions of all particles (Nx3 array)
        - partYaw: Yaw angles for all particles (N-length array, in radians)
        
        Returns:
        - FramemostLikelihoodPart: Image frame of the most likely particle (for visualization)
        - numMatchedFeaturePart: List of match counts for each particle (used as likelihood)
        """
        # Step 1: Extract keypoints and descriptors for all particle hypotheses
        # Performs efficient coarse-to-fine filtering:
        # - First filter: axis-aligned bounding box around all particles
        # - Second filter: rotation-aware filtering per particle
        with Timer('particle kp extraction'):
            ParticlesKp,ParticlesDesc = self.findParticlesKeypointDescriptors(partImgCenterWorldPos,partYaw)

        # Step 2: Match UAV features with each particle's features
        # Returns list of boolean inlier masks (one per particle)
        with Timer('feature match'):
            # inlierIdx = self.FeatureDM.matchFeatures(ParticlesKp[0],ParticlesDesc[0],ParticlesKp,ParticlesDesc,self.batch_mode)
        
            inlierIdx = self.FeatureDM.matchFeatures(UAVKp,UAVDesc,ParticlesKp,ParticlesDesc,self.batch_mode)

        # Step 3: Count matched features for each particle (this becomes the likelihood)
        numMatchedFeaturePart = [np.sum(x) for x in inlierIdx]
        
        # Step 4: Get visualization frame from the most likely particle
        if self.showFrame:
            idx_mostLikelihoodPart               = np.argmax(numMatchedFeaturePart) 
            mostLikelihoodPartCenterWorldPos     = partImgCenterWorldPos[idx_mostLikelihoodPart,:]
            mostlikelihoodPartKp                 = ParticlesKp[idx_mostLikelihoodPart]
            FramemostLikelihoodPart              = self.snapPartImage(mostLikelihoodPartCenterWorldPos,partYaw[idx_mostLikelihoodPart],mostlikelihoodPartKp)

        else:
            FramemostLikelihoodPart = None
        
        # Store statistics for monitoring/debugging
        self.partInfo = {'nMostKp': max([len(x) for x in ParticlesKp]) , 'nMostMatchedKp': max(numMatchedFeaturePart)} 

        print(f"nMostKp: {max([len(x) for x in ParticlesKp])}    nMostMatchedKp: {max(numMatchedFeaturePart)}")

        return FramemostLikelihoodPart, numMatchedFeaturePart
        


    def findParticlesKeypointDescriptors(self,particlesWorldPos,particlesYaw):
        """
        Extract keypoints and descriptors for all particle hypotheses from the satellite map.
        Uses a two-stage filtering approach for efficiency:
        
        Stage 1 (Coarse): Filter features within axis-aligned bounding box around all particles
        Stage 2 (Fine): For each particle, apply rotation-aware rectangular filtering
        
        This avoids redundant feature extraction and enables vectorized operations where possible.
        
        Parameters:
        - particlesWorldPos: NED positions of particles (Nx3 array)
        - particlesYaw: Yaw angles of particles (N-length array, radians)
        
        Returns:
        - ParticlesKeypoints: List of keypoint arrays (one per particle)
        - ParticlesDescriptors: List of descriptor arrays/dicts (one per particle)
        """
        
        # Convert particle positions from NED world frame to pixel coordinates
        particlesPxPos = ned2px(particlesWorldPos,self.AIM.leftupperNED,self.AIM.mp,self.pxRned)

        w, h = self.snapDim
        turn_radius = np.sqrt((w/2)**2 + (h/2)**2)  # Diagonal distance (accounts for rotation)
        N = particlesPxPos.shape[0]

        # Stage 1: Compute axis-aligned bounding box containing all particles
        # Add turn_radius margin to account for particle rotations
        min_x = particlesPxPos[:,0].min() - turn_radius
        max_x = particlesPxPos[:,0].max() + turn_radius
        min_y = particlesPxPos[:,1].min() - turn_radius
        max_y = particlesPxPos[:,1].max() + turn_radius

        # Coarse filtering: select all features within the bounding box
        reduced_mask = (
                        (self.AIM.keypointBase_np[:, 0] <= max_x) & (self.AIM.keypointBase_np[:, 0] >= min_x) &
                        (self.AIM.keypointBase_np[:, 1] <= max_y) & (self.AIM.keypointBase_np[:, 1] >= min_y)
                        )
        
        # Apply coarse mask to database features
        reduced_keypoints_np, reduced_descriptors = self.FeatureDM.MaskFeatures(self.AIM.featuresBase, self.AIM.keypointBase_np, self.snapDim , reduced_mask)        
            
        # Storage for per-particle features
        ParticlesKeypoints      = []
        ParticlesDescriptors    = []

        # Stage 2: Fine filtering - per-particle rotation-aware rectangular bounds
        for i in range(N):
            yaw = particlesYaw[i]  # rad
            
            # Compute rotation matrix for this particle's orientation
            R = np.array([
                [ np.cos(yaw),  np.sin(yaw)],
                [-np.sin(yaw),  np.cos(yaw)]
            ])

            # Transform keypoints to particle-centered coordinate system
            shifted_keypoints = reduced_keypoints_np - particlesPxPos[i,:]

            # Rotate keypoints to align with particle's local frame
            local_keypoints = np.dot(shifted_keypoints, R) 
            
            # Apply rectangular bounds check in rotated frame
            inside_mask = (
                (np.abs(local_keypoints[:, 0]) <= w // 2) &
                (np.abs(local_keypoints[:, 1]) <= h // 2)
            )
            
            # Extract features that fall within this particle's view
            # LocalKp parameter converts keypoints to particle's local coordinate frame
            particle_keypoint, particle_descriptor = self.FeatureDM.MaskFeatures(reduced_descriptors, reduced_keypoints_np, self.snapDim, 
                                                                                 inside_mask, LocalKp = local_keypoints)        

            ParticlesKeypoints.append(particle_keypoint)
            ParticlesDescriptors.append(particle_descriptor)

        # print(f'yaw particle:', np.rad2deg(particlesYaw))

        return ParticlesKeypoints, ParticlesDescriptors

    def snapPartImage(self, partWorldPos, yaw, partLocalKp):
        """
        Extract and rotate an image patch from the satellite map for a single particle.
        Used primarily for visualization of the most likely particle hypothesis.
        
        Parameters:
        - partWorldPos: NED position of the particle (3-element array)
        - yaw: Yaw angle of the particle (radians)
        - partLocalKp: Keypoints in particle's local frame (for feature overlay)
        
        Returns:
        - PartFrame: Extracted and rotated image patch (RGB numpy array)
        """
        
        # Convert particle position from NED to pixel coordinates
        PartPxPos = ned2px(partWorldPos,self.AIM.leftupperNED,self.AIM.mp, self.pxRned).squeeze() # shape 2,

        w, h = self.snapDim
        print(f"Snapped Part View --> Width: {w}, Height: {h}")
        
        # Check if particle is within map boundaries
        # Return placeholder image if particle is outside the map
        if (PartPxPos[0] <= self.AIM.I.shape[1] - w//2) and (PartPxPos[1] <= self.AIM.I.shape[0] - h//2) and \
           (PartPxPos[0] >= w//2) and (PartPxPos[1] >= h//2):
            
            # Extract rotated patch using optimized interpolation
            # This avoids extracting full patch then rotating (which would crop corners)
            PartFrame = extract_rotated_patch_optimized(
                                                        self.AIM.I,
                                                        tuple(PartPxPos),
                                                        tuple(self.snapDim),
                                                        np.rad2deg(yaw)
                                                        )
            
            # Overlay detected keypoints on the frame if visualization is enabled
            if self.showFeatures:
                PartFrame = drawKeypoints(PartFrame, partLocalKp)
        else:
            # Particle is outside map boundaries - return placeholder image
            PartFrame = self.outmapFrame 
                        
        return PartFrame

