# Brief: Feature detection and matching module supporting multiple detector/descriptor types.
#        Provides unified interface for SuperPoint, ORB, and XFEAT feature extractors.
#        Handles both deep learning-based and traditional hand-crafted features.
#        Includes RANSAC-based geometric verification for robust matching.

# import os
import cv2
import numpy as np
import matplotlib.pyplot as plt
from LightGlue.lightglue import SuperPoint,LightGlue, SIFT
from LightGlue.lightglue.utils import rbd,numpy_image_to_torch

import torch
from Timer import Timer
# import pickle
torch.set_grad_enabled(False)

def findInlier(src_points, dst_points, ransacReprojThreshold=5.0):
    """
    Find geometrically consistent matches using RANSAC-based similarity transform estimation.
    Rough Python approximation of MATLAB's 'estgeotform2d(...,"similarity")'.
    Uses OpenCV's estimateAffinePartial2D (similarity = rotation + scale + translation).
    
    This function filters feature matches by fitting a geometric transformation model
    and identifying matches that conform to this model (inliers).
    
    Parameters:
    - src_points: Source keypoint coordinates (Nx2 array, from particle/map)
    - dst_points: Destination keypoint coordinates (Nx2 array, from UAV camera)
    - ransacReprojThreshold: Maximum reprojection error in pixels for RANSAC inliers
    
    Returns:
    - inlier_mask: Boolean array marking geometrically consistent matches (True = inlier)
    """
    if len(src_points) < 3 or len(dst_points) < 3:
        # Not enough points to estimate a geometric transform (minimum 3 for similarity)
        return np.array([], dtype=bool)

    # OpenCV expects points as (x, y) float32 with specific shape
    src_pts = np.array(src_points, dtype=np.float32).reshape(-1, 1, 2)
    dst_pts = np.array(dst_points, dtype=np.float32).reshape(-1, 1, 2)

    # Estimate similarity transform using RANSAC for robustness to outliers
    # estimateAffinePartial2D: 4 DoF (rotation, scale, translation_x, translation_y)
    _, inlier_mask = cv2.estimateAffinePartial2D(src_pts, dst_pts, method=cv2.RANSAC,
                                                 ransacReprojThreshold=ransacReprojThreshold)
    if inlier_mask is None:
        return np.array([], dtype=bool)

    inlier_mask = inlier_mask.ravel().astype(bool)
    return inlier_mask

class FeatureDetectorMatcher:
    """
    Unified interface for feature detection and matching across multiple algorithms.
    
    Supports three detector types:
    1. SuperPoint (SP): Deep learning-based detector with learned descriptors
    2. ORB: Traditional hand-crafted binary descriptor (fast, works on CPU)
    3. XFEAT: Accelerated features with learned detection and description
    
    Each detector has an associated matcher:
    - SuperPoint/XFEAT: LightGlue (learned matcher with attention mechanism)
    - ORB: BFMatcher or FLANN (brute-force or approximate nearest neighbors)
    """
    
    # def __init__(self, detector_opt = {'type' : 'SP', 'params' : {'max_num_keypoints': 2048}},
    #                    matcher_opt  = {'type' : 'LightGlue' ,  'params' : {'depth_confidence' : 0.9, 'width_confidence' : 0.95}}):
    def __init__(self, detector_opt = None,
                       matcher_opt  = None):

        """"
        Initialize the FeatureDetectorMatcher class with specified detector and matcher.
        
        Parameters:
        detector_opt (dict): Options for the feature detector. Should contain 'type' and 'params'.
            - type (str): Type of feature detector ('SP' for SuperPoint, 'ORB', or 'XFEAT').
            - params (dict): Parameters specific to the chosen detector.
            
        matcher_opt (dict): Options for the feature matcher. Should contain 'type' and 'params'.
            - type (str): Type of feature matcher ('LightGlue', 'BFMatcher', 'FLANN Matcher').
            - params (dict): Parameters for the feature matcher.    
            
        Example configurations:
        
        # SuperPoint with LightGlue (recommended for accuracy):
        detector_opt = {'type': 'SP', 'params': {'max_num_keypoints': 2048}}
        matcher_opt = {'type': 'LightGlue', 'params': {'depth_confidence': 0.9, 'width_confidence': 0.95}}
        
        # ORB with BFMatcher (fast, CPU-friendly):
        detector_opt = {'type': 'ORB', 'params': {'nfeatures': 1000, 'nlevels': 8, 'edgeThreshold': 5}}
        matcher_opt = {'type': 'BFMatcher', 'params': {'normType': cv2.NORM_HAMMING, 'crossCheck': True}}
        
        # ORB with FLANN (faster matching for large feature sets):
        FLANN_INDEX_LSH = 6
        index_params = dict(algorithm=FLANN_INDEX_LSH, table_number=6, key_size=12, multi_probe_level=1)
        search_params = dict(checks=50)
        matcher_opt = {'type': 'FLANN Matcher', 'params': {'index_params': index_params, 'search_params': search_params}}
        
        # XFEAT (accelerated features):
        detector_opt = {'type': 'XFEAT', 'params': {'top_k': 1300, 'detection_threshold': 0.05}}
        matcher_opt = {} # Uses built-in LightGlue matcher
        """
        
        # Define the device for PyTorch-based detectors (GPU if available)
        self.device = torch.device("cuda" if torch.cuda.is_available() else "cpu")  # 'mps', 'cpu'
        # self.device = torch.device("cpu")
        print(f"FeatureDetectorMatcher Using device: {self.device}")
        self.detector_type = detector_opt['type']

        # Load the detector and matcher based on the provided options
        if self.detector_type == 'SP':
            # SuperPoint: Deep learning-based keypoint detector with learned descriptors
            # Outputs floating-point descriptors (256-dim) suitable for LightGlue matching
            self.Detector = SuperPoint(**detector_opt['params']).to(self.device)   
            self.Matcher  = LightGlue(**matcher_opt['params']).to(self.device) 
            # self.Matcher.compile(mode='reduce-overhead')  # Optional: PyTorch 2.0+ compilation
            
        elif self.detector_type == 'XFEAT':
            # XFEAT: Accelerated feature extractor optimized for speed
            if 'params' not in detector_opt or detector_opt['params'] is None:
                # Default parameters for XFEAT detector
                detector_opt['params'] = {'top_k': 1400}
                
                # Default parameters for matcher (uses built-in LightGlue)
                matcher_opt = {}
                
                # Load from torch hub (verlab repository)
                self.Detector = torch.hub.load('verlab/accelerated_features', 'XFeat', pretrained = True, **detector_opt['params'])
                self.Matcher  = self.Detector.match_lighterglue  # Built-in matcher method
            
            
        elif self.detector_type == 'ORB':
            # ORB: Traditional hand-crafted binary descriptor (Oriented FAST and Rotated BRIEF)
            # Fast computation, works well on CPU, rotation-invariant
            if 'params' not in detector_opt or detector_opt['params'] is None:
                
                # Default parameters for ORB detector
                detector_opt['params'] = {'nfeatures': 2048, 'nlevels': 8, 'edgeThreshold': 5}
                
                # Default parameters for FLANN-based matcher (faster for large feature sets)
                FLANN_INDEX_LSH = 6  # Locality Sensitive Hashing for binary descriptors
                index_params= dict(algorithm = FLANN_INDEX_LSH,
                                    table_number = 6,      # Number of hash tables
                                    key_size = 12,         # Hash key bit length
                                    multi_probe_level = 1) # Multi-probe level for search
                search_params = dict(checks=50)   # Number of times to traverse tree
                matcher_opt = {'type' : 'FLANN Matcher', 'params' : {'index_params': index_params, 'search_params': search_params}}
                                
            self.Detector = cv2.ORB_create(**detector_opt['params'])
            matcher_opt = {'type' : 'FLANN Matcher', 'params' : {'index_params': index_params, 'search_params': search_params}}
            # self.Matcher  = cv2.BFMatcher(**matcher_opt['params'])
            self.Matcher = cv2.FlannBasedMatcher(matcher_opt['params']['index_params'], matcher_opt['params']['search_params'])
            
            # Alternative: Brute-force matcher (more accurate but slower)
            self.Matcher = cv2.BFMatcher(cv2.NORM_HAMMING, crossCheck=True)

            
        else:
            raise ValueError("Detector type not supported. Choose 'SP' or 'ORB' or 'XFEAT'.")


    def detectFeatures(self, frame):
        """
        Detect keypoints and extract descriptors from a single image frame.
        Adapts to the chosen detector type and returns results in a unified format.
        
        Parameters:
        - frame (numpy.ndarray): Input image (can be RGB or grayscale depending on detector)
        
        Returns:
        - keypoints: Detector-specific keypoint representation
                     (cv2.KeyPoint list for ORB, torch tensor for SP/XFEAT)
        - keypoints_np (numpy.ndarray): Nx2 array of (x, y) keypoint coordinates
        - descriptors: Descriptor representation (numpy array for ORB, dict/tensor for SP/XFEAT)
        """
        
        if self.detector_type == 'ORB':
            # ORB requires grayscale input
            if len(frame.shape) == 3:
                frame = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)

            # Detect keypoints and compute binary descriptors
            keypoints, descriptors = self.Detector.detectAndCompute(frame, None)
            # Extract (x, y) coordinates from cv2.KeyPoint objects
            keypoints_np = np.array([kp.pt for kp in keypoints])
            
        elif self.detector_type == 'SP':
            # SuperPoint operates on RGB images, returns dictionary of features
            feat = self.Detector.extract(numpy_image_to_torch(frame).to(self.device))
            keypoints, descriptors = feat["keypoints"] , feat  # Keep full dict for LightGlue
            keypoints_np = keypoints.cpu().numpy().squeeze()
            
        elif self.detector_type == 'XFEAT':
            feat = self.Detector.detectAndCompute(frame)[0]                # Single-image mode (the method also accepts a batch); no tensor conversion
            feat.update({'image_size': (frame.shape[1], frame.shape[0])})  # add image size info for light glue matcher
            keypoints, descriptors = feat["keypoints"] , feat
            keypoints_np = keypoints.cpu().numpy().squeeze()

            
        return keypoints, keypoints_np, descriptors
    
    def matchFeatures(self,UAVKp,UAVDesc,ParticlesKp,ParticlesDesc,batch_mode = False):
        
        """
        Match features between UAV image and multiple particle hypotheses.
        Performs descriptor matching followed by geometric verification (RANSAC).
        
        This is the core function for likelihood computation in particle filtering:
        - Match UAV features against each particle's features independently
        - Apply geometric consistency check to filter outlier matches
        - Return inlier counts for each particle (used as likelihood measure)
        
        Parameters:
        - UAVKp: UAV image keypoints (Nx2 numpy array)
        - UAVDesc: UAV image descriptors (format depends on detector type)
        - ParticlesKp: List of keypoint arrays, one per particle
        - ParticlesDesc: List of descriptor arrays/dicts, one per particle
        - batch_mode: If True, process all particles in a batch (experimental, not fully implemented)
        
        Returns:
        - inlierIdxList: List of boolean arrays (one per particle)
                        Each boolean array marks geometrically consistent matches
        """
        
        # Placeholder for per-particle inlier results
        inlierIdxList = []
        
        # Batch mode for LightGlue Feature Matching (experimental)
        # Incomplete implementation (not used): processes multiple particles in one batch
        if batch_mode:
            
            # Concatenate features from all particles into single batch
            # This allows parallel processing on GPU but is more complex
            UAV_feat_list  = UAVDesc
            part_feat_list = ParticlesDesc[1]
            for i in range(len(ParticlesDesc)):
                # Concatenate along batch dimension
                for key in part_feat_list.keys():
                    UAV_feat_list[key]  = torch.cat([UAV_feat_list[key] , UAVDesc[key]]    , dim=0)
                    part_feat_list[key] = torch.cat([part_feat_list[key], ParticlesDesc[i][key]], dim=0)
                    
            with torch.inference_mode():
                matches_list = self.Matcher({'image0': UAV_feat_list, 'image1': part_feat_list})        
                
            index_pairs_list = [matches["matches"].cpu().numpy() for matches in matches_list]
            
            # Loop through each particle and find inliers using RANSAC
            for i in range(len(ParticlesDesc)):
                
                src_pts = ParticlesKp[i][index_pairs_list[i][:,1]]
                dst_pts = UAVKp[index_pairs_list[i][:,0]]

                # Geometric verification to filter outlier matches
                inliers = findInlier(src_pts, dst_pts)

                # Append inliers to the list
                inlierIdxList.append(inliers)
                
            return inlierIdxList
        
        # Sequential mode: Process each particle independently (standard approach)
        else:
            
            # Loop through each particle and perform matching
            for PartDesc, PartKp in zip(ParticlesDesc, ParticlesKp):
                
                # Handle edge case: missing descriptors
                if UAVDesc is None or PartDesc is None:
                    inlierIdxList.append(np.empty((0, 2), dtype=int))
                    continue
                
                # Match features using the detector-specific matcher
                if self.detector_type == 'ORB':
                    # ORB uses binary descriptors with Hamming distance
                    # Option 1: k-NN matching with ratio test (Lowe's ratio test)
                    # matches = self.Matcher.knnMatch(UAVDesc, PartDesc, k=2)
                    # index_pairs = np.array([
                    #     [m.queryIdx, m.trainIdx]
                    #     for pair in matches if len(pair) == 2
                    #     for m, n in [pair] if m.distance < 0.95 * n.distance
                    # ], dtype=int)
                    
                    # Option 2: Direct matching with cross-check (simpler, faster)
                    try:
                        matches = self.Matcher.match(UAVDesc, PartDesc)
                        # Convert DMatch objects to Nx2 index array
                        index_pairs = np.array([[m.queryIdx, m.trainIdx] for m in matches], dtype=int)
                    
                    except:
                        # Handle empty match case
                        index_pairs = np.empty((0, 2), dtype=int)
                    
                    
                elif self.detector_type == 'SP':
                    # SuperPoint with LightGlue: learned attention-based matching
                    try: 
                        matches = self.Matcher({"image0": UAVDesc, "image1": PartDesc})
                        _, _, matches = [rbd(x) for x in [UAVDesc, PartDesc, matches]]  # Remove batch dimension
                        index_pairs = matches["matches"].cpu().numpy()
                    except:
                        index_pairs = np.empty((0, 2), dtype=int)
                        
                elif self.detector_type == 'XFEAT':
                    # XFEAT with built-in LightGlue matcher
                    # Returns numpy array of match indices directly
                    _, _, matches = self.Matcher(UAVDesc, PartDesc)
                    index_pairs = matches
                    # except:
                    #     index_pairs = np.empty((0, 2), dtype=int)

                # Check if there are any matches to verify
                if index_pairs.shape[0] == 0:
                    inlierIdxList.append(np.empty((0, 2), dtype=int))
                    continue
                
                # Extract matched keypoint coordinates
                src_pts = PartKp[index_pairs[:,1]]  # Particle keypoints
                dst_pts = UAVKp[index_pairs[:,0]]   # UAV keypoints

                # Geometric verification using RANSAC to find consistent matches
                inliers= findInlier(src_pts, dst_pts)
                inlierIdxList.append(inliers)
                    
            return inlierIdxList
        
    def MaskFeatures(self, featuresBase, keypointBase_np, image_size, mask, maxKP = None, LocalKp = None):
        """
        Filter features based on a spatial mask (e.g., rectangular region of interest).
        Adapts to different feature representation formats (ORB, SuperPoint, XFEAT).
        
        This function is crucial for efficient particle filtering through computational savings:
        - Reduces feature set to only those visible in particle's hypothetical view
        - Optionally transforms keypoints to particle's local coordinate frame
        - Can limit number of features (maxKP) for batch processing
        
        Parameters:
        - featuresBase: Full feature set of satellite map (format depends on detector)
        - keypointBase_np: Nx2 array of all keypoint coordinates of satellite map
        - image_size: (width, height) of the target view/patch
        - mask: Boolean array indicating which features to keep
        - maxKP: Optional maximum number of keypoints to retain (random sampling if exceeded)
        - LocalKp: Optional local keypoint coordinates for coordinate transformation
        
        Returns:
        - maskedKeypoints_np: Filtered keypoint coordinates (Mx2 array, M <= N)
        - maskedDescriptors: Corresponding filtered descriptors (format depends on detector)
        """
        
        if self.detector_type == 'ORB':
            # ORB: Simple numpy array indexing for binary descriptors
            maskedDescriptors    = featuresBase[mask]
            maskedKeypoints_np   = keypointBase_np[mask]
            
            # Transform to local coordinate frame if provided
            if LocalKp is not None:
                # Shift from particle-centered to upper-left origin
                maskedLocalKp = LocalKp[mask]  + np.array([ image_size[0] // 2, image_size[1] // 2])
                                
            # Optional: Limit number of features by random sampling
            if maxKP is not None:
                n_kp = maskedDescriptors.shape[0]
                n_discards = n_kp - maxKP
                if n_discards > 0:
                    perm = np.random.permutation(n_kp)  
                    keep_idx = perm[n_discards:]  # Keep last maxKP elements
                    maskedDescriptors = maskedDescriptors[keep_idx,:]
                    
                    if LocalKp is not None:
                        maskedLocalKp = maskedLocalKp[keep_idx,:]
                        
                
        elif self.detector_type == 'SP':
            # SuperPoint: Features stored as PyTorch tensors in dictionary
            # Must mask each component separately and maintain tensor format
            keypoints, keypoint_scores, descriptors = featuresBase["keypoints"][:,mask,:] , \
                                                      featuresBase["keypoint_scores"][:,mask], \
                                                      featuresBase["descriptors"][:,mask,:]
            # Convert image size to torch tensor for consistency
            image_size_tensor = torch.from_numpy(np.array([image_size[0],image_size[1]])[np.newaxis, : ]).to(self.device)
            
            # Convert global keypoints to local coordinate frame if requested
            if LocalKp is not None:
                maskedLocalKp = LocalKp[mask] + np.array([ image_size[0] // 2, image_size[1] // 2])
                keypoints = torch.from_numpy(maskedLocalKp.astype(np.float32)[np.newaxis, :, :]).to(self.device)

            # Reconstruct feature dictionary for LightGlue compatibility
            maskedDescriptors = {"keypoints"   : keypoints,    "keypoint_scores" : keypoint_scores,
                                 "descriptors" : descriptors , "image_size"      : image_size_tensor}
            
            maskedKeypoints_np = keypoints.cpu().numpy().squeeze()

            # Optional: Limit number of features
            if maxKP is not None:
                n_kp = maskedDescriptors["keypoints"].shape[1]
                n_discards = n_kp - maxKP
                if n_discards > 0:
                    perm = np.random.permutation(n_kp)  
                    keep_idx = perm[n_discards:]
                    maskedDescriptors["keypoints"]       = maskedDescriptors["keypoints"][:,keep_idx,:]
                    maskedDescriptors["keypoint_scores"] = maskedDescriptors["keypoint_scores"][:,keep_idx]
                    maskedDescriptors["descriptors"]     = maskedDescriptors["descriptors"][:,keep_idx,:]
                    
                    if LocalKp is not None:
                        maskedLocalKp = maskedLocalKp[keep_idx,:]
                        
        elif self.detector_type == 'XFEAT':   # No batch dimension index: the only difference from the 'SP' branch  
            keypoints, scores, descriptors = featuresBase["keypoints"][mask,:] , \
                                             featuresBase["scores"][mask], \
                                             featuresBase["descriptors"][mask,:]
            image_size = np.array([image_size[0],image_size[1]])

            # Convert global keypoints to local coordinate frame if requested
            if LocalKp is not None:
                maskedLocalKp = LocalKp[mask] + np.array([ image_size[0] // 2, image_size[1] // 2])
                keypoints = torch.from_numpy(maskedLocalKp.astype(np.float32)).to(self.device)

            # Reconstruct feature dictionary
            maskedDescriptors = {"keypoints"   : keypoints,    "scores" : scores,
                                 "descriptors" : descriptors , "image_size"      : image_size}
            
            maskedKeypoints_np = keypoints.cpu().numpy().squeeze()
                
            # Optional: Limit number of features
            if maxKP is not None:
                n_kp = maskedDescriptors["keypoints"].shape[1]
                n_discards = n_kp - maxKP
                if n_discards > 0:
                    perm = np.random.permutation(n_kp)  
                    keep_idx = perm[n_discards:]
                    maskedDescriptors["keypoints"]       = maskedDescriptors["keypoints"][keep_idx,:]
                    maskedDescriptors["scores"]          = maskedDescriptors["scores"][keep_idx]
                    maskedDescriptors["descriptors"]     = maskedDescriptors["descriptors"][keep_idx,:]
                    
                    if LocalKp is not None:
                        maskedLocalKp = maskedLocalKp[keep_idx,:]
            

        return maskedKeypoints_np, maskedDescriptors