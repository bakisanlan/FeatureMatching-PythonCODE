# Brief: Aerial Image Model module for managing satellite/aerial imagery databases.
#        Handles large-scale feature extraction from high-resolution maps using patch-based processing.
#        Supports pre-computed feature caching for improved runtime performance.
#        Provides coordinate system transformations and image slicing utilities.

import os
import cv2
import numpy as np
import matplotlib.pyplot as plt
from LightGlue.lightglue import SuperPoint,LightGlue, SIFT
from LightGlue.lightglue.utils import numpy_image_to_torch
import torch
import pickle
from utils import drawKeypoints
torch.set_grad_enabled(False)

def keypoints_to_list(kps):
    """
    Convert a list of OpenCV keypoints to a list of tuples for serialization.
    Necessary for saving cv2.KeyPoint objects to disk (pickle format).
    
    Parameters:
    - kps: List of cv2.KeyPoint objects
    
    Returns:
    - List of tuples containing keypoint attributes (position, size, angle, response, octave, class_id)
    """
    return [(
        kp.pt, kp.size, kp.angle, kp.response, kp.octave, kp.class_id
    ) for kp in kps]

def list_to_keypoints(dataset):
    """
    Convert serialized keypoint data back to cv2.KeyPoint objects.
    Used when loading pre-computed ORB features from disk.
    
    Parameters:
    - dataset: List of tuples containing keypoint attributes
    
    Returns:
    - List of cv2.KeyPoint objects
    """
    return [cv2.KeyPoint(x = data[0][0], y = data[0][1], size=data[1], angle=data[2],
                         response=data[3], octave=data[4], class_id=data[5])
            for data in dataset]


class AerialImageModel:
    """
    Python equivalent of the MATLAB AerialImageModel class.

    Manages a Satellite/Aerial Image for terrain scan and matching tasks.
    
    Key responsibilities:
    - Load high-resolution satellite imagery for specific geographic areas
    - Extract and manage dense feature sets from the entire map
    - Provide efficient access to image patches and their features
    - Handle coordinate transformations between NED and pixel frames
    - Support both online feature extraction and offline pre-computed features
    
    The class uses patch-based processing to handle large images that don't fit in GPU memory.
    """

    def __init__(self, area, FeatureDM = None, preFeatureFlag = 1, crop_size = 256):
        """
        Constructor. Loads the corresponding satellite image file
        based on the 'area' parameter and initializes feature database.
        
        Parameters:
        - area: Geographic area identifier (e.g., "ITU", "unity_fl1")
        - FeatureDM: Feature Detector/Matcher object for keypoint extraction
        - preFeatureFlag: If 1, load pre-computed features from disk; if 0, extract features online
        - crop_size: Size of image patches for feature extraction (reduces GPU memory usage)
        """
        # Map properties
        self.mapDim          = None      # Database image dimensions (height, width)
        self.crop_size       = crop_size # Patch size for feature extraction
        self.I               = None      # RGB satellite image
        self.mp              = None      # Meters per pixel (map scale)
        self.leftupperNED    = None      # NED coordinates of upper-left corner (origin for coordinate transforms)
        
        # Feature database
        self.featuresBase    = None      # Descriptors for all map features
        self.keypointBase    = None      # Keypoint objects (cv2.KeyPoint or torch tensor)
        self.keypointBase_np = None      # Keypoint coordinates as numpy array (Nx2)
        self.preFeatureFlag  = preFeatureFlag
        
        # Initialize the feature detector and matcher
        self.FeatureDM = FeatureDM

        # Load data depending on the geographic area
        if area.lower() == 'unity_fl1':
            # Unity simulation environment configuration
            self.leftupperNED = np.array([10000,-10000])
            self.mp = 5  # 5 meters per pixel
            script_dir = os.path.dirname(os.path.abspath(__file__))
            data_path = os.path.join(script_dir, 'data', 'OrtoMap.png')
            self.loadData(data_path)
            
        elif area.lower() == 'itu':
            # Istanbul Technical University campus area
            self.nfeatures = 200000  # Target number of features to extract
            # Map scale calibration (distance / image_width_in_pixels)
            # self.mp = 725 / 4320   # For itu_map_square.jpg
            self.mp  = 881 / 4320    # For itusat.jpg (881 meters across 4320 pixels)
            
            # Define NED origin at center of image for symmetric coordinates
            # Center of image corresponds to [0, 0] in NED frame
            # Upper-left corner LLA: [41.108116, 29.018083]
            self.leftupperNED = np.array([self.mp*4320*0.5, -self.mp*4320*0.5, 0])
            # Alternative: self.leftupperNED = np.array([0, 0, 0])  # Origin at upper-left
            
            script_dir = os.path.dirname(os.path.abspath(__file__))
            data_path = os.path.join(script_dir, 'data', 'itu_sat.jpg')
            self.loadData(data_path)

        else:
            raise ValueError("Enter a valid area name (e.g. 'ITU').")
        
    def loadData(self, filename):
        """
        Load satellite image and extract/load features for the entire map.
        Supports both pre-computed feature loading and online extraction.
        
        For large maps, features are extracted using a sliding window approach
        to avoid GPU memory limitations.
        
        Parameters:
        - filename: Path to the satellite image file
        """
        # Read the satellite image in both RGB and grayscale formats
        self.I     = cv2.imread(filename)
        self.I     = cv2.cvtColor(self.I, cv2.COLOR_BGR2RGB)  # OpenCV uses BGR, convert to RGB

        self.Igray = cv2.imread(filename, cv2.IMREAD_GRAYSCALE)

        if self.I is None:
            raise IOError(f"Could not read image file: {filename}")

        self.mapDim = self.Igray.shape[:2]  # Store image dimensions (height, width)
            
        # Option 1: Load pre-extracted features from disk (much faster for repeated runs)
        if self.preFeatureFlag == 1:
            # Feature storage path depends on detector type and extraction parameters
            limit = 1024  # Max keypoints per patch
            crop  = 350   # Patch size parameter
            # Alternative configuration:
            # limit = 2048
            # crop  = 256
            
            # Load descriptors
            with open('data/feature_map/'+str(self.FeatureDM.detector_type) + '/' + str(crop) +'/'+str(limit)+'/descriptors.pkl', 'rb') as f:
                descriptors = pickle.load(f)  

            # Load keypoints
            with open('data/feature_map/'+str(self.FeatureDM.detector_type) + '/' + str(crop) +'/'+str(limit)+'/keypoints.pkl', 'rb') as f:
                keypoints = pickle.load(f)  
                # ORB keypoints need conversion from serialized format back to cv2.KeyPoint objects
                if self.FeatureDM.detector_type == 'ORB':
                    keypoints = list_to_keypoints(keypoints)

            # Load keypoint coordinates (always stored as numpy array for efficiency)
            with open('data/feature_map/'+str(self.FeatureDM.detector_type) + '/' + str(crop) +'/'+str(limit)+'/keypoints_np.pkl', 'rb') as f:
                keypoints_np = pickle.load(f)                  
                
        # Option 2: Extract features online using patch-based processing
        else:
           keypoints, descriptors, keypoints_np = self.detectDBMAPFeatures(self.I, crop_size = self.crop_size)
        
        # Store features in class attributes for quick access
        self.featuresBase = descriptors
        self.keypointBase = keypoints
        self.keypointBase_np = keypoints_np
        print(f'Satellite Image Map Loaded with ' + str(keypoints_np.shape[0]) + ' features')

    def slice(self, xmin, ymin, width, height, grayFlag = 0):
        """
        Extract a rectangular patch from the satellite image (analogous to MATLAB's imcrop).
        
        Note on coordinate conventions:
        - MATLAB: imcrop(I, [xmin, ymin, width, height]) where x=columns, y=rows
        - NumPy: indexing is [row, col], so xmin is the column and ymin is the row
        
        Parameters:
        - xmin: Left edge (column index)
        - ymin: Top edge (row index)
        - width: Patch width in pixels (number of columns)
        - height: Patch height in pixels (number of rows)
        - grayFlag: If 0, return RGB patch; if 1, return grayscale patch
        
        Returns:
        - Icropped: Extracted image patch
        """
        x_end = xmin + width
        y_end = ymin + height

        # Clip to image boundaries to prevent out-of-bounds access
        y_end = min(y_end, self.mapDim[0])
        x_end = min(x_end, self.mapDim[1])

        # Crop the image using NumPy slicing
        # self.I has shape (rows, cols, channels)
        if grayFlag == 0:
            Icropped = self.I[ymin:y_end, xmin:x_end]
        else:
            Icropped = self.Igray[ymin:y_end, xmin:x_end]

        return Icropped

    def visualizeBaseAerialImage(self):
        """
        Display the entire satellite image in a matplotlib figure.
        Useful for verifying correct image loading and orientation.
        """
        plt.figure()
        img = self.I[...,::-1]  # Matplotlib expects RGB, convert from internal RGB storage
        plt.imshow(img)
        plt.title('Base Aerial Image')
        plt.axis('off')
        plt.show()

    def visualizeSlicedAerialImage(self, xmin, ymin, width, height):
        """
        Visualize a specific patch/region of the satellite image.
        Useful for debugging coordinate transformations and patch extraction.
        
        Parameters:
        - xmin, ymin: Upper-left corner coordinates
        - width, height: Patch dimensions
        """
        Icropped = self.slice(xmin, ymin, width, height)
        img = Icropped[...,::-1]
        plt.figure()
        plt.imshow(img)
        plt.title('Sliced Aerial Image')
        plt.axis('off')
        plt.show()

    def visualizeSlicedGrayAerialImage(self, xmin, ymin, width, height):
        """
        Visualize a grayscale patch from the satellite image.
        
        Parameters:
        - xmin, ymin: Upper-left corner coordinates
        - width, height: Patch dimensions
        """
        Icropped = self.slice(xmin, ymin, width, height, grayFlag = 1)
        plt.figure()
        plt.imshow(Icropped, cmap='gray')
        plt.title('Sliced Gray Aerial Image')
        plt.axis('off')
        plt.show()
        
    def visualizeFeaturesAerialImage(self):
        """
        Visualize all detected features overlaid on the satellite image.
        Shows the spatial distribution and density of extracted keypoints.
        Warning: May be slow for large feature sets (>100k features).
        """
        featuresIMG = drawKeypoints(self.I, self.keypointBase_np)
        plt.figure()
        plt.imshow(featuresIMG)
        plt.title('Detected Features of Aerial Image Database')
        plt.axis('off')
        plt.show()
        
    def detectDBMAPFeatures(self, I, crop_size = 256):
        """
        Extract features from the entire satellite image using patch-based processing.
        
        Strategy:
        - Divide large image into overlapping patches (crop_size x crop_size)
        - Extract features from each patch independently (avoids GPU memory overflow)
        - Aggregate features across all patches with coordinate adjustments
        - Handle boundary patches with different sizes
        
        This approach enables feature extraction from very large satellite images
        (e.g., 10000x10000 pixels) that don't fit in GPU memory.
        
        Parameters:
        - I: Input satellite image (RGB or grayscale depending on detector)
        - crop_size: Size of square patches for processing
        
        Returns:
        - keypoints: Keypoint objects (detector-specific format)
        - descriptors: Feature descriptors (detector-specific format)
        - keypoints_np: Nx2 array of keypoint coordinates in image frame
        """
        
        # Initialize detector based on type
        if self.FeatureDM.detector_type == 'SP':
            # SuperPoint: Deep learning detector, requires GPU
            device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
            SP = SuperPoint(max_num_keypoints=2048, remove_borders=1).eval().to(device)

        elif self.FeatureDM.detector_type == 'ORB':
            # ORB: Traditional detector, works on CPU, requires grayscale input
            ORB = cv2.ORB_create(nfeatures=10000, edgeThreshold=3, patchSize=3, nlevels=8)
            I = cv2.cvtColor(I, cv2.COLOR_BGR2GRAY)
            # Add channel dimension for consistent indexing in loop
            I = np.expand_dims(I, axis=-1)

        # Calculate patch grid dimensions
        mapDim = I.shape
        h, w = mapDim[0:2]
        step_x = w // crop_size  # Number of complete patches horizontally
        step_y = h // crop_size  # Number of complete patches vertically

        rem_x = w % crop_size  # Remaining pixels horizontally (boundary patch)
        rem_y = h % crop_size  # Remaining pixels vertically (boundary patch)

        # Iterate through patch grid (row by row)
        for i in range(step_y+1):
            print(f'{i}/{step_y} Satellite Image Map patch is being processed...')
            for j in range(step_x+1):
                
                # Handle boundary cases: extract patches of varying sizes
                if j == step_x:
                    # Right boundary: narrower patch
                    cropped = I[i*crop_size: (i+1)*crop_size, j*crop_size: j*crop_size + rem_x,:]
                    
                elif i == step_y:
                    # Bottom boundary: shorter patch
                    cropped = I[i*crop_size: i*crop_size + rem_y, j*crop_size: (j+1)*crop_size,:]
                    
                elif j == step_x and i == step_y:
                    # Bottom-right corner: both narrower and shorter
                    cropped = I[i*crop_size: i*crop_size + rem_y, j*crop_size: j*crop_size + rem_x,:]
                    
                else:
                    # Interior patch: full crop_size x crop_size
                    cropped = I[i*crop_size: (i+1)*crop_size, j*crop_size:(j+1)*crop_size,:]
                    
                # Extract features from current patch
                if self.FeatureDM.detector_type == 'SP':
                    # SuperPoint extraction
                    feat = SP.extract(numpy_image_to_torch(cropped).to(device))
                    
                    # Adjust keypoint coordinates to global image frame
                    # Add patch offset: (j*crop_size, i*crop_size)
                    feat['keypoints'] = (feat['keypoints'].cpu().numpy().squeeze() + np.array([j*crop_size, i*crop_size])).astype(np.float32)
                    feat['keypoint_scores'] = feat['keypoint_scores'].cpu().numpy().squeeze().astype(np.float32)
                    feat['descriptors'] = feat['descriptors'].cpu().numpy().squeeze().astype(np.float32)
                    
                    # Aggregate features across patches
                    if 'all_keypoints' not in locals():
                        # First patch: initialize accumulators
                        all_keypoints       = feat['keypoints']
                        all_keypoint_scores = feat['keypoint_scores']
                        all_descriptors     = feat['descriptors']
                    else:
                        # Subsequent patches: concatenate features
                        all_keypoints        = np.vstack((all_keypoints, feat['keypoints']))
                        all_keypoint_scores  = np.hstack((all_keypoint_scores, feat['keypoint_scores']))
                        all_descriptors      = np.vstack((all_descriptors, feat['descriptors']))
                        
                elif self.FeatureDM.detector_type == 'ORB':
                    # ORB extraction
                    keypoints, descriptors = ORB.detectAndCompute(cropped.squeeze(), None)
                    
                    # Adjust keypoint coordinates to global image frame
                    for keypoint in keypoints:
                        keypoint.pt = (keypoint.pt[0] + j*crop_size, keypoint.pt[1] + i*crop_size)

                    # Aggregate features
                    if 'all_keypoints' not in locals():
                        all_keypoints   = keypoints
                        all_descriptors = descriptors
                    else:
                        # Concatenate keypoint lists and descriptor arrays
                        all_keypoints   = all_keypoints + keypoints
                        all_descriptors = np.vstack((all_descriptors, descriptors))
                        
        # Convert aggregated features to final format
        if self.FeatureDM.detector_type == 'SP':
            # Convert numpy arrays back to torch tensors for LightGlue compatibility
            all_keypoints         = torch.tensor(all_keypoints, device=device).unsqueeze(0)
            all_keypoint_scores   = torch.tensor(all_keypoint_scores, device=device).unsqueeze(0)
            all_descriptors       = torch.tensor(all_descriptors, device=device).unsqueeze(0)
                
            # Package into feature dictionary with metadata
            feat = {'keypoints' : all_keypoints, 'keypoint_scores' : all_keypoint_scores, 
                    'descriptors' : all_descriptors, 
                    'image_size': torch.tensor(np.array([h, w], dtype=np.float32), device=device).unsqueeze(0)}
            
            keypoints, descriptors = feat["keypoints"], feat
            keypoints_np = keypoints.cpu().numpy().squeeze()
            
        elif self.FeatureDM.detector_type == 'ORB':
            # ORB features are already in correct format
            descriptors = all_descriptors
            keypoints = all_keypoints
            # Extract coordinates from cv2.KeyPoint objects
            keypoints_np = np.array([keypoint.pt for keypoint in keypoints], dtype=np.float32)
            
        return keypoints, descriptors, keypoints_np

