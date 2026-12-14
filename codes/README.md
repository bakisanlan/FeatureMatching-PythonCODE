# Environment & Setup Guide (`ImageMatchingPYTHON`)

This guide explains how to set up a Python virtual environment, install all required packages, configure external repositories (`LightGlue`), and prepare the data files needed to run `droneMPF_DEMO.py`.

---

## 1. Prerequisites

* **Python**: 3.9 – 3.11 (recommended for PyTorch and LightGlue compatibility)
* **Git**: Required to clone the `LightGlue` dependency
* **GPU (Recommended)**: NVIDIA CUDA-capable GPU for SuperPoint & LightGlue feature extraction/matching (falls back to CPU if CUDA is unavailable)

---

## 2. Create and Activate a Virtual Environment

Open a terminal in the `ImageMatchingPYTHON` directory:

```powershell
cd path\to\ImageMatchingPYTHON
```

### Option A: Using `venv` (Standard Python)

**Windows (PowerShell):**
```powershell
python -m venv .venv
.\.venv\Scripts\Activate.ps1
```

**Windows (Command Prompt):**
```cmd
python -m venv .venv
.venv\Scripts\activate.bat
```

**Linux / macOS:**
```bash
python3 -m venv .venv
source .venv/bin/activate
```

### Option B: Using `conda`

```bash
conda create -n drone-mpf python=3.10 -y
conda activate drone-mpf
```

---

## 3. Install Python Dependencies

First, upgrade `pip`:

```bash
python -m pip install --upgrade pip
```

### 3.1. Install from `requirements.txt`

Install all required packages using `requirements.txt`:

```bash
pip install -r requirements.txt
```

### 3.2. Check the GPU (CUDA) build of PyTorch

For an NVIDIA GPU, PyTorch must be the CUDA build. Check it:

```bash
python -c "import torch; print(torch.cuda.is_available())"
```

The result must be `True`. If it is `False`, use the commands for your operating system, then do the check again.

**Windows:** `pip install -r requirements.txt` installs the CPU build of PyTorch, so the result is `False`. Remove this build first, then install the CUDA build (for example CUDA 12.1):

```powershell
pip uninstall -y torch torchvision
pip install torch torchvision --index-url https://download.pytorch.org/whl/cu121
```

> **Important:** Do not skip the first command. If a PyTorch build is installed, pip keeps it and does not install the CUDA build.

**Linux:** `pip install -r requirements.txt` usually installs a CUDA build, so the result is usually `True` and no other command is necessary. If it is `False`, check the NVIDIA driver with `nvidia-smi`. If the driver is correct, replace the build:

```bash
pip uninstall -y torch torchvision
pip install torch torchvision --index-url https://download.pytorch.org/whl/cu121
```

---

## 4. Clone and Install `LightGlue`

The codebase imports LightGlue via `from LightGlue.lightglue import ...`, which requires the `LightGlue` repository folder to exist directly inside `ImageMatchingPYTHON/`:

```bash
git clone https://github.com/cvg/LightGlue.git
pip install -e ./LightGlue
```

After cloning, verify that the following directory structure exists:
```text
ImageMatchingPYTHON/
└── LightGlue/
    └── lightglue/
        ├── __init__.py
        ├── superpoint.py
        ├── lightglue.py
        └── ...
```

---

## 5. Required Data Files to Run `droneMPF_DEMO.py`

In addition to the files already tracked in the repository (`data/itu_sat.jpg`, `data/log/winter_flight.csv`, `data/particles_out_map.png`, `data/not_available.jpg`), place the following external dataset files into the `data/` directory before running the demo:

```text
ImageMatchingPYTHON/
└── data/
    ├── itu_sat.jpg                                      # (Included in repo)
    ├── not_available.jpg                                # (Included in repo)
    ├── particles_out_map.png                            # (Included in repo)
    ├── log/
    │   └── winter_flight.csv                            # (Included in repo)
    ├── cyclegan/
    │   └── turbo/
    │       └── frames_generated/
    │           ├── itu_winter_org.npy                   # Required by default (PreProcessedVideoReal)
    │           └── data_itu_fake_sat_16001.npy          # Required by default (PreProcessedVideoFake)
    ├── videos/
    │   └── itu_winter.mp4                               # Required if PreProcessedVideoReal/Fake are set to None
    └── feature_map/
        └── SP/
            └── 350/
                └── 1024/
                    ├── descriptors.pkl                  # Required if preFeatureFlag = True
                    ├── keypoints.pkl                    # Required if preFeatureFlag = True
                    └── keypoints_np.pkl                 # Required if preFeatureFlag = True
```

> **Tip:** If you do not have the pre-extracted feature `.pkl` files under `data/feature_map/SP/350/1024/`, set `preFeatureFlag = False` on line 96 of `initializeSimulation.py` (all settings of `droneMPF_DEMO.py` are in this file) to extract SuperPoint features online directly from `data/itu_sat.jpg`.

---

## 6. Run the Demo

Once the virtual environment is activated and the data files are in place, run:

```bash
python droneMPF_DEMO.py
```

Run the script in the `ImageMatchingPYTHON` folder: the paths in the code are relative to the current folder. After the simulation loop, the script saves the ground-truth states and the estimated states (one row of 16 values for each step) in `data/output/data_GT.npy` and `data/output/data_EST_nogan.npy`. It makes the folder `data/output/` if it does not exist. Each run replaces the files of the last run.

> **Note (CPU only):** the pre-extracted descriptors `data/feature_map/SP/350/1024/descriptors.pkl` contain CUDA tensors. On a computer without a CUDA GPU, loading them stops with "Attempting to deserialize object on a CUDA device". Use a computer with a CUDA GPU, or set `preFeatureFlag = False` (line 96 of `initializeSimulation.py`).
