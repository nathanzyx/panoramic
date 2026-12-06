# Panoramic

**Author**: Nathan Tandory




## Overview

A C++ program that stitches two overlapping images into a panorama using feature matching and RANSAC homography estimation. Either SIFT or ORB can be used for feature detection, and the program prints keypoint, matching, RANSAC, and timing metrics for comparison.

An analysis, experiment results, and discussion are provided in the [report PDF](3240u-report.pdf).




## Requirements

- CMake
- A C++ compiler (GCC, Clang, or MSVC)
- OpenCV 4.4+




## Building & Running

### Windows (MSYS2 UCRT64)

1. From the MSYS2 UCRT64 shell, install the dependencies
    ```bash
    pacman -S mingw-w64-ucrt-x86_64-gcc mingw-w64-ucrt-x86_64-cmake mingw-w64-ucrt-x86_64-ninja mingw-w64-ucrt-x86_64-opencv
    ```

2. Then, from the project root in the same shell, run
    ```bash
    cmake -S . -B build -G Ninja
    cmake --build build
    ./build/panoramic.exe <path/to/image_1> <path/to/image_2> <sift|orb>
    ```




### Linux / MacOS

1. Install OpenCV (e.g. `sudo apt install libopencv-dev` or `brew install opencv`)

2. From the project root:
    ```bash
    cmake -S . -B build
    cmake --build build
    ./build/panoramic <path/to/image_1> <path/to/image_2> <sift|orb>
    ```




## Usage

```
panoramic <path/to/image_1> <path/to/image_2> <sift|orb>
```
The metrics are printed to the terminal, and the resulting panorama is displayed in an OpenCV window. press any key to close the OpenCV window.





## Results

Panoramas produced by SIFT and ORB for each image pair in Experiment 1.

| Test | SIFT | ORB |
|-|-|-|
| E1A | ![E1A SIFT](experiments/E1/E1A/sift.png) | ![E1A ORB](experiments/E1/E1A/orb.png) |
| E1B | ![E1B SIFT](experiments/E1/E1B/sift.png) | ![E1B ORB](experiments/E1/E1B/orb.png) |
| E1C | ![E1C SIFT](experiments/E1/E1C/sift.png) | ![E1C ORB](experiments/E1/E1C/orb.png) |




## Image Sources

The Experiment 1 image pairs are from Xiang et al., *Image Stitching by Line-guided Local Warping with Global Similarity Constraint* (Pattern Recognition, 2018), and are not covered by this repository's license. The repository can be found [here](https://github.com/visionxiang/Image-Stitching-Dataset).

The Experiment 2 panorama is by [v2osk](https://unsplash.com/@v2osk) from Unsplash and can be found [here](https://unsplash.com/photos/snowy-dolomites-peaks-at-golden-hour-P_hTMaVlkzk?utm_source=unsplash&utm_medium=referral&utm_content=creditShareLink).