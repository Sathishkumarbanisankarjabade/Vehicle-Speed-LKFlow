# Estimate Speed of Vehicles on Highway Using Lucas–Kanade Optical Flow

## Project Overview
This project estimates the speed of vehicles on highways using the **Lucas–Kanade Optical Flow** method. Optical flow represents the apparent motion of objects, surfaces, and edges between consecutive video frames. By analyzing this motion, the system estimates the speed of moving vehicles from a recorded video or a live webcam feed.

---

## Table of Contents
- [Introduction](#introduction)
- [Features](#features)
- [Installation](#installation)
- [Usage](#usage)
- [Flowchart](#flowchart)
- [Contributing](#contributing)
- [License](#license)
- [Contact](#contact)

---

## Introduction
In this project, the **Lucas–Kanade optical flow** technique is used to capture and analyze the motion of vehicles in video frames.

The overall workflow is as follows:

### 1. Capturing Video Frames
The program reads frames either from:
- a pre-recorded video file, or
- a live webcam feed

These frames are used as the input for motion analysis.

### 2. Perspective Transformation
A perspective transformation can be applied to convert the road view into a **bird’s-eye view**. This helps reduce distortion caused by camera angle and makes the vehicle motion easier to analyze.

### 3. Optical Flow Calculation
The Lucas–Kanade optical flow method is used to detect motion between consecutive frames. It calculates the movement of feature points across frames and provides motion vectors.

### 4. Speed Estimation
Using the calculated motion vectors, the speed of the vehicles is estimated. The displacement of tracked points over time is converted into vehicle speed.

---

## Features
- Vehicle speed estimation from highway video
- Uses **Lucas–Kanade Optical Flow**
- Supports video file input
- Supports webcam input
- Optional perspective transformation
- Visualizes motion tracking on frames

---

## Installation

### 1. Clone the repository

    git clone https://github.com/Banisankar/Estimate_Speed_of_Vehicles_on_Highway_Using_Lucas_Kanade_OpticalFlow.git
    cd Estimate_Speed_of_Vehicles_on_Highway_Using_Lucas_Kanade_OpticalFlow

### 2. Create and activate a virtual environment

    python3 -m venv venv
    source venv/bin/activate

### 3. Install dependencies

If you have a `requirements.txt` file, run:

    pip install -r requirements.txt

If not, install the required packages manually:

    pip install opencv-python numpy

---

## Usage

### Run with a video file

    python main.py --input_file data/videos/test_video_1.mp4 --webcam 0

### Run with another video

    python main.py --input_file data/videos/cars_on_highway.mp4 --webcam 0

### Run with webcam

    python main.py --webcam 1

### Show help

    python main.py -h

---

## Flowchart

If your flowchart image is saved as `project_flowchart.png` in the project folder, GitHub will display it with the line below:

![Project Flowchart](project_flowchart.png)

---

## Contributing
Contributions are welcome.

To contribute:
1. Fork the repository
2. Create a new branch
3. Make your changes
4. Commit your changes
5. Push to your branch
6. Open a pull request

For major changes, please open an issue first to discuss your ideas.

---

## License
This project is open source.  
Currently, no formal license file has been added.

---

## Contact
For questions, suggestions, or feedback:

- **GitHub:** [Banisankar](https://github.com/Banisankar)
- **Email:** jabadesbanisankar@gmail.com
