# 2D LiDAR-Based Obstacle Detection Using MATLAB and Simulink

## Project Overview

This project focuses on the processing and analysis of 2D LiDAR data for obstacle detection in a robotic environment.

The main objective is to develop a signal-processing pipeline capable of analyzing LiDAR measurements, reducing noise, segmenting the environment, and identifying obstacles.

The project was developed using **MATLAB and Simulink**, with a particular focus on Digital Signal Processing (DSP).

## Objectives

- Import and analyze 2D LiDAR scan data.
- Study the characteristics of the raw LiDAR signal.
- Apply preprocessing techniques to improve measurements.
- Compare different digital filtering methods.
- Segment LiDAR measurements to identify obstacle regions.
- Detect and visualize obstacles.
- Evaluate detection performance.
- Validate the processing approach using Simulink.
- Study the impact of fixed-point quantization.

## Dataset

The project uses the **Semantic2D dataset**.

Only two data modalities were used:

- `scans_lidar`: LiDAR distance measurements.
- `semantic_label`: Semantic information associated with the LiDAR scan.

The selected scan is `0000304.npy`, together with its corresponding semantic label.

## LiDAR Sensor Characteristics

The selected LiDAR scan contains the following characteristics:

| Parameter | Value |
|---|---:|
| Number of measurements | 1081 |
| Field of View | 270° |
| Angular range | -135° to +135° |
| Angular resolution | 0.25° |
| Minimum measured distance | 1.326 m |
| Maximum measured distance | 15.763 m |
| Detection range considered | 10 m |

## Processing Pipeline

The project follows these main processing stages:

1. Dataset exploration and LiDAR data import.
2. Raw signal analysis.
3. Signal preprocessing.
4. Digital filtering.
5. LiDAR data segmentation.
6. Obstacle detection.
7. Performance evaluation.
8. Simulink validation.
9. Fixed-point quantization analysis.

## Results and Visualizations

The following figures illustrate the different stages of the project. All images are stored in the `Resultats` directory.

### 1. Dataset Exploration and LiDAR Data Import

Exploration of the Semantic2D dataset and visualization of the selected LiDAR data.

![Dataset exploration](Resultats/exploration%20dataset%20result.jpg)

![LiDAR scan import](Resultats/import_scan_result.jpg)

![LiDAR visualization](Resultats/figure%20de%20visualisation.jpg)

![Additional LiDAR visualization](Resultats/figure%202%20de%20visualisation.jpg)

![1D LiDAR visualization](Resultats/figure%20de%20visualisation%201D.jpg)

### 2. Raw LiDAR Signal Analysis

Analysis of the raw LiDAR measurements to understand the signal characteristics before applying preprocessing and filtering techniques.

![Raw LiDAR signal analysis](Resultats/analyse%20du%20signal%20brut.jpg)

![Raw signal analysis figure](Resultats/figure%20analyse%20du%20signal%20brut.jpg)

### 3. Signal Preprocessing

Preprocessing of the raw LiDAR signal before applying digital filters and segmentation.

![Preprocessing figure](Resultats/figure%20pretraitement%20du%20signal.jpg)

![Preprocessing results](Resultats/resultat%20pretraitement%20du%20signal.jpg)

### 4. Digital Filtering

Different digital filtering methods are applied and compared to evaluate their impact on LiDAR measurements.

The filtering methods include:

- Moving Average Filter
- Median Filter
- FIR Filter

![Filtering results](Resultats/r%C3%A9sultat%20du%20filtrage.jpg)

![Filtering comparison](Resultats/figure%20resultat%20des%20filtrages.jpg)

### 5. LiDAR Data Segmentation

Segmentation groups neighboring LiDAR measurements into regions according to the distance between consecutive points.

This stage helps identify regions corresponding to potential obstacles.

![Segmentation figure](Resultats/figyre%20segmentation.jpg)

![Segmentation results](Resultats/r%C3%A9sultat%20de%20la%20segmentation.jpg)

### 6. Obstacle Detection

After segmentation, obstacle regions are identified and visualized in the LiDAR field of view.

The detection results provide information about the detected obstacle regions and their spatial distribution.

![Obstacle detection figure](Resultats/figure%20detection%20d%27obstacle.jpg)

![Obstacle detection results](Resultats/r%C3%A9sultat%20d%C3%A9tection%20d%27obstacle.jpg)

### 7. Performance Evaluation

The detection results are evaluated using precision, recall, F1-score, and processing time.

The following table summarizes the obtained results:

| Filter | Precision (%) | Recall (%) | F1-score (%) | Processing Time (ms) |
|---|---:|---:|---:|---:|
| No Filter | 71.57 | 99.46 | 83.24 | 0.346 |
| Moving Average | 60.92 | 60.35 | 60.63 | 0.155 |
| Median | 71.80 | 99.60 | 83.45 | 0.175 |
| FIR | 90.29 | 25.00 | 39.16 | 1.928 |

The Median Filter achieves the highest F1-score among the evaluated filtering methods.

![Evaluation results](Resultats/r%C3%A9sultat%20evaluation.jpg)

![Evaluation figure](Resultats/figure%20d%27evaluation.jpg)

### 8. MATLAB and Simulink Validation

The processing approach is also implemented and evaluated in Simulink.

The MATLAB and Simulink results are compared to verify the consistency of the obstacle detection process.

![MATLAB and Simulink model](Resultats/matlab%20simulink.jpg)

![Simulink results](Resultats/r%C3%A9sultat%20simulink.jpg)

### 9. Fixed-Point Quantization

A fixed-point quantization study is performed to analyze the impact of numerical precision on the LiDAR processing results.

| Fixed-Point Format | RMSE (m) | Saturation |
|---|---:|---:|
| (16,10) | 0.00057 | 0% |
| (16,8) | 0.00228 | 0% |
| (12,6) | 0.00888 | 0% |
| (8,4) | 1.17420 | 5.18% |

The results illustrate the relationship between numerical precision and quantization error.

![Quantization results](Resultats/Quantification.jpg)

An FPGA implementation is considered as a possible future extension of this work.

![FPGA implementation perspective](Resultats/figure%20perspective%20FPGA.jpg)

## Technologies and Tools

- MATLAB
- Simulink
- Digital Signal Processing (DSP)
- 2D LiDAR
- Semantic2D Dataset
- Fixed-Point Arithmetic

## Future Improvements

Possible future extensions include:

- Testing the detection pipeline on additional LiDAR scans.
- Improving segmentation robustness.
- Evaluating the system in more complex environments.
- Optimizing the processing pipeline for embedded platforms.
- Exploring FPGA implementation.

## Conclusion

This project presents a 2D LiDAR signal-processing approach for robotic obstacle detection.

It covers the main stages of the processing pipeline, from dataset exploration and signal preprocessing to filtering, segmentation, obstacle detection, and performance evaluation.

The Simulink validation and fixed-point quantization study provide additional perspectives for a potential embedded or hardware-oriented implementation.

## Authors

**Kaoutar Rachdi**  
**Hassan Ouammou**

Master's Degree in Computer Engineering and Embedded Systems  
Faculty of Sciences, Agadir, Morocco
