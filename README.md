# 2D GPS-IMU Sensor Fusion Using a Linear Kalman Filter

## 1. Project Overview

This project implements a 2D GPS-IMU sensor fusion system using Python and a Linear Kalman Filter to estimate the position and velocity of a moving object.

GPS provides position measurements but is affected by measurement noise. An IMU provides acceleration measurements that can be used to predict the object's movement, but these measurements are affected by sensor noise and bias.

The Linear Kalman Filter combines information from both sensors to produce a more accurate position estimate than GPS measurements alone.

The project uses a software-based simulation to generate sensor measurements, implement the Kalman Filter, and evaluate the performance of sensor fusion.

## 2. Objectives

- Simulate the 2D movement of an object.
- Generate noisy GPS position measurements.
- Simulate IMU acceleration measurements with Gaussian noise and fixed bias.
- Implement a Linear Kalman Filter for GPS-IMU sensor fusion.
- Estimate the position and velocity of the moving object.
- Compare GPS-only measurements with fused position estimates.
- Evaluate performance using Root Mean Square Error (RMSE).

## 3. Technologies Used

- Python
- NumPy
- Matplotlib

## 4. System Model

### 4.1 Ground-Truth Motion

The simulated object's movement is defined using the following equations:

**X-axis position:**

x(t) = 2t

**Y-axis position:**

y(t) = 10 sin(0.08t)

The corresponding velocities are:

**X-axis velocity:**

vx(t) = 2

**Y-axis velocity:**

vy(t) = 0.8 cos(0.08t)

The acceleration equations are:

**X-axis acceleration:**

ax(t) = 0

**Y-axis acceleration:**

ay(t) = -0.064 sin(0.08t)

These equations define the ground-truth position, velocity, and acceleration used in the simulation.

### 4.2 GPS Measurement Simulation

GPS measurements are simulated by adding Gaussian noise to the ground-truth positions.

gpsx = x + gpsx_noise

gpsy = y + gpsy_noise

The noise is generated using a normal distribution with:

- Mean = 0
- Standard deviation = 3 metres

### 4.3 IMU Measurement Simulation

IMU acceleration measurements are simulated by adding Gaussian noise and fixed bias to the actual acceleration.

imuax = ax + biasx + imux_noise

imuay = ay + biasy + imuy_noise

Simulation parameters:

- IMU noise standard deviation = 0.15 m/s²
- X-axis bias = 0.009 m/s²
- Y-axis bias = 0.042 m/s²

These imperfections demonstrate how sensor noise and bias can affect acceleration measurements.

## 5. Linear Kalman Filter Implementation

The Kalman Filter estimates the position and velocity of the moving object using a four-dimensional state vector:

X = [x, y, vx, vy]ᵀ

Where x and y represent position, while vx and vy represent velocity along the respective axes.

### 5.1 Prediction Model

The state prediction equation is:

X_predicted = A X_previous + B u

The state transition matrix is:

A =

[1   0   dt   0]

[0   1   0    dt]

[0   0   1    0]

[0   0   0    1]

The control input matrix is:

B =

[dt²/2   0]

[0       dt²/2]

[dt      0]

[0       dt]

The IMU acceleration input is:

u = [imuax, imuay]ᵀ

The predicted error covariance is:

P_predicted = A P Aᵀ + Q

Where Q represents the process noise covariance matrix.

### 5.2 GPS Measurement Model

The GPS provides position measurements along the X and Y axes.

The measurement model is:

z = H X + v

The measurement matrix is:

H =

[1   0   0   0]

[0   1   0   0]

The GPS measurement vector is:

z = [gpsx, gpsy]ᵀ

R represents the GPS measurement noise covariance matrix.

### 5.3 Correction Stage

The difference between the GPS measurement and predicted position is:

error = z - H X_predicted

The innovation covariance is:

S = H P_predicted Hᵀ + R

The Kalman Gain is calculated as:

K = P_predicted Hᵀ S⁻¹

The predicted state is corrected using:

X = X_predicted + K(error)

Finally, the error covariance is updated:

P = (I - K H) P_predicted

Where:

- P represents estimation error covariance.
- Q represents process noise covariance.
- R represents GPS measurement noise covariance.
- K represents the Kalman Gain.
- I represents the identity matrix.

The prediction and correction stages are repeated at every time step, combining IMU-based motion predictions with GPS position measurements.

## 6. Results and Performance Evaluation

The performance of the Kalman Filter is evaluated by comparing its position RMSE against the GPS-only position RMSE.

The 2D position RMSE is calculated using:

RMSE = √[ (1/N) Σ (error_x² + error_y²) ]

The percentage improvement is calculated using:

Improvement (%) = [(GPS RMSE - Filter RMSE) / GPS RMSE] × 100

### Performance Results

| Performance Metric | Result |
|---|---:|
| GPS Position RMSE |  4.194820666447416 metres |
| Kalman Filter RMSE | 1.2967326670799249 metres |
| Accuracy Improvement | 69.08729192044044 %|

The simulation demonstrates that combining GPS and IMU measurements using a Linear Kalman Filter reduces position estimation error compared with using GPS measurements alone.

These results are obtained using the selected simulation parameters and a fixed random seed for reproducibility.

## 7. Trajectory Visualization

The following figure compares the simulated ground-truth trajectory, noisy GPS measurements, and the estimated trajectory obtained using the Kalman Filter.

![GPS and IMU Sensor Fusion Trajectory](results/final_trajectory.png)

## 8. Limitations

- The project uses simulated sensor data rather than measurements from physical GPS and IMU hardware.
- The motion model is restricted to two dimensions.
- A Linear Kalman Filter is used.
- Sensor noise and bias are modelled using simplified assumptions.
- The initial velocity is assumed to be known in the simulation.
- The process noise covariance matrix Q is manually selected.

## 9. Future Improvements

- Extend the system to three-dimensional motion.
- Incorporate gyroscope measurements.
- Implement an Extended Kalman Filter.
- Test the algorithm using real GPS and IMU datasets.
- Investigate the effects of different sensor noise levels and biases.
- Explore more realistic sensor error models.

## 10. How to Run

1. Install Python.
2. Install the required libraries:

```bash
pip install numpy matplotlib
```

3. Download or clone this repository.
4. Run the Python script:

```bash
python "gpsimu senso.py"
```

The program generates simulated GPS and IMU measurements, performs Kalman Filter-based sensor fusion, plots the estimated trajectory, and prints the performance evaluation results.

## 11. Conclusion

This project demonstrates the fundamentals of GPS-IMU sensor fusion and state estimation using a Linear Kalman Filter.

It provides practical experience with sensor modelling, mathematical state-space representation, matrix operations, estimation algorithms, and performance evaluation using Python.

The simulation illustrates how combining measurements from multiple sensors can improve position estimation compared with relying on GPS measurements alone.
