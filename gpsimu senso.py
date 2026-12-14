import numpy as np
import matplotlib.pyplot as plt
dt=0.1
duration=60
time=np.arange(0,duration,dt)
x=2*time
y=10*np.sin(0.08*time)
vx=np.full(len(time),2.0)
vy=0.08*np.cos(0.08*time) #derivative of y position
ax=np.zeros(len(time))
ay= -0.064*np.sin(0.08*time) #derivative of velocity
gps_noise=3.0
gpsx_noise=np.random.normal(0,gps_noise,len(time))
gpsy_noise=np.random.normal(0,gps_noise,len(time))
gpsx=x+gpsx_noise
gpsy=y+gpsy_noise
imu_noise=0.15 #standard deviation of accelerometer
biasx=0.009
biasy=0.042
imux_noise=np.random.normal(0,imu_noise,len(time))
imuy_noise=np.random.normal(0,imu_noise,len(time))
imuax=ax+biasx+imux_noise
imuay=ay+biasy+imuy_noise
plt.figure(figsize=(9,6))
plt.plot(x,y,label='ground reality')
plt.scatter(gpsx,gpsy,s=8,label='GPS measurements')
plt.xlabel('X Position (m)')
plt.ylabel('Y position (m)')
plt.title("actual object movement vs simulated gps measurements")
plt.legend()
plt.grid()
plt.show()
plt.figure(figsize=(9,6))
plt.plot(time,ax,label='actual acceleration along x')
plt.plot(time,imuax,label='accerometer along x')
plt.xlabel("time(s)")
plt.ylabel("acc(m/s^2")
plt.title("actual vs measured x acceleration")
plt.legend()
plt.grid()
plt.show()
plt.figure(figsize=(9,6))
plt.plot(time,ay,label='actual acceleration along y')
plt.plot(time,imuay,label='accerometer along y')
plt.xlabel("time(s)")
plt.ylabel("acc(m/s^2")
plt.title("actual vs measured y acceleration")
plt.legend()
plt.grid()
plt.show()
#kalman filter below
A=np.array([[1,0,dt,0],[0,1,0,dt],[0,0,1,0],[0,0,0,1]])#state transition matrix
B=np.array([[(dt**2)/2,0],[0,(dt**2)/2],[dt,0],[0,dt]])#input control matrix
H=np.array([[1,0,0,0],[0,1,0,0]])#measurement matrix
R=np.array([[gps_noise**2,0],[0,gps_noise**2]])#gps noise covariance
Q=np.diag([0.01,0.01,0.05,0.05])
state=np.array([[gpsx[0]],[gpsy[0]],[vx[0]],[vy[0]]])
P=np.diag([gps_noise**2,gps_noise**2,1.0,1.0])
I=np.eye(4)
print('kalman filter matrices are initialized')
fusedstates=np.zeros((len(time),4))
fusedstates[0]=state.flatten()
for i in range(1,len(time)):
    u=np.array([[imuax[i-1]],[imuay[i-1]]])
    predictedstates=A@state + B@u
    predictedP=A@P@A.T + Q
    z=np.array([[gpsx[i]],[gpsy[i]]])
    error= z- H@predictedstates
    S=H@predictedP@H.T +R
    K=predictedP@H.T@np.linalg.inv(S)
    state=predictedstates + K@error
    P=(I-K@H)@predictedP
    fusedstates[i]=state.flatten()

plt.figure(figsize=(10,10))
plt.plot(x,y,label="ground reality")
plt.scatter(gpsx,gpsy,s=8,label="GPS measurement")
plt.plot(fusedstates[:,0],fusedstates[:,1],label="Kalman filter estimate")
plt.xlabel("X position(m)")
plt.ylabel("Y position(m)")
plt.title("GPS and IMU sensor fusion using Kalman filter")
plt.legend()
plt.grid()
plt.show()
print("GPS correction done")
gps_errorx=gpsx-x
gps_errory=gpsy-y
fusederrorx=fusedstates[:,0]-x
fusederrory=fusedstates[:,1]-y
gpsrmse=np.sqrt(np.mean(gps_errorx**2 + gps_errory**2))
fusedrmse=np.sqrt(np.mean(fusederrorx**2 + fusederrory**2))
print("\n     PERFORMENCE RESULTS      ")
print("gps position rmse",gpsrmse,"metres")
print("Kalman filter rmse",fusedrmse,"metres")
improvement=((gpsrmse-fusedrmse)/gpsrmse)*100
print("Accuracy improvement:",improvement,"%")















    







