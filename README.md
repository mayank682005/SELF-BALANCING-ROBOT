# SELF-BALANCING-ROBOT
A two-wheeled self-balancing robot built on an STM32 BlackPill (F401/F411). An MPU6050 IMU measures tilt, a complementary filter fuses accelerometer and gyro data, and a PID controller running at 200 Hz drives two DC motors through a custom discrete H-bridge to keep the robot upright.
