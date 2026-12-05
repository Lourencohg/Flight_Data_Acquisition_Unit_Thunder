# Flight Data Acquisition Unit — Thunder GDAe rocket🚀

Telemetry and attitude estimation for parachute deployment system developed on an ESP32 microcontroller for the **Thunder** model rocket at **GDAe (Grupo de Desenvolvimento Aeroespacial — UFC)**.

---

## System Overview

Avionics unit acquires accelerometer and gyro data during flight and estimates vehicle orientation in real time using a Kalman Filter and triggers a servo-actuated parachute ejection mechanism after achiving the apogee.

### Key Features
* **Inertial Measurement (MPU-6050):** 3-axis accelerometer and gyro acquisition over I2C (`400 kHz`) with low-level timeout handling (`I2C.ino`).

* **Attitude Estimation:** Real-time Roll, Pitch, and Yaw filtering via Kalman Filter to suppress noises

* **Barometric Telemetry (BMP280):** Temperature and pressure-based altitude data over the shared I2C bus
  
* **Flight Datalogger (microSD):**
  
* **Safe Parachute Deployment:** Two-stage arming logic requiring launch acceleration detection before enabling angle-triggered (`±90°`)

---

## Repository Structure

```text
Flight_Data_Acquisition_Unit_Thunder/
├── final/
│   ├── final.ino          #Main flight software
│   └── I2C.ino            #Low-level I2C read/write driver with timeout
├── prototipos/
│   ├── GDAe_sd.ino        #Standalone microSD SPI logging test sketch
│   └── MPU.ino            #Bench prototype for Kalman attitude and trigger validation
└── README.md
