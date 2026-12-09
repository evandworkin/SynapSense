#include <Arduino.h>
#include <LSM6DS3.h> // For internal IMU
#include <arduinoFFT.h> // For FFT

/*
Test bench for running just the IMU FIFO acquisition code

Goal:
Let the IMU fill its buffer at the desired data rate (test for what that rate is)
The IMU can be configured to notify when the buffer has a certain amount of data
at which point that window can all be dumped into the FFT buffer and by processed.

In continuous mode the IMU will continuously update the FIFO with IMU data,
discarding old data when the FIFO is full.
The FIFO threshold flag is asserted when the number of unread samples in the
FIFO is >= fifoThreshold. This can be wired to INT1.
*/

// -------------------------- init IMU --------------------------
LSM6DS3 imu(I2C_MODE, 0x6A);    //I2C device address 0x6A

// -------------------------- init FFT --------------------------
const uint16_t SAMPLES = 256;
const float SAMPLING_FREQ = 8000.0f;
const uint32_t SAMPLING_PERIOD_US = (uint32_t) (1e6*SAMPLES/SAMPLING_FREQ);

float vReal[SAMPLES], vImag[SAMPLES];
ArduinoFFT<float> FFT = ArduinoFFT<float>(vReal, vImag, SAMPLES, SAMPLING_FREQ);


// interrupt handler for data collection
// TODO

void setup() {
  Serial.begin(9600);
  
  // -------------------------- init IMU --------------------------
  // Call .begin() to configure the IMUs
  if (imu.begin() != IMU_SUCCESS) {
    Serial.println("Device error");
  } else {
    Serial.println("Device OK!");
  }
  imu.settings.accelEnabled = 1;        // enable acceleometer
  imu.settings.accelFifoEnabled = 1;    // enable FIFO
  imu.settings.accelFifoDecimation = 1; // keep every sample
  imu.settings.accelSampleRate = 10;    // data sample rate
  imu.settings.fifoThreshold = SAMPLES;
  imu.settings.gyroEnabled = 0;         // disable gyro
  imu.writeRegister(LSM6DS3_ACC_GYRO_INT1_CTRL, LSM6DS3_ACC_GYRO_INT1_FTH_ENABLED); // enable INT1 on threshold
}

void loop() {
  //Accelerometer
  float ax = imu.readFloatAccelX();
  float ay = imu.readFloatAccelY();
  float az = imu.readFloatAccelZ();

  // TODO make the measurement timing more robust
  delay(1000 / imu.settings.accelSampleRate);
}
