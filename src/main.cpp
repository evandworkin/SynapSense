#include <Arduino.h>
#include <LSM6DS3.h> // For internal IMU
#include <bluefruit.h> // For BLE
#include <arduinoFFT.h> // For FFT

/*
SyanpSense: wrist-mounted seizure detection device

Workflow:
- Gather data from IMU
- Process data from IMU
- Update seizure detection state machine
- If a seizure is detected, notify (Bluetooth to phone)

Gathering data:
- 
*/

// -------------------------- init IMU --------------------------
LSM6DS3 imu(I2C_MODE, 0x6A);    //I2C device address 0x6A

// -------------------------- init BLE --------------------------
BLEUart bleuart;
void connect_callback(uint16_t conn_handle) {
  Serial.println("BLE connected!");
}

void disconnect_callback(uint16_t conn_handle, uint8_t reason) {
  Serial.println("BLE disconnected!");
}

// -------------------------- init FFT --------------------------
const uint16_t SAMPLES = 256;
const float SAMPLING_FREQ = 8000.0f;
const uint32_t SAMPLING_PERIOD_US = (uint32_t) (1e6*SAMPLES/SAMPLING_FREQ);

float vReal[SAMPLES], vImag[SAMPLES];
ArduinoFFT<float> FFT = ArduinoFFT<float>(vReal, vImag, SAMPLES, SAMPLING_FREQ);


// interrupt handler for data collection
// todo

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
  imu.settings.accelSampleRate = 10;    // Data sample rate
  imu.settings.gyroEnabled = 0;         // disable gyro

  // -------------------------- init BLE --------------------------
  Bluefruit.begin();
  Bluefruit.setTxPower(4);
  Bluefruit.setName("XIAO-BLE-emd");
  bleuart.begin();
  Bluefruit.Periph.setConnectCallback(connect_callback);
  Bluefruit.Periph.setDisconnectCallback(disconnect_callback);

  // Configure advertising
  Bluefruit.Advertising.addFlags(
    BLE_GAP_ADV_FLAGS_LE_ONLY_GENERAL_DISC_MODE
  );
  Bluefruit.Advertising.addTxPower();
  Bluefruit.Advertising.addService(bleuart);
  Bluefruit.ScanResponse.addName();
  Bluefruit.Advertising.restartOnDisconnect(true);
  Bluefruit.Advertising.setInterval(32, 244);
  Bluefruit.Advertising.setFastTimeout(30);
  // Start advertising indefinitely
  Bluefruit.Advertising.start(0);
}

void loop() {
  //Accelerometer
  float ax = imu.readFloatAccelX();
  float ay = imu.readFloatAccelY();
  float az = imu.readFloatAccelZ();
  
  // Serial.print(">ax:");
  // Serial.println(ax, 4);
  // Serial.print(">ay:");
  // Serial.println(ay, 4);
  // Serial.print(">az:");
  // Serial.println(az, 4);
  
  //Gyroscope
  float gx = imu.readFloatGyroX();
  float gy = imu.readFloatGyroY();
  float gz = imu.readFloatGyroZ();
  // Serial.print(">gx: ");
  // Serial.println(gx, 4);
  // Serial.print(">gy: ");
  // Serial.println(gy, 4);
  // Serial.print(">gz: ");
  // Serial.println(gz, 4);

  // TODO make the measurement timing more robust
  delay(1000 / imu.settings.accelSampleRate);

  while (bleuart.available()) {
    int c = bleuart.read();
    Serial.write(c);
    // Echo received data back to phone
    bleuart.write(c);
  }
  // Send serial monitor input to phone
  while (Serial.available()) {
    int c = Serial.read();
    bleuart.write(c);
  }
  delay(1000);
}
