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
- If a seizure is detected, notify (Bluetooth to phone and LED status)

Gathering data:
- Data is gathered from the IMU in windows of ~1.2 seconds
- Two of those windows are analyzed at a time in an FFT (total 2.4 second FFT)
- To detect a seizure, we analyze the ratio of power in the seizure frequency band to total power
- If that exceeds a theshold and persists that way for a while, a seizure is declared

Updates:
- No status: onboard LED is green
- Warning: onboard LED is yellow, 
*/

// -------------------------- init LED --------------------------
void setRGB(bool red, bool green, bool blue);

// -------------------------- init BLE --------------------------
BLEService synapService("5849414F-0001-4B4C-8000-00805F9A34F");
BLECharacteristic statusChr("5849414F-0001-4B4C-8000-00805F9A34F");
enum AlertState : uint8_t { NORMAL = 0, WARNED = 1, ALERTED = 2 };
AlertState alertState = NORMAL;

void connect_callback(uint16_t conn_handle) { Serial.println("BLE connected!"); }
void disconnect_callback(uint16_t conn_handle, uint8_t reason) { Serial.println("BLE disconnected!"); }

// -------------------------- init IMU --------------------------
LSM6DS3 imu(I2C_MODE, 0x6A);    //I2C device address 0x6A
const uint16_t SAMPLE_RATE = 208;         // Hz
const uint16_t IMU_WINDOW_SIZE = 256;
float one_window_back[IMU_WINDOW_SIZE];
float two_window_back[IMU_WINDOW_SIZE];
void readImuWindow(float* data);

// -------------------------- init FFT --------------------------
const uint16_t IMU_WINDOWS_PER_FFT = 2;
const uint16_t FFT_SAMPLES = IMU_WINDOW_SIZE * IMU_WINDOWS_PER_FFT;

float vReal[FFT_SAMPLES], vImag[FFT_SAMPLES];
ArduinoFFT<float> FFT = ArduinoFFT<float>(vReal, vImag, FFT_SAMPLES, SAMPLE_RATE);

// -------------------------- detection params --------------------------
const float POWER_RATIO_THRESHOLD = 0.5;
const float POWER_TOTAL_THRESHOLD = 1000; // empiracally found
const int WARN_THRESHOLD = 8; // 5 detection intervals, ~6 seconds
const int ALERT_THRESHOLD = 16; // 10 detection intervals, ~12 seconds

float total_power, band_power, power_ratio;
int persistence = 0;  // how many windows we have been detecting a seizure
bool warn = false, alert = false; 

const float MAG_THRESHOLD = 25; // empiracally found
float major_freq, major_mag; // frequency and magnitude of major peak

const uint32_t HEIGHTENDED_COOLDOWN = 3000; // How long a heightened state lasts once triggered
uint32_t heightened_since = 0;
bool heightened = false; // if heightened, halve the persistence thresholds

void setStatus(AlertState state);

// -------------------------- interrupt handler --------------------------
#define IMU_INT1_PIN PIN_LSM6DS3TR_C_INT1
volatile bool imu_ready = false;
void imuISR() { imu_ready = true; }
float computePower(float* data, int lower, int upper);


void setup() {
  Serial.begin(9600);

  // -------------------------- init LED --------------------------
  pinMode(LED_RED, OUTPUT);
  pinMode(LED_GREEN, OUTPUT);
  pinMode(LED_BLUE, OUTPUT);
  setRGB(false, true, false);
  
  // -------------------------- init IMU --------------------------
  imu.settings.accelEnabled = 1;                  // enable acceleometer
  imu.settings.accelFifoEnabled = 1;              // enable FIFO
  imu.settings.accelFifoDecimation = 1;           // keep every sample
  imu.settings.accelSampleRate = SAMPLE_RATE;     // data sample rate (Hz)
  imu.settings.gyroEnabled = 0;                   // disable gyro
  imu.settings.gyroFifoEnabled = 0;
  imu.settings.fifoThreshold = IMU_WINDOW_SIZE * 3;   // set interrupt threshold in words
  imu.settings.fifoSampleRate = 200;              // maps to 208Hz
  imu.settings.fifoModeWord = 6;                  // continuous mode
  
  // Call .begin() to configure the IMU
  if (imu.begin() != IMU_SUCCESS) {
    Serial.println("Device error");
  } else {
    Serial.println("Device OK!");
  }
  imu.fifoBegin();
  imu.fifoClear();
  
  // Set up ISR on IMU INT1
  imu.writeRegister(LSM6DS3_ACC_GYRO_INT1_CTRL, LSM6DS3_ACC_GYRO_INT1_FTH_ENABLED); // enable INT1 on threshold
  pinMode(IMU_INT1_PIN, INPUT);
  attachInterrupt(digitalPinToInterrupt(IMU_INT1_PIN), imuISR, RISING);

  // Configure control registers so FIFO only fills with accelerometer
  const uint16_t FTH = IMU_WINDOW_SIZE * 3;         // 768 words
  imu.writeRegister(LSM6DS3_ACC_GYRO_FIFO_CTRL5, 0x00);             // bypass: stop + empty
  imu.writeRegister(LSM6DS3_ACC_GYRO_FIFO_CTRL4, 0x00);             // no DS3/DS4 data sets
  imu.writeRegister(LSM6DS3_ACC_GYRO_FIFO_CTRL2, (FTH >> 8) & 0x07); // threshold high bits only
  imu.writeRegister(LSM6DS3_ACC_GYRO_FIFO_CTRL5, 0x2E);   

  // -------------------------- init BLE --------------------------
  Bluefruit.configPrphBandwidth(BANDWIDTH_MAX);
  Bluefruit.configUuid128Count(10);
  Bluefruit.begin();
  Bluefruit.autoConnLed(false);
  Bluefruit.setTxPower(4);
  Bluefruit.setName("SynapSense");
  Bluefruit.Periph.setConnectCallback(connect_callback);
  Bluefruit.Periph.setDisconnectCallback(disconnect_callback);

  // configure characteristic 
  synapService.begin();
  statusChr.setProperties(CHR_PROPS_READ | CHR_PROPS_NOTIFY);
  statusChr.setPermission(SECMODE_OPEN, SECMODE_NO_ACCESS);
  statusChr.setFixedLen(1);
  statusChr.begin();
  statusChr.write8(NORMAL);

  // configure advertising
  Bluefruit.Advertising.addFlags(BLE_GAP_ADV_FLAGS_LE_ONLY_GENERAL_DISC_MODE);
  Bluefruit.Advertising.addTxPower();
  Bluefruit.Advertising.addService(synapService);
  Bluefruit.ScanResponse.addName();
  Bluefruit.Advertising.restartOnDisconnect(true);
  Bluefruit.Advertising.setInterval(32, 244);
  Bluefruit.Advertising.setFastTimeout(30);
  Bluefruit.Advertising.start(0);
}

void loop() {
  if (imu_ready || digitalRead(IMU_INT1_PIN) == HIGH) {
    // if we have data ready or if we fell behind and interrupt is still active:
    imu_ready = false;
    for (int i = 0; i < IMU_WINDOW_SIZE; ++i) {
      two_window_back[i] = one_window_back[i];
    }
    readImuWindow(one_window_back);
    
    // Process FFT
    for (int i = 0; i < IMU_WINDOW_SIZE; ++i) {
      vReal[i] = two_window_back[i];
      vReal[i+IMU_WINDOW_SIZE] = one_window_back[i];
      vImag[i] = 0;
      vImag[i+IMU_WINDOW_SIZE] = 0;
    }

    FFT.dcRemoval();
    FFT.windowing(FFTWindow::Hamming, FFTDirection::Forward);
    FFT.compute(FFTDirection::Forward);
    FFT.complexToMagnitude();

    // Analyze FFT
    // Fs = 208 Hz, N = 512
    // Bin i corresponds to i * Fs/N = i * 0.40625
    // We want [4Hz, 12Hz], which is bins [10, 30]
    // Total band goes up to 104Hz, which is bin 256
    total_power = computePower(vReal, 0, 256);
    band_power = computePower(vReal, 10, 30);
    power_ratio = band_power / total_power;

    // Check major peak for if we're heightened
    FFT.majorPeak(&major_freq, &major_mag);
    if (major_freq >= 4 && major_freq <= 12 && major_mag > MAG_THRESHOLD) {
      heightened = true;
      heightened_since = millis();
    } else if (heightened && ((millis() - heightened_since) > HEIGHTENDED_COOLDOWN)) {
      heightened = false;
    }

    // check power ratio for and update persistence
    if ((total_power > POWER_TOTAL_THRESHOLD) && (power_ratio > POWER_RATIO_THRESHOLD)) {
        persistence = (persistence > 1.5 * ALERT_THRESHOLD) ? persistence : persistence + 1;
    }
    else persistence = (persistence > 0) ? persistence - 1 : 0;

    // depending on persistence, communicate the state
    if (persistence * (heightened ? 2 : 1) > ALERT_THRESHOLD) setStatus(ALERTED);
    else if (persistence * (heightened ? 2 : 1) > WARN_THRESHOLD) setStatus(WARNED);
    else setStatus(NORMAL);
  }
}

void setRGB(bool red, bool green, bool blue) {
  digitalWrite(LED_RED, red ? LOW : HIGH);
  digitalWrite(LED_GREEN, green ? LOW : HIGH);
  digitalWrite(LED_BLUE, blue ? LOW : HIGH);
}

void readImuWindow(float *data) {
  float x, y, z;
  for (int i = 0; i < IMU_WINDOW_SIZE; ++i) {
    x = imu.calcAccel(imu.fifoRead());
    y = imu.calcAccel(imu.fifoRead());
    z = imu.calcAccel(imu.fifoRead());
    data[i] = sqrtf(x*x + y*y + z*z);
  }
}

// Compute the power in a given frequency band
float computePower(float* data, int lower, int upper) {
  float power = 0;
  for (int i = lower; i <= upper; ++i) power += data[i] * data[i];
  return power;
}

void setStatus(AlertState state) {
  if (state == alertState) return; // nothing changed
  alertState = state;

  statusChr.write8(state);
  if(statusChr.notifyEnabled()) statusChr.notify8(state);

  switch (state) {
    case NORMAL: setRGB(false, true, false); break;
    case WARNED: setRGB(true, true, false); break;
    case ALERTED: setRGB(true, false, false); break;
  }
}
