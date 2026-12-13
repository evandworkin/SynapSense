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

Data collection scheme:
Collect 1 second of data at a time, apply the FFT on two seconds
Each window of data will have the FFT applied on it twice then

We're trying to detect up to 5Hz. The board can only measure at certain
rates, so I'll choose 208 Hz. Each window will then be 256 samples every
~1.23 seconds. Each FFT will receive 512 samples (~2.46 seconds)


FFT:
Fill vReal[] with 2^n samples
Window the data
Compute the FFT with compute()
Convert to magnitudes with complexToMagnitude()
Read bins and peaks

Bin i corresponds to i * Fs/N
Frequency resolution is Fs/N


Detection scheme:
1. Compute the power ratio between 4-12Hz band and total power
2. Keep track of how long we are above that threshold (persistence)
3. If the major peak of the FFT is within that band and above a
    threshold, go on higher alert (lower presistence threshold)
4. If we drop below the power ratio threshold, decrement persistence
*/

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
const int WARN_THRESHOLD = 8; // 5 detection intervals, ~6 seconds
const int ALERT_THRESHOLD = 16; // 10 detection intervals, ~12 seconds

float total_power, band_power, power_ratio;
int persistence = 0;  // how many windows we have been detecting a seizure
bool warn = false, alert = false; 

const float MAG_THRESHOLD = 25; // empiracally found
float major_freq, major_mag; // frequency and magnitude of major peak
bool heightened = false; // if heightened, halve the persistence thresholds

void sendWarning();
void sendAlert();


// interrupt handler for data collection
#define IMU_INT1_PIN PIN_LSM6DS3TR_C_INT1
volatile bool imu_ready = false;
void imuISR() { imu_ready = true; }
float computePower(float* data, int lower, int upper);

void setup() {
  Serial.begin(9600);
  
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
  imu.writeRegister(LSM6DS3_ACC_GYRO_FIFO_CTRL5, 0x2E);             // 208 Hz, continuous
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
    if (major_freq >= 4 && major_freq <= 12 && major_mag > MAG_THRESHOLD) heightened = true;
    else heightened = false;

    // check power ratio for and update persistence
    if (power_ratio > POWER_RATIO_THRESHOLD) {
        persistence = (persistence > 1.5 * ALERT_THRESHOLD) ? persistence : persistence + 1;
    }
    else persistence = (persistence > 0) ? persistence - 1 : 0;

    // depending on persistence, communicate the state
    if (persistence * (heightened ? 2 : 1) > ALERT_THRESHOLD) sendAlert();
    else if (persistence * (heightened ? 2 : 1) > WARN_THRESHOLD) sendWarning();
    else Serial.println("Ok!");
  }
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

float computePower(float* data, int lower, int upper) {
    float power = 0;
    for (int i = lower; i <= upper; ++i) power += data[i] * data[i];
    return power;
}

void sendWarning() {
    Serial.println("Warning!");
}

void sendAlert() {
    Serial.println("ALERT!");
}