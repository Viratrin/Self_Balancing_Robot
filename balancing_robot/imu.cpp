// imu.cpp - see imu.h.
#include "imu.h"
#include <Wire.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_I2CDevice.h>
#include <math.h>
#include "motors.h"   // haltWithMessage()

static Adafruit_MPU6050 mpu;
static Adafruit_I2CDevice imuBus(0x68, &Wire);

float gyroBias = 0, angleOffset = 0;

void imuBegin() {
  Wire.begin();
  // Give up on an I2C transfer after 10 ms (a normal IMU read takes ~0.5 ms). This only exists
  // to catch a hung bus; it was 3 ms, which a read slowed by an incoming remote byte could hit.
  Wire.setWireTimeout(10000, true);
  if (!mpu.begin() || !imuBus.begin()) haltWithMessage(F("MPU6050 missing"));
  Wire.setClock(400000);

  // Accelerometer range: the largest acceleration it can measure. Smaller range = finer steps.
  //   MPU6050_RANGE_2_G   16384 counts/g   <- used: the robot feels ~1 g of gravity plus small
  //   MPU6050_RANGE_4_G    8192 counts/g      accelerations, so +/-2 g never clips and gives the
  //   MPU6050_RANGE_8_G    4096 counts/g      finest angle resolution. Larger ranges only help
  //   MPU6050_RANGE_16_G   2048 counts/g      for hard impacts.
  mpu.setAccelerometerRange(MPU6050_RANGE_2_G);

  // Gyro range: the fastest rotation it can measure before the reading clips (sticks at max).
  //   MPU6050_RANGE_250_DEG   131  counts/(deg/s)   too tight: fall can rotate faster
  //   MPU6050_RANGE_500_DEG   65.5 counts/(deg/s)   <- used: covers fast falls with margin and
  //   MPU6050_RANGE_1000_DEG  32.8 counts/(deg/s)      still has fine resolution (0.015 deg/s).
  //   MPU6050_RANGE_2000_DEG  16.4 counts/(deg/s)   only for very fast spins; coarser steps.
  mpu.setGyroRange(MPU6050_RANGE_500_DEG);

  // Digital low-pass filter inside the IMU (one setting for both accel and gyro).
  // Lower bandwidth removes more motor vibration but delays the readings more (datasheet):
  //   MPU6050_BAND_260_HZ  ~0-1 ms delay    noisiest;
  //   MPU6050_BAND_184_HZ  ~2 ms
  //   MPU6050_BAND_94_HZ   ~3 ms            reasonable alternative if more speed is needed
  //   MPU6050_BAND_44_HZ   ~4.9 ms  <- used: below the 100 Hz limit of our 200 Hz loop
  //   MPU6050_BAND_21_HZ   ~8.5 ms             (no aliasing) with only ~5 ms of delay
  //   MPU6050_BAND_10_HZ   ~13.8 ms         smooth but slow: robot oscillates
  //   MPU6050_BAND_5_HZ    ~19 ms
  mpu.setFilterBandwidth(MPU6050_BAND_44_HZ);

  // How often the IMU puts a new reading in its registers:
  //   sample rate = 1000 Hz / (1 + divisor)
  //   0 -> 1000 Hz (every 1 ms)  <- used     4 -> 200 Hz (every 5 ms)     255 -> ~3.9 Hz
  // The 5 ms control loop is not synchronized with the sensor, so a reading can be up to one
  // sample period old. At 0 it is at most 1 ms old; at 4
  // it could be up to 5 ms old.
  mpu.setSampleRateDivisor(0);
}

void calibrateImu() {
#if USE_FIXED_BALANCE_ANGLE
  // Only the gyro bias is measured, and that only needs the robot to be still: any pose works
  // (lying on its back, leaning on a wall). 0 deg comes from BALANCE_ANGLE_DEG instead.
  Serial.println(F("Hold still for calibration (any pose)"));
#else
  Serial.println(F("Hold upright and still for calibration"));
#endif
  delay(100);
  // 400 good samples. A read that fails now and then is skipped; only many failures halt.
  int good = 0, failed = 0;
  while (good < 400) {
    float tilt, rate;
    bool accelOK;
    if (readTilt(tilt, rate, accelOK) && accelOK) {
      angleOffset += tilt;
      gyroBias += rate;
      ++good;
    } else if (++failed > 40) {
      haltWithMessage(F("Calibration failed; hold upright and reset"));
    }
    delay(5);
  }
  angleOffset /= 400;
  gyroBias /= 400;
#if USE_FIXED_BALANCE_ANGLE
  angleOffset = BALANCE_ANGLE_DEG;   // the pose it was held in no longer matters
#endif
}

// Joins two bytes from the IMU into one signed 16-bit reading.
// The MPU-6050 sends each measurement as 2 bytes, high byte first (p[0]) then low byte (p[1]).
// The high byte is widened to 16 bits and shifted into the top half (<< 8), then the low byte
// is OR-ed into the bottom half: 0x12, 0x34 -> 0x1234. The final (int16_t) reads the result
// as signed (two's complement), so negative readings come out negative: 0xFF, 0x38 -> -200.
// The (uint16_t) cast before the shift keeps 0xFF << 8 from overflowing a signed int.
static int16_t signedWord(const uint8_t *p) {
  return (int16_t)(((uint16_t)p[0] << 8) | p[1]);
}

bool readTilt(float &accelAngle, float &rate, bool &accelOK) {
  // x3B is the address of the IMU accelerometer
  uint8_t reg = 0x3B, data[14];

  //Bytes	0–1	2–3	4–5	6–7	8–9	10–11	12–13
	//accelX	accelY	accelZ temperature	gyroX	gyroY	gyroZ

  if (!imuBus.write_then_read(&reg, 1, data, sizeof(data))) return false;

  float x = signedWord(data) / 16384.0f;     // g at +/-2 g
  float y = signedWord(data + 2) / 16384.0f;
  float z = signedWord(data + 4) / 16384.0f;
  rate = signedWord(data + 10) / 65.5f;      // the gyro is set to ±500 °/s, so 32768 / 500 ≈ 65.5 counts = 1 °/s.

  // Tilt from gravity alone. Upright, gravity is all on Z (z = 1, x = 0) -> 0 deg.
  // Tipped by an angle t, gravity splits: z = cos t, x = -sin t, so atan2(-x, z) = t.
  // atan2 never divides by zero and keeps the correct sign in every direction.
  // The minus on x makes a positive angle the same direction as a positive gyro rate.
  accelAngle = atan2f(-x, z) * RAD_TO_DEG;

  // norm2 is the total acceleration squared (in g^2). At rest the sensor feels only gravity,
  // so the total is 1 g and norm2 = 1. The reading is trusted only if the total is within 25% of gravity.
  // Outside that range the robot is being bumped, shaken or hit, so the angle above is unreliable: accelOK = false makes the filter
  // use the gyro alone for this update.
  float norm2 = x*x + y*y + z*z;
  accelOK =norm2 >= 0.75f*0.75f && norm2 <= 1.25f*1.25f;
  return true;
}
