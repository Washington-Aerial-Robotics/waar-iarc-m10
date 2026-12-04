#include "../core/firmware.h"
#include "../core/flight.h"
#include "../auxilary/common_data.h"

#if ALT_DEFINE
#include "altdef.h"
#else
#include <Arduino.h>
#include <Wire.h>
#endif

//DRAFT - ICM-20948 replacement for periph_mpu9250.cpp. Same structure and same sensor-to-flight data path,
//different register map. Register addresses are from DS-000189 (ICM-20948 v1.3) and the AK09916 datasheet -
//verify each one against the datasheet before trusting it on hardware.

//I2C ADDRESSES - 0x68 when AD0 is low, 0x69 when AD0 is high. Must match the board's AD0 strap.
#define ICM_I2C                                0x68
#define AK_I2C                                 0x0C   //AK09916, reached through the ICM's bypass mode

//IDENTIFICATION
#define ICM_WHO_AM_I_VALUE                     0xEA   //ICM-20948 WHO_AM_I, bank 0 register 0x00
#define AK_WHO_AM_I_VALUE                      0x09   //AK09916 WIA2, register 0x01

//BANK 0 REGISTERS
#define ICM_REG_WHO_AM_I                       0x00
#define ICM_REG_USER_CTRL                      0x03   //bit 5 = I2C_MST_EN (ICM's own master, unused here)
#define ICM_REG_PWR_MGMT_1                     0x06   //bit 7 = DEVICE_RESET, bits 2:0 = CLKSEL
#define ICM_REG_INT_PIN_CFG                    0x0F   //bit 1 = BYPASS_EN, exposes AK09916 on the main I2C bus
#define ICM_REG_ACCEL_XOUT_H                   0x2D   //accel X/Y/Z then gyro X/Y/Z, 12 bytes, big-endian
#define ICM_READ_SIZE                            12
#define ICM_READ_ADDRESS                       0x2D

//BANK 2 REGISTERS (must select bank 2 first)
#define ICM_REG_GYRO_CONFIG_1                  0x01   //bits 2:1 = GYRO_FS_SEL
#define ICM_REG_ACCEL_CONFIG                   0x14   //bits 2:1 = ACCEL_FS_SEL

//BANK SELECT - present in every bank, value is bank << 4
#define ICM_REG_BANK_SEL                       0x7F

//AK09916 REGISTERS
#define AK_REG_WIA2                            0x01
#define AK_REG_CNTL2                           0x31   //mode, 0x08 = continuous 100 Hz
#define AK_REG_CNTL3                           0x32   //bit 0 = SRST soft reset
#define AK_MODE_CONT_100HZ                     0x08
#define AK_READ_SIZE                              9    //ST1 (0x10), HXL..HZH (0x11-0x16), TMPS (0x17), ST2 (0x18)
#define AK_READ_ADDRESS                        0x10    //ST1 - a burst read must run through ST2 to latch the next sample
#define AK_ST1_DRDY                            0x01
#define AK_ST2_HOFL                            0x08

//RANGE SELECTION - the register values, not the full-scale values
#define ICM_ACCEL_FS_4G                        0x02   //ACCEL_FS_SEL = 01 -> +/-4 g, 8192 LSB/g
#define ICM_GYRO_FS_500DPS                     0x02   //GYRO_FS_SEL  = 01 -> +/-500 dps, 65.5 LSB/(deg/s)

//SCALES - raw LSB to physical units. Same sensitivities as the MPU9250 at the same full-scale ranges.
#define ICM_ACCEL_SCALE 9.81                /  8192.0   //4g range
#define ICM_GYRO_SCALE  3.14159265359 / 180 /    65.536 //500 dps range
#define AK_MAG_SCALE                 4912.0 / 32760.0   //AK09916 16-bit mode is 0.15 uT/LSB - confirm in datasheet

extern FLIGHT_BUFFERTYPE;

static struct {
  struct {                       //PERSISTENT MAGNETOMETER CALIBRATION (hard/soft-iron matrix, saved to disk)
    //PLACEHOLDER: identity / zero until the AK09916 is recalibrated on this chip. The MPU9250 fit in
    //periph_mpu9250.cpp was measured on an AK8963 and does not apply here.
    //IMPORTANT: the DPRINTF below logs magInput AFTER this matrix is applied - reset A/b to identity/zero
    //before collecting raw calibration data, or you will fit to already-calibrated data.
    double A[3][3] = {
      { 1.0, 0.0, 0.0 },
      { 0.0, 1.0, 0.0 },
      { 0.0, 0.0, 1.0 }
    };
    double b[3] = { 0.0, 0.0, 0.0 };
  } magCal;
  bool imuworking = false;
  bool magworking = false;
  unsigned int imuMissCount = 0;
  unsigned int magMissCount = 0;
  unsigned char imuBytes[ICM_READ_SIZE];
  unsigned char magBytes[AK_READ_SIZE];
} icm;

static unsigned char i2cSendByte( unsigned char address, unsigned char reg, unsigned char value ) {
  Wire.beginTransmission( address );
  Wire.write( reg );
  Wire.write( value );
  return Wire.endTransmission( true );
}

//single-register read: write the register address, STOP, then read one byte. Returns false on any I2C error.
static bool i2cReadByte( unsigned char address, unsigned char reg, unsigned char& value ) {
  Wire.beginTransmission( address );
  Wire.write( reg );
  if( Wire.endTransmission( true ) != 0 ) {
    return false;
  }
  if( Wire.requestFrom( address, ( size_t )1, true ) != 1 ) {
    return false;
  }
  value = ( unsigned char )Wire.read();
  return true;
}

//every bank-specific register sits behind REG_BANK_SEL; bank 0 is the default after reset
static unsigned char icmSelectBank( unsigned char bank ) {
  return i2cSendByte( ICM_I2C, ICM_REG_BANK_SEL, bank << 4 );
}

void peripheral_icm20948Loop() {
  static unsigned long lastImuPrint = 0;
  const bool imuPrintDue = millis() - lastImuPrint > 1000;
  if( icm.imuworking ) {
    Wire.beginTransmission( ICM_I2C );
    Wire.write( ICM_READ_ADDRESS );
    //full STOP (not a repeated-START) between the register-address write and the data read - same reason as
    //periph_mpu9250.cpp: WiFi driver tasks can delay the CPU at that transition and break a repeated START
    unsigned char endResult = Wire.endTransmission( true );
    unsigned char reqResult = Wire.requestFrom( ICM_I2C, ICM_READ_SIZE, true );
    if( reqResult == ICM_READ_SIZE ) {
      Wire.readBytes( icm.imuBytes, ICM_READ_SIZE );
      //accel is bytes 0-5, gyro is bytes 6-11 (no temperature bytes in this burst)
      ITRVEC3( q ) FLIGHT_BUFFER.accelInput.f[q] = (signed short)( icm.imuBytes[ q * 2 ] << 8 | icm.imuBytes[ q * 2 + 1 ] );
      FLIGHT_BUFFER.accelUpdate = true;
      ITRVEC3( q ) FLIGHT_BUFFER.gyroInput.f[q] = (signed short)( icm.imuBytes[ q * 2 + 6 ] << 8 | icm.imuBytes[ q * 2 + 7 ] );
      FLIGHT_BUFFER.gyroUpdate = true;
      //same board-mounting sign flips as the MPU9250 driver - COPIED, NOT VERIFIED for this chip.
      //Check with relay_autotune.py `check` before flying.
      FLIGHT_BUFFER.accelInput.x *= -1;
      FLIGHT_BUFFER.accelInput.z *= -1;
      FLIGHT_BUFFER.gyroInput.x  *= -1;
      FLIGHT_BUFFER.gyroInput.z  *= -1;
      icm.imuMissCount = 0;
      if( imuPrintDue ) {
        lastImuPrint = millis();
        DPRINTF( "[P] ICM20948 Accelerometer: Value=[ %.3f, %.3f, %.3f ]\n", FLIGHT_BUFFER.accelInput.x,
            FLIGHT_BUFFER.accelInput.y, FLIGHT_BUFFER.accelInput.z );
        DPRINTF( "[P] ICM20948 Gyroscope: Value=[ %.3f, %.3f, %.3f ]\n", FLIGHT_BUFFER.gyroInput.x,
            FLIGHT_BUFFER.gyroInput.y, FLIGHT_BUFFER.gyroInput.z );
      }
    } else if( ++icm.imuMissCount > 50 ) {
      icm.imuworking = false;
      DPRINTF( "[P] ICM20948 DEBUG: imuworking gave up after %u misses, last endTransmission=%u, requestFrom=%u (want %u)\n",
          icm.imuMissCount, endResult, reqResult, ICM_READ_SIZE );
    }
  } else {
    //once the read gives up, probe once/sec with an address-only transaction to see whether the bus itself is dead
    if( imuPrintDue ) {
      lastImuPrint = millis();
      Wire.beginTransmission( ICM_I2C );
      unsigned char icmProbe = Wire.endTransmission();
      Wire.beginTransmission( AK_I2C );
      unsigned char magProbe = Wire.endTransmission();
      DPRINTF( "[P] ICM20948 DEBUG: post-failure I2C probe ICM=%u, MAG=%u (0=ack, nonzero=no response)\n", icmProbe, magProbe );
    }
    ITRVEC3( q ) FLIGHT_BUFFER.accelInput.f[q] = 0;
    FLIGHT_BUFFER.accelUpdate = false;
    ITRVEC3( q ) FLIGHT_BUFFER.gyroInput.f[q] = 0;
    FLIGHT_BUFFER.gyroUpdate = false;
  }
  if( icm.magworking ) {
    Wire.beginTransmission( AK_I2C );
    Wire.write( AK_READ_ADDRESS );
    Wire.endTransmission( true ); //full STOP - see the note above
    if( Wire.requestFrom( AK_I2C, AK_READ_SIZE, true ) == AK_READ_SIZE ) {
      Wire.readBytes( icm.magBytes, AK_READ_SIZE );
      //discard stale (not DRDY) or overflowed (HOFL) samples
      if( ( icm.magBytes[0] & AK_ST1_DRDY ) && !( icm.magBytes[8] & AK_ST2_HOFL ) ) {
        signed short magAxisRaw[3];
        //AK09916 data registers are little-endian: HXL first, then HXH. Index 0 is ST1, so data starts at index 1.
        ITRVEC3( q ) magAxisRaw[q] = (signed short)( icm.magBytes[ q * 2 + 2 ] << 8 | icm.magBytes[ q * 2 + 1 ] );
        //AK09916 axis mapping relative to the ICM accel/gyro die - COPIED from the MPU9250 driver, NOT VERIFIED.
        FLIGHT_BUFFER.magInput.x = -magAxisRaw[1];
        FLIGHT_BUFFER.magInput.y =  magAxisRaw[0];
        FLIGHT_BUFFER.magInput.z =  magAxisRaw[2];
        //apply calibration matrix: calibrated = A * ( raw - b )
        double magRaw[3];
        ITRVEC3( q ) magRaw[q] = FLIGHT_BUFFER.magInput.f[q] - icm.magCal.b[q];
        ITRVEC3( q ) FLIGHT_BUFFER.magInput.f[q] = icm.magCal.A[q][0] * magRaw[0] + icm.magCal.A[q][1] * magRaw[1] + icm.magCal.A[q][2] * magRaw[2];
        FLIGHT_BUFFER.magUpdate = true;
        icm.magMissCount = 0;
        if( imuPrintDue ) {
          DPRINTF( "[P] AK09916 Magnetometer: Value=[ %.3f, %.3f, %.3f ]\n", FLIGHT_BUFFER.magInput.x,
              FLIGHT_BUFFER.magInput.y, FLIGHT_BUFFER.magInput.z );
        }
      }
    } else if( ++icm.magMissCount > 50 ) {
      icm.magworking = false;
    }
  }
}

void peripheral_icm20948Init() {
  firmware_registerPeripheral( { "icm20948", sizeof( icm.magCal ), sizeof( icm ), &icm, &peripheral_icm20948Init, &peripheral_icm20948Loop } );
  DPRINTF( "[P] Initializing ICM20948\n" );
  icm.imuMissCount = 0;
  Wire.begin( MPU_SDA, MPU_SCL );
  Wire.setTimeOut( 50 );

  //identify the chip before touching it - an ACK alone does not prove this is an ICM-20948
  icmSelectBank( 0 );
  unsigned char whoAmI = 0;
  const bool idOk = i2cReadByte( ICM_I2C, ICM_REG_WHO_AM_I, whoAmI ) && whoAmI == ICM_WHO_AM_I_VALUE;
  DPRINTF( "[P] ICM20948 WHO_AM_I=0x%02x (want 0x%02x)\n", whoAmI, ICM_WHO_AM_I_VALUE );

  if( idOk ) {
    //reset, then wait for the chip to come back before configuring it
    i2cSendByte( ICM_I2C, ICM_REG_PWR_MGMT_1, 0x80 );
    delay( 100 );
    //wake up and select the internal clock (CLKSEL = 1 is the recommended setting)
    i2cSendByte( ICM_I2C, ICM_REG_PWR_MGMT_1, 0x01 );
    delay( 20 );
    //configure ranges in bank 2
    icmSelectBank( 2 );
    i2cSendByte( ICM_I2C, ICM_REG_ACCEL_CONFIG, ICM_ACCEL_FS_4G );
    i2cSendByte( ICM_I2C, ICM_REG_GYRO_CONFIG_1, ICM_GYRO_FS_500DPS );
    icmSelectBank( 0 );
    //ICM's own I2C master off, then expose the AK09916 on the main bus
    i2cSendByte( ICM_I2C, ICM_REG_USER_CTRL, 0x00 );
    i2cSendByte( ICM_I2C, ICM_REG_INT_PIN_CFG, 0x02 );
    icm.imuworking = true;
  } else {
    icm.imuworking = false;
  }
  DPRINTF( "[P] ICM Success Status: %s\n", icm.imuworking ? "Yes" : "No" );

  //magnetometer: confirm its ID, then soft-reset and set continuous mode
  unsigned char akId = 0;
  if( i2cReadByte( AK_I2C, AK_REG_WIA2, akId ) && akId == AK_WHO_AM_I_VALUE ) {
    i2cSendByte( AK_I2C, AK_REG_CNTL3, 0x01 );
    delay( 100 );
    i2cSendByte( AK_I2C, AK_REG_CNTL2, AK_MODE_CONT_100HZ );
    icm.magworking = true;
  } else {
    icm.magworking = false;
  }
  DPRINTF( "[P] AK09916 WHO_AM_I=0x%02x (want 0x%02x)\n", akId, AK_WHO_AM_I_VALUE );
  DPRINTF( "[P] AK Success Status: %s\n", icm.magworking ? "Yes" : "No" );

  //set gains - same convention as periph_mpu9250.cpp (gain = physical units per LSB)
  ITRVEC3( i ) kafenv.cal.accelfilt[i].gain = ICM_ACCEL_SCALE;
  kafenv.cal.accelfilt[2].ofst /= ICM_ACCEL_SCALE;
  ITRVEC3( i ) kafenv.cal.gyrofilt[i].gain = ICM_GYRO_SCALE;
  ITRVEC3( i ) kafenv.cal.magfilt[i].gain = AK_MAG_SCALE;
}

//Pre-flight status accessors for commander.cpp's sensorStatus bitfield - same cross-core telemetry convention
//as periph_mpu9250.cpp (plain bool reads, no synchronization).
bool peripheral_icm20948Working() {
  return icm.imuworking;
}

bool peripheral_icm20948MagWorking() {
  return icm.magworking;
}
