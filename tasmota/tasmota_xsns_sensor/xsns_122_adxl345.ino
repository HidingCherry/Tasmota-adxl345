/*
  xsns_122_adxl345.ino - ADXL345 acceleration sensor support for Tasmota
  Only SPI has been implemented yet!
*/


#ifdef USE_SPI
#ifdef USE_ADXL345

#define XSNS_122                      122

#ifndef ADXL345SPI_SPI_SPEED
  #define ADXL345SPI_SPI_SPEED          10000000     // 1 MHz, datasheet max 5 MHz
#endif

// Registers
#define ADXL345_REG_DEVID          0x00  // R, returns 0xE5
#define ADXL345_REG_BW_RATE        0x2C
#define ADXL345_REG_POWER_CTL      0x2D
#define ADXL345_REG_DATAX0         0x32  // DATAX0..DATAZ1, 6 bytes in total

// Command byte bits
#define ADXL345SPI_CMD_READ        0b10000000  // bit 7: 1 = read
#define ADXL345SPI_CMD_MB          0b01000000  // bit 6: multiple-byte

// Register values
#define ADXL345SPI_DEVID_VALUE     0xE5
#define ADXL345_RATE_100HZ         0x0A  // BW_RATE, 100 Hz output data rate
#define ADXL345_PCTL_MEASURE       0x08  // POWER_CTL bit 3

#define ADXL345_REG_DATA_FORMAT    0x31
#define ADXL345_REG_DATA_FORMAT_SELFTEST     0b10000000  // D7: SELF_TEST (force)
#define ADXL345_REG_DATA_FORMAT_SPI          0b01000000  // D6: SPI (3-wire)
#define ADXL345_REG_DATA_FORMAT_INTINVERT    0b00100000  // D5: INT_INVERT
#define ADXL345_REG_DATA_FORMAT_FULLRES      0b00001000  // D3: FULL_RES (max 13 bit)
#define ADXL345_REG_DATA_FORMAT_JUSTIFY      0b00000100  // D2: JUSTIFY (left (MSB))
#define ADXL345_REG_DATA_FORMAT_RANGE16      0b00000011  // D1 + D0: +-16g
#define ADXL345_REG_DATA_FORMAT_RANGE8       0b00000010  // D1 + D0: +-8g
#define ADXL345_REG_DATA_FORMAT_RANGE4       0b00000001  // D1 + D0: +-4g
#define ADXL345_REG_DATA_FORMAT_RANGE2       0b00000000  // D1 + D0: +-2g


// Full-resolution scale: 3.9 mg/LSB, stored as 39 (x0.1 mg) to stay in integer maths
#define ADXL345_MG_PER_LSB_X10     39
#define ADXL345_LSB_PER_G          256

#define ACCEL_RESOLUTION           3  // float precision
#define GRAV_RESOLUTION            2  // float precision

struct {
  bool found  = false;
} Adxl345;

struct {
  int16_t raw_x   = 0;
  int16_t raw_y   = 0;
  int16_t raw_z   = 0;
} Adxl345_values;


void Adxl345_Init(void) {
  if (PinUsed(GPIO_ADXL345_SPICS) && (SPI_MOSI_MISO == TasmotaGlobal.spi_enabled)) {
    pinMode(Pin(GPIO_ADXL345_SPICS), OUTPUT);
    digitalWrite(Pin(GPIO_ADXL345_SPICS), HIGH);
    SPI.begin();

    if (ADXL345SPI_DEVID_VALUE != Adxl345_ReadReg(ADXL345_REG_DEVID)) {
      AddLog(LOG_LEVEL_DEBUG, PSTR("ADXL: ADXL345 SPI not found with CS GPIO %d"), Pin(GPIO_ADXL345_SPICS));
      return;
    }

    Adxl345_WriteReg(ADXL345_REG_DATA_FORMAT, ADXL345_REG_DATA_FORMAT_FULLRES);
    Adxl345_WriteReg(ADXL345_REG_BW_RATE, ADXL345_RATE_100HZ);
    Adxl345_WriteReg(ADXL345_REG_POWER_CTL, ADXL345_PCTL_MEASURE);

    Adxl345.found = true;
    AddLog(LOG_LEVEL_INFO, PSTR("ADXL345: SPI initialised"));
  }
}


void Adxl345_WriteReg(uint8_t reg, uint8_t value) {
  if (PinUsed(GPIO_ADXL345_SPICS)) {                                            // SPI variant
    SPI.beginTransaction(SPISettings(ADXL345SPI_SPI_SPEED, MSBFIRST, SPI_MODE3));
    digitalWrite(Pin(GPIO_ADXL345_SPICS), LOW);

    SPI.transfer(reg);
    SPI.transfer(value);

    digitalWrite(Pin(GPIO_ADXL345_SPICS), HIGH);
    SPI.endTransaction();
  }
}

uint8_t Adxl345_ReadReg(uint8_t reg) {
  uint8_t value;
  if (PinUsed(GPIO_ADXL345_SPICS)) {                                            // SPI variant
    SPI.beginTransaction(SPISettings(ADXL345SPI_SPI_SPEED, MSBFIRST, SPI_MODE3));
    digitalWrite(Pin(GPIO_ADXL345_SPICS), LOW);

    SPI.transfer(ADXL345SPI_CMD_READ | reg);
    value = SPI.transfer(0x00);

    digitalWrite(Pin(GPIO_ADXL345_SPICS), HIGH);
    SPI.endTransaction();
  }
  return value;
}

void Adxl345_ReadBurst(uint8_t reg, uint8_t *buf, uint8_t len) {
  if (PinUsed(GPIO_ADXL345_SPICS)) {                                            // SPI variant
    SPI.beginTransaction(SPISettings(ADXL345SPI_SPI_SPEED, MSBFIRST, SPI_MODE3));
    digitalWrite(Pin(GPIO_ADXL345_SPICS), LOW);

    SPI.transfer(ADXL345SPI_CMD_READ | ADXL345SPI_CMD_MB | reg);
    for (uint8_t i = 0; i < len; i++) {
      buf[i] = SPI.transfer(0x00);
    }

    digitalWrite(Pin(GPIO_ADXL345_SPICS), HIGH);
    SPI.endTransaction();
  }
}


void Adxl345_ReadSaveValues(void) {
  if (!Adxl345.found) { return; }

  uint8_t buf[6];
  Adxl345_ReadBurst(ADXL345_REG_DATAX0, buf, sizeof(buf));

  Adxl345_values.raw_x = (int16_t)(buf[0] | (buf[1] << 8));
  Adxl345_values.raw_y = (int16_t)(buf[2] | (buf[3] << 8));
  Adxl345_values.raw_z = (int16_t)(buf[4] | (buf[5] << 8));
}

void Adxl345_Show(bool json) {
  if (!Adxl345.found) { return; }

  struct {
    float sum = (float)((int32_t)(Adxl345_values.raw_x + Adxl345_values.raw_y + Adxl345_values.raw_z) * ADXL345_MG_PER_LSB_X10) / 1000;
    float x   = (float)((int32_t)Adxl345_values.raw_x * ADXL345_MG_PER_LSB_X10) / 1000;
    float y   = (float)((int32_t)Adxl345_values.raw_y * ADXL345_MG_PER_LSB_X10) / 1000;
    float z   = (float)((int32_t)Adxl345_values.raw_z * ADXL345_MG_PER_LSB_X10) / 1000;
  } values_ms2;

  struct {
    float sum = (float)(Adxl345_values.raw_x + Adxl345_values.raw_y + Adxl345_values.raw_z) / ADXL345_LSB_PER_G;
    float x   = (float)Adxl345_values.raw_x / ADXL345_LSB_PER_G;
    float y   = (float)Adxl345_values.raw_y / ADXL345_LSB_PER_G;
    float z   = (float)Adxl345_values.raw_z / ADXL345_LSB_PER_G;
  } values_g;

  if (json) {
    ResponseAppend_P(
      PSTR(
        ",\"ADXL345\":{\"∑ m/s²\":%*_f, \"X m/s²\":%*_f, \"Y m/s²\":%*_f, \"Z m/s²\":%*_f, \"∑ g\":%*_f, \"X g\":%*_f, \"Y g\":%*_f, \"Z g\":%*_f}"
      ),
      ACCEL_RESOLUTION, &values_ms2.sum, ACCEL_RESOLUTION, &values_ms2.x, ACCEL_RESOLUTION, &values_ms2.y, ACCEL_RESOLUTION, &values_ms2.z,
      GRAV_RESOLUTION,  &values_g.sum,   GRAV_RESOLUTION,  &values_g.x,   GRAV_RESOLUTION,  &values_g.y,   GRAV_RESOLUTION,  &values_g.z
      );
  }

#ifdef USE_WEBSERVER
  else {
    WSContentSend_PD(
      PSTR(
        "{s}ADXL345 ∑{m}%*_f m/s²  %*_f g{e}"
        "{s}ADXL345 X{m}%*_f m/s²  %*_f g{e}"
        "{s}ADXL345 Y{m}%*_f m/s²  %*_f g{e}"
        "{s}ADXL345 Z{m}%*_f m/s²  %*_f g{e}"
      ),
      ACCEL_RESOLUTION, &values_ms2.sum, GRAV_RESOLUTION, &values_g.sum,
      ACCEL_RESOLUTION, &values_ms2.x,   GRAV_RESOLUTION, &values_g.x,
      ACCEL_RESOLUTION, &values_ms2.y,   GRAV_RESOLUTION, &values_g.y,
      ACCEL_RESOLUTION, &values_ms2.z,   GRAV_RESOLUTION, &values_g.z
      );
  }
#endif  // USE_WEBSERVER

}


/*********************************************************************************************\
 * Interface
\*********************************************************************************************/

bool Xsns122(uint32_t function) {
  if (!PinUsed(GPIO_ADXL345_SPICS)) { return false; }
  bool result = false;

  switch (function) {
    case FUNC_INIT:
      Adxl345_Init();
      break;
    case FUNC_EVERY_SECOND:
      Adxl345_ReadSaveValues();
      break;
    case FUNC_JSON_APPEND:
      Adxl345_Show(true);
      break;
#ifdef USE_WEBSERVER
    case FUNC_WEB_SENSOR:
      Adxl345_Show(false);
      break;
#endif
  }
  return result;
}

#endif  // USE_ADXL345
#endif  // USE_SPI
