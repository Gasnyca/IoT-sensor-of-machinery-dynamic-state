//zapobiega wielokrotnemu zaciągnięcia tej samej biblioteki przez kompilator
#ifndef MOJA_ADXL345_H
#define MOJA_ADXL345_H

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#include "driver/i2c_master.h"
#include "driver/spi_master.h"
#include "driver/gpio.h"

#define ADXL345_SLAVE_ADDRESS			0x1D
#define ADXL345_ALT_SLAVE_ADDRESS		0x53

#define ADXL345_DEVID				0x00

#define ADXL345_OFSX				0x1E
#define ADXL345_OFSY				0x1F
#define ADXL345_OFSZ				0x20

#define ADXL345_BW_RATE				0x2C

#define ADXL345_POWER_CTL			0x2D
#define ADXL345_INT_ENABLE			0x2E
#define ADXL345_INT_MAP				0x2F
#define ADXL345_INT_SOURCE			0x30
#define ADXL345_DATAFORMAT			0x31
#define ADXL345_DATAX				0x32
#define ADXL345_DATAY				0x34
#define ADXL345_DATAZ				0x36
#define ADXL345_FIFO_CTL			0x38
#define ADXL345_FIFO_STATUS			0x39

#define ADXL345_INT_DATA_READY   0x80
#define CZULOSC 0.00390625
#define GRAWITACJA 9.81

#define ADXL_SPI_MAX_BURST 6

//==================================================================
//SPI I2C
typedef enum { //nowy typ danych
    ADXL_IF_I2C = 0,
    ADXL_IF_SPI = 1
} adxl_if_t;


//Zamiast przekazywac i2c_master_dev_handle_t albo spi_device_handle_t przekazuje ogólny uchyt do adxl 
//struktura mieszczaca rodzaj komunikacji, info o 3/4 przewodowej komunikacji oraz uchyt na wybraną magistrale
typedef struct { 
    adxl_if_t iftype;
    union {
        i2c_master_dev_handle_t i2c;
        spi_device_handle_t     spi;
    } h;

    bool spi_3wire;     // tylko dla SPI: DATA_FORMAT bit D6
} adxl_handle_t; //Definicja zmiennej!!!
//==================================================================

typedef struct {
    uint8_t odr_reg;      // wartość do BW_RATE (0x2C)
    uint8_t range;        // 0..3 -> ±2,4,8,16 g
    bool    full_res;     // FULL_RES bit
    float   lsb_g;        // przeliczenie LSB -> g
} adxl345_config_t;

// BUFORY 1s na surowe dane 
typedef struct {
    int16_t x;
    int16_t y;
    int16_t z;
} Sample_t;

typedef struct {
float gx, gy, gz;
}Results_t;
extern Results_t wyniki_g;

typedef struct {
float RMSx, RMSy, RMSz;
float ZPx, ZPy, ZPz;
float vRMSx, vRMSy, vRMSz;
}parametry;

extern parametry estymaty; //wywołąnie struktury z parametrami

//===============================================================
//Tu zmiana typu uchytu z i2c_master_dev_handle_t na uniwersalny mój adxl_handle_t
esp_err_t send_to_adxl(adxl_handle_t *dev, uint8_t reg_addr, uint8_t data);
esp_err_t receive_from_adxl(adxl_handle_t *dev, uint8_t reg_addr, uint8_t *data);



//Podstawowa konfiguracja:
//ODR=100 (6.25, 12.5, 25,50,100,200,400, 800,1600,3200)
//Range= +-2g (2, 4, 8, 16)
//Rozdzielczosc=1 (pełna rozdzielczosc=1, stala 10bit= 0)
//Measure mode on (measure mode=1, standby mode=0)
esp_err_t configure_adxl(adxl_handle_t *dev, const adxl345_config_t *cfg);

esp_err_t adxl345_read_raw(adxl_handle_t *dev, int16_t *x, int16_t *y, int16_t *z);
esp_err_t adxl345_measure_1s(adxl_handle_t *dev, Sample_t *buf, size_t max_samples, size_t *out_samples);
esp_err_t adxl345_calibrate_offsets(adxl_handle_t *dev_handle, Sample_t *offsets, size_t max_samples, const adxl345_config_t *cfg, Results_t *offset_param);//const adxl345_config_t *cfg
//================================================================

void RMSxyz(const Results_t *wyniki, size_t out_samples, float *RMSx,float *RMSy,float *RMSz);
void ZERO_PEAK(const Results_t *wyniki_g, size_t out_samples);
float adxl345_odr_hz(const adxl345_config_t *cfg);
void acceleration_integration(const Results_t *wyniki_g, Results_t *wyniki_v, size_t out_samples, const adxl345_config_t *config);
void prepare_fft_input_from_accel_X(const Results_t *wyniki_g, size_t samples_count,float *fft_input, size_t FFT_SIZE);

#endif // MOJA_ADXL345_H