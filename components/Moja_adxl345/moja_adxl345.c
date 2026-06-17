#include <stdio.h>
#include <string.h>
#include "moja_adxl345.h"
#include "esp_timer.h"
#include <math.h>
#include <float.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

//Funckje zarządzajace zmianą I2C na SPI 
//=====================================================================
//ZAPIS_ZAPIS_ZAPIS_ZAPIS
static esp_err_t adxl_bus_write_u8(adxl_handle_t *dev, uint8_t reg, uint8_t val)
{
    if (dev->iftype == ADXL_IF_I2C) {
		
        uint8_t buf[2] = { reg, val };
        return i2c_master_transmit(dev->h.i2c, buf, sizeof(buf), 1000);
    } else {
        // SPI write: [addr][data]
        // addr: bit7=0 (write), bit6=0 (single)
        uint8_t tx[2] = { (uint8_t)(reg & 0x3F), val }; //maska bitowa bo ty ma byc tylko rejestr urzadzenia a to w SPI sa bity od 0 do 5

		//ESP IDF wymaga opisu transakcji dlatego jest ilosc wysylanych bitow, przekazany jest bufor do wyslania
        spi_transaction_t t = {0}; //tworzy strukture obiektu do jedenj transakcji SPI, WAŻNE by zerowac wszyskie pola bo moga byc tam z dupy ustawsienia po innym przesyle
        t.length = 16;
        t.tx_buffer = tx;
        return spi_device_transmit(dev->h.spi, &t); //aktywuje CS, zegaruje t.length bitów, wysyła dane z tx_buffer po MOSI,
        //(opcjonalnie odbiera po MISO jeśli ustawisz rx_buffer — tu nie odbieram, bo to zapis), puszcza CS.
    }
}
//ODCZYT_ODCZYT_ODCZYT
static esp_err_t adxl_bus_read_u8(adxl_handle_t *dev, uint8_t reg, uint8_t *out)
{
    if (dev->iftype == ADXL_IF_I2C) {
        esp_err_t err = i2c_master_transmit(dev->h.i2c, &reg, 1, 1000);
        if (err != ESP_OK) return err;
        return i2c_master_receive(dev->h.i2c, out, 1, 1000);
    } else {
		
        // SPI read: [addr|0x80][dummy] -> data wraca w drugim bajcie RX
        uint8_t tx[2] = { (uint8_t)(reg | 0x80), 0x00 }; //maska bitowa dba o to zeby dla kazdego przeslanego adresu dodac bit odpowiadajacy za odczyt
        uint8_t rx[2] = {0};

        spi_transaction_t t = {0};
        t.length = 16;
        t.tx_buffer = tx;
        t.rx_buffer = rx; //tu juz nie zero bo mamy odczyt

        esp_err_t err = spi_device_transmit(dev->h.spi, &t);
        if (err != ESP_OK) return err;
        *out = rx[1];
        return ESP_OK;
    }
}
//ODCZYT WIELU BAJTÓW_ODCZYT_WIELU_BAJTÓW
//Czytaj wiele bajtów (len), zaczynjac od start_reg. Ta funckja bedzie do wielu Bajtów dla i2c i spi
static esp_err_t adxl_bus_read_bytes(adxl_handle_t *dev, uint8_t start_reg, uint8_t *buf, size_t len)
{
    if (dev->iftype == ADXL_IF_I2C) {
        esp_err_t err = i2c_master_transmit(dev->h.i2c, &start_reg, 1, 1000); //wysyl zwraca zmienna typu esp_err_t, wysylam adres z którego chce odczytac wartosc
        if (err != ESP_OK) return err;
        return i2c_master_receive(dev->h.i2c, buf, len, 1000); //odczyt zwraca zmienna typu esp_err_t, wysylam adres z którego chce odczytac wartosc
    } else {
		
        // SPI multi-read: [addr|0x80|0x40][dummy...]
        uint8_t tx[1 + ADXL_SPI_MAX_BURST] = {0}; //tu jest w bajtach, ja narazie potrzebuje tylko 1 bajt rejestru i 6 danych
        uint8_t rx[1 + ADXL_SPI_MAX_BURST] = {0};
        if (len > (1 + ADXL_SPI_MAX_BURST)) return ESP_ERR_INVALID_SIZE;

        tx[0] = (uint8_t)(start_reg | 0x80 | 0x40); //jako bezpiecznik ze jest to doczyt wielu bajtów 1 1 x x x x x x

        spi_transaction_t t = {0};
        t.length = (1 + len) * 8; //tu razy 8 bo podaje sie w bitach!
        t.tx_buffer = tx;
        t.rx_buffer = rx;

        esp_err_t err = spi_device_transmit(dev->h.spi, &t);
        if (err != ESP_OK) return err;

        memcpy(buf, &rx[1], len);
        return ESP_OK;
    }
}


//=====================================================================

//esp_err_t i2c_master_transmit(i2c_master_dev_handle_t i2c_dev, const uint8_t *write_buffer, size_t write_size, int xfer_timeout_ms);
//void send_to_adxl(makro, 1 bajt danych)

//==================================================================================
//Przerobione moje pierwotne funkcje tak zeby tylko wołały helpery które obsluguja czy jest to I2C czy SPI
//WYSYŁ_WYSYŁ_WYSYŁ 
esp_err_t send_to_adxl(adxl_handle_t *dev, uint8_t reg_addr, uint8_t data){
	
	esp_err_t err = adxl_bus_write_u8(dev, reg_addr, data);
	
    if (err != ESP_OK) printf("Blad wysylu: %s\n", esp_err_to_name(err)); //esp_err_to_name zmiania kod błedu na tekst do wyswietlenia
    return err; //pozwala wyzej w kodzie uzyc ESP_ERROR_CHECK albo samemu obsłuzyc jakis błąd
	}
	
//ODCZYT_ODCZYT_ODCZYT
esp_err_t receive_from_adxl(adxl_handle_t *dev, uint8_t reg_addr, uint8_t *data){
	
	esp_err_t err = adxl_bus_read_u8(dev, reg_addr, data);
    if (err != ESP_OK) printf("Blad odczytu: %s\n", esp_err_to_name(err));
    return err; //pozwala wyzej w kodzie uzyc ESP_ERROR_CHECK albo samemu obsłuzyc jakis błąd
    }
//===================================================================================

//===================================================================================
//Funkcja do odczytu surowych danych

esp_err_t adxl345_read_raw(adxl_handle_t *dev, int16_t *x, int16_t *y, int16_t *z){
	
	//W tersji z 2 typami komunkacji adres startowy przekazywany jest do funkcji dalej która ona juz ustawia adres poczatku odczytu.
    uint8_t buf[6];
    esp_err_t err = adxl_bus_read_bytes(dev, ADXL345_DATAX, buf, sizeof(buf));
    if (err != ESP_OK) printf("Blad odczytu burstu danych: %s\n", esp_err_to_name(err));
    return err;

    *x = (int16_t)((buf[1] << 8) | buf[0]);
    *y = (int16_t)((buf[3] << 8) | buf[2]);
    *z = (int16_t)((buf[5] << 8) | buf[4]);
    return ESP_OK;
}
//===========================================================================
//===========================================================================
//KONFIGURAJCA_KONFIGURACJA ()
esp_err_t configure_adxl(adxl_handle_t *dev, const adxl345_config_t *cfg){
	esp_err_t err;
    uint8_t data_format = 0;
    uint8_t devid = 0;
	err = receive_from_adxl(dev, ADXL345_DEVID, &devid);
	if (err != ESP_OK) return err;
	if (devid != 0xE5) {
    	printf("ADXL345: zly DEVID: 0x%02X (oczekiwano 0xE5)\n", devid);
    	return ESP_FAIL;
	}
    
    // 1. Ustaw BW_RATE (0x2C)
    err = send_to_adxl(dev, ADXL345_BW_RATE, cfg->odr_reg);
    if (err != ESP_OK) return err;
    
    // 2. POWER_CTL – MEASURE=1 (bit D3)
    err = send_to_adxl(dev, ADXL345_POWER_CTL, 0x08);
    if (err != ESP_OK) return err;
    //-----------------------------------------------------------------------//
    // 3. Ustaw DATA_FORMAT (0x31)
    // FULL_RES bit (D3)
    if (cfg->full_res) {
        data_format |= (1 << 3);      // FULL_RES = 1
    }
    // JUSTIFY = 0 (right-justified) -> nic nie ustawiamy w D2
    // RANGE (D1..D0)
    data_format |= (cfg->range & 0x03);
    
    if (dev->iftype == ADXL_IF_SPI) {
    	if (dev->spi_3wire) data_format |= (1 << 6);   // 3-wire
    	else                data_format &= ~(1 << 6);  // 4-wire
	} else {
    data_format &= ~(1 << 6); // dla porządku w I2C 0b1_0_111111 negacja daje wszedzie 1 a przesuniety jest zerem!
	}
    
    printf("DATA FORMAT: %d", data_format);
    
    err = send_to_adxl(dev, ADXL345_DATAFORMAT, data_format);
    if (err != ESP_OK) return err;
 //---------------------------------------------------------------------------//   
        // 4. Ustawia ze przerwanie od data_ready ma byc na pinie nr. 1
    err = send_to_adxl(dev, ADXL345_INT_MAP, 0x7F);
    if (err != ESP_OK) return err;
    
    
     // 5. Włącz przerwanie tylko od Data_Ready  (0x2E)
    err = send_to_adxl(dev, ADXL345_INT_ENABLE, 0x80);
    if (err != ESP_OK) return err;
    

    //Na próbe czy dobrze ustawiło baudrate
    uint8_t bw = 0;
ESP_ERROR_CHECK(receive_from_adxl(dev, ADXL345_BW_RATE, &bw));
printf("BW_RATE = 0x%02X\n", bw);
    
    return ESP_OK;  	
}




 esp_err_t adxl345_measure_1s(adxl_handle_t *dev, Sample_t *buf, size_t max_samples, size_t *out_samples){
	
    //esp_err_t err;
    size_t n = 0;
    vTaskDelay(pdMS_TO_TICKS(200));
    uint64_t start_us = esp_timer_get_time();

    while ((esp_timer_get_time() - start_us) < 1000000ULL && n < max_samples) //[pomyslecczy nie sterowac tylko czasem 
    {
		//printf("\nJest git przed petla \n");
      	//uint8_t int_src = 0;
        
		if (gpio_get_level(16)==1){
			esp_err_t err =adxl345_read_raw(dev,&buf[n].x, &buf[n].y, &buf[n].z);
			if (err != ESP_OK) {
                return err;
            }
			n++;
		}
		
		
        /*  // 1. sprawdź INT_SOURCE
        err = receive_from_adxl(dev, ADXL345_INT_SOURCE, &int_src);
        if (err != ESP_OK) {
            return err;
        }
	
        
        if (int_src & ADXL345_INT_DATA_READY) {
   			err = adxl345_read_raw(dev,&buf[n].x, &buf[n].y, &buf[n].z);
   			n++;
   			
    		if (err != ESP_OK){ return err;}
    	
    		
		}
		*/
		
    }
    uint64_t koniec=esp_timer_get_time();
    printf("Start: %llu Zakonczenie: %llu Roznica: %llu  \n", start_us, koniec,koniec-start_us);
    

    if (out_samples) {
        *out_samples = n;
    }
    

    return ESP_OK;
}

/*esp_err_t adxl345_measure_1s(i2c_master_dev_handle_t dev, Sample_t *buf, size_t max_samples, size_t *out_samples){
	
    
    size_t n = 0;
    uint64_t start_us = esp_timer_get_time();
   

    while ((esp_timer_get_time() - start_us) < 1000000ULL && n < max_samples) //[pomyslecczy nie sterowac tylko czasem 
    {
        uint8_t int_src = 0;

        // 1. sprawdź INT_SOURCE
        receive_from_adxl(dev, ADXL345_INT_SOURCE, &int_src);
        
	
        
        if (int_src & ADXL345_INT_DATA_READY) {
   			adxl345_read_raw(dev,&buf[n].x, &buf[n].y, &buf[n].z);
   			n++;
   			}
   		
    		
		}
		uint64_t po_petli=esp_timer_get_time();
		printf("Czasy z 1s petli, przed:%llu po: %llu", start_us, po_petli);
    

    if (out_samples) {
        *out_samples = n;
    }

    return ESP_OK;
}
*/
/*
        // 2. jeśli DATA_READY, odczytaj XYZ
        if (int_src & ADXL345_INT_DATA_READY) {
            int16_t x, y, z;
            err = adxl345_read_raw(dev, &x, &y, &z);
            if (err != ESP_OK) {
                return err;
            }

            buf[n].x = x;
            buf[n].y = y;
            buf[n].z = z;
            n++;
        }
        */

        // Można tu dodać małe opóźnienie, jeśli CPU ma za dużo roboty,
        // np. vTaskDelay(1); w wersji z FreeRTOS.
#define ADXL345_OFSX 0x1E
#define ADXL345_OFSY 0x1F
#define ADXL345_OFSZ 0x20

esp_err_t adxl345_calibrate_offsets(adxl_handle_t *dev_handle, Sample_t *offsets, const size_t max_samples, const adxl345_config_t *cfg, Results_t *offset_param)
{
    //const size_t MAX_SAMPLES = ADXL_MAX_SAMPLES;
    //static Sample_t buf[ADXL_MAX_SAMPLES];

    size_t samples_offset = 0;
    esp_err_t err = adxl345_measure_1s(dev_handle, offsets, max_samples, &samples_offset);
    if (err != ESP_OK || samples_offset == 0) {
        return err != ESP_OK ? err : ESP_FAIL;
    }

    int32_t sumx = 0, sumy = 0, sumz = 0;
    for (size_t i = 0; i < samples_offset; ++i) {
        sumx += offsets[i].x;
        sumy += offsets[i].y;
        sumz += offsets[i].z;
    }

    float avg_x = (float)sumx / (float)samples_offset;
    float avg_y = (float)sumy / (float)samples_offset;
    float avg_z = (float)sumz / (float)samples_offset;

    float X0g = avg_x*CZULOSC*GRAWITACJA;
    float Y0g = avg_y*CZULOSC*GRAWITACJA;
    float Z0g = avg_z*CZULOSC*GRAWITACJA;        
     
	printf("\nOffset average: %f, %f, %f",X0g, Y0g, Z0g);
	
 

    offset_param->gx = X0g;
    offset_param->gy = Y0g;
    offset_param->gz = Z0g;

    printf("ADXL offset reg: X=%f, Y=%f, Z=%f\n", offset_param->gx, offset_param->gy, offset_param->gz);

   // ESP_ERROR_CHECK(send_to_adxl(dev_handle, ADXL345_OFSX, (uint8_t)ofsx));
   //ESP_ERROR_CHECK(send_to_adxl(dev_handle, ADXL345_OFSY, (uint8_t)ofsy));
   //ESP_ERROR_CHECK(send_to_adxl(dev_handle, ADXL345_OFSZ, (uint8_t)ofsz));

    return ESP_OK;
}



void RMSxyz(const Results_t *dane, size_t out_samples, float *RMSx,float *RMSy,float *RMSz){
  float sumx=0;
  float sumy=0;
  float sumz=0;
  
  for(size_t i=0 ; i<out_samples ; i++)
  {
    sumx+=(dane[i].gx*dane[i].gx);
    sumy+=(dane[i].gy*dane[i].gy);
    sumz+=(dane[i].gz*dane[i].gz);
    
    //printf("%u: X-> %f SumaX: %.4f Y->%f SumaY: %.4f Z-> %f SumaZ: %.4f \n", i, dane[i].gx,sumx, dane[i].gy,sumy, dane[i].gz, sumz);
    }
    printf("RMSx: %.4f RMSy: %.4f RMSz: %.4f \n",sumx/out_samples, sumy/out_samples, sumz/out_samples);
    *RMSx=sqrtf(sumx/out_samples);
    *RMSy=sqrtf(sumy/out_samples);
    *RMSz=sqrtf(sumz/out_samples);
   	//printf("RMSx: %.4f RMSy: %.4f RMSz: %.4f \n",*RMSx, *RMSy, *RMSz);
 
}

void ZERO_PEAK(const Results_t *wyniki_g, size_t out_samples){
	float maxx=-FLT_MAX;
 	float maxy=-FLT_MAX;
 	float maxz=-FLT_MAX;
 	for(size_t i=0 ; i<out_samples ; i++)
  	{
    	if(wyniki_g[i].gx > maxx) maxx=wyniki_g[i].gx;
    	if(wyniki_g[i].gy > maxy) maxy=wyniki_g[i].gy;
    	if(wyniki_g[i].gz > maxz) maxz=wyniki_g[i].gz;
  	}
  	//printf("Max X: %f,Max Y: %f,Max Z: %f\n",maxx,maxy,maxz);
  	estymaty.ZPx=maxx;
  	estymaty.ZPy=maxy;
  	estymaty.ZPz=maxz;
}
float adxl345_odr_hz(const adxl345_config_t *cfg)
{
    switch (cfg->odr_reg & 0x0F) {  // dolne 4 bity w BW_RATE
        case 0x06: return 6.25f;
        case 0x07: return 12.5f;
        case 0x08: return 25.0f;
        case 0x09: return 50.0f;
        case 0x0A: return 100.0f;
        case 0x0B: return 200.0f;
        case 0x0C: return 400.0f;
        case 0x0D: return 800.0f;
        case 0x0E: return 1600.0f;
        case 0x0F: return 3200.0f;
        default:   return 0.0f;   // nieznane / wyłączone
    }
}

void acceleration_integration(const Results_t *wyniki_g, Results_t *wyniki_v, size_t out_samples, const adxl345_config_t *config){
	
	if (out_samples == 0) {
        return;
    }
    //Warunek poczatkowy na starcie]
    wyniki_v[0].gx=0.0f;
    wyniki_v[0].gy=0.0f;
    wyniki_v[0].gz=0.0f;
    
	float h=1.0f/adxl345_odr_hz(config);
	printf("Wielkosc kroku h: %f\n", h);
	
	for(size_t i=0;i<(out_samples-1);i++){
		wyniki_v[i+1].gx = wyniki_v[i].gx + h * 0.5f * (wyniki_g[i].gx + wyniki_g[i+1].gx);
        wyniki_v[i+1].gy = wyniki_v[i].gy + h * 0.5f * (wyniki_g[i].gy + wyniki_g[i+1].gy);
        wyniki_v[i+1].gz = wyniki_v[i].gz + h * 0.5f * (wyniki_g[i].gz + wyniki_g[i+1].gz);
	}
	for(size_t i=0;i<50;i++){
		printf("%u.Wartosc predkosci X: %f Wartosc predkosci Y: %f Wartosc predkosci Z: %f\n",i ,wyniki_v[i].gx, wyniki_v[i].gy,wyniki_v[i].gz);
	}
	
}
/*@param[inout] data: input/output complex array. An elements located: Re[0], Im[0], ... Re[N-1], Im[N-1]
 *               result of FFT will be stored to this array.
 	przykładowo wygląda to tak data = { Re[0], Im[0], Re[1], Im[1], ..., Re[N-1], Im[N-1] }
 	moje wyniki z danej osi gx,gy itp są traktowane jako cześć rzeczywista a w cześciu urojonej wstawiam 0.
 	Powstała tablica ma byc typu float. Jest to zrobione jako normalna tablica tylko funkcja FFT która je dostaje
 	traktuje to jako tablice typu complex
 	
 * @param[in] N: Number of complex elements in input array
 * @param[in] w: pointer to the sin/cos table
 */
void prepare_fft_input_from_accel_X(const Results_t *wyniki_g, size_t samples_count,float *fft_input, size_t FFT_SIZE){
	// Bierzemy min(samples_count, FFT_SIZE)
	
    size_t N =FFT_SIZE; //Zabezpieczenie przed wyjsciem z tablicy wyników wyniki.g oraz przed wyjsciem za rozmiar tablicy FFT
    
    // N nie może być większe niż liczba próbek
    if ((size_t)N > samples_count) {
        N = samples_count;
    }
//////////////////////////////////////////////
//N-realna ilosc danych, od N do FFT_SIZE jest wypelnione zerami
//////////////////////////////////////////////
 	//Wypelnienie tablicy 
 	
     for ( size_t i = 0; i < N; i++) {
        fft_input[2*i]= wyniki_g[i].gx;  // Re
        fft_input[2*i + 1] = 0.0f;       // Im
    }
    
// Jeśli N < FFT_SIZE – wyzeruj resztę
    for (int i = N; i < FFT_SIZE; i++) {
        fft_input[2*i]     = 0.0f;
        fft_input[2*i + 1] = 0.0f;
    }
/* 
    float fs=1600;
    //Test czy fft działa dobrze
    for (int n = 0; n < N; n++) {
    float t = (float)n / fs;
    float x = 0.2f * sinf(2.0f * M_PI * 100.0f * t); // 100 Hz, amp 0.2
    fft_input[2*n]   = x;
    fft_input[2*n+1] = 0.0f;
}
*/

    //xTaskNotifyGive(fft_task_handle); //cos tu tego nie widzi a task bez tego tez sie uruhcamia
}

