#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <stdbool.h>
#include <unistd.h>
#include <string.h>
#include "hal/gpio_types.h"
#include "sdkconfig.h"
#include "esp_log.h"
#include "driver/i2c_master.h"
#include "moja_adxl345.h"
#include "wifi_mqtt.h"
#include "driver/spi_master.h"

#include "freertos/event_groups.h"
#include "esp_system.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_log.h"
#include "nvs_flash.h"

#include "lwip/err.h"
#include "lwip/sys.h"

#include "mqtt_client.h"
#include "driver/gpio.h"  // Do obsługi przerwań GPIO
#include "esp_intr_alloc.h"  // Do alokacji przerwań
#include "esp_dsp.h"
#include "dsps_fft2r.h"
#include "math.h"
#include "complex.h"
#include <inttypes.h>
#include "esp_spiffs.h"



//----------SPI-------------------
	//=================================================================
	//PRZED URUCHOMIENIEM
	#define ADXL_USE_SPI   1   // 0 = I2C, 1 = SPI
	#define ADXL_SPI_3WIRE 0   // tylko gdy SPI: 0=4-wire, 1=3-wire
	//=================================================================
#define ADXL_SPI_HOST  SPI2_HOST
#define PIN_NUM_MOSI  11
#define PIN_NUM_MISO  13
#define PIN_NUM_SCLK  12
#define PIN_NUM_CS    10
//---------------------------

#define SCL_IO_PIN 9
#define SDA_IO_PIN 8
#define MASTER_FREQUENCY CONFIG_I2C_MASTER_FREQUENCY
#define I2C_SPEED 200000
// "-1" dla automatycznego wyboru, pozostałe to I2C_NUM_0 lub IN2_NUM_1
#define PORT_NUMBER -1
#define LENGTH 48
#define DEVICE_ADRESS 0x53
#define ADXL_MAX_ODR_HZ   3200
#define ADXL_MEAS_TIME_S  1
#define ADXL_MAX_SAMPLES ((ADXL_MAX_ODR_HZ * ADXL_MEAS_TIME_S))

// co ile robić 1-sekundowy pomiar (tu: 60 000 ms = 1 minuta)
#define MEAS_INTERVAL_MS  60000
#define GRAWITACJA 9.81

#define ADXL345_INT1_PIN 16

//zmiec potem rozmiar na 2048*2
#define FFT_SIZE 1024
#define PI 3.14159265358979323846



static float fft_input[FFT_SIZE * 2];    // Re[0], Im[0], ..., Re[N-1], Im[N-1]
static float fft_sincos[FFT_SIZE * 2];
static float window[FFT_SIZE * 2]; // Próbki zespolone (Re[0], Im[0], ..., Re[N-1], Im[N-1])
static float fft_mag[FFT_SIZE/2+1];
static float fft_mag_v[FFT_SIZE/2+1];   // okno Hann
float window_cg=0.0f;   //srednia wartosc o ile okno Hann obniza amplitude

static const char *TAG = "MAIN";


//"Uchwyt" magistrali
i2c_master_bus_handle_t bus_handle; //fizycznie tworzy uchwyt  na magistrale na pina SDA, SCL (trzyma, piny, zegary, konfig)

//"Uchwyt" urządzenia ADXL345
static adxl_handle_t adxl; //moj uchwyt który wybiera uchwyt i2c/SPI w zaleznosci od wyboru komunikacji

//Konfiguracja domyślna adxl345
adxl345_config_t config = {
        .odr_reg  = 0x0D,   //100=0x0A, 200=0x0B do testow bylo 0D
        .range    = 0x00,   // 0x00=±2g, 0x01=±4g, 0x02=±8g, 0x03=±16g było 03 przy testach dc bez dc i do testu okna hann
        .full_res = true,
        .lsb_g    = 0.00390625f, // 4 mg/LSB
    };
    
   
  // BUFORY 1s na surowe dane 
Sample_t sample[ADXL_MAX_SAMPLES];  
Sample_t sample_offset[ADXL_MAX_SAMPLES];
Results_t offset_param;



parametry estymaty;

////////////////////////////////////Uchwyty do tasków

static TaskHandle_t sender_task_handle = NULL;
static TaskHandle_t fft_task_handle=NULL;
//static TaskHandle_t measurement_task_handle = NULL;


///////////////////////////////////Prototypy tasków i funkcji
static void init_task(void *arg);
static void measurement_task(void *arg);
static void sender_task(void *arg);
static void wifi_mqtt_task(void *arg);
static void calculate(const Sample_t *samples, size_t count);
static void fft_task(void *arg);

//static void mqtt_start(void); 

void generate_sincos_table(float *table, int N) {
    for (int i = 0; i < N; i++) {
        table[i] = cos(2 * PI * i / N);   // część cosinusowa
        table[i + N] = sin(2 * PI * i / N); // część sinusowa
    }
}
//================================================================
//INICJALIZACJA_I2C
static void init_i2c(void)
{
    ESP_LOGI(TAG, "Inicjalizacja I2C");
    
    //Konfiguracja szyny I2C
	i2c_master_bus_config_t i2c_bus_config = {
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .i2c_port = PORT_NUMBER,
        .scl_io_num = SCL_IO_PIN,
        .sda_io_num = SDA_IO_PIN,
        .glitch_ignore_cnt = 7,
    };
    
    ESP_ERROR_CHECK(i2c_new_master_bus(&i2c_bus_config, &bus_handle)); //konfiguracja magistrali z parametrami wyzej ustawionymi

    ESP_LOGI(TAG, "Dodawanie ADXL345 do magistrali I2C"); 
    i2c_device_config_t dev_cfg = {.dev_addr_length = I2C_ADDR_BIT_LEN_7, .device_address  = DEVICE_ADRESS, .scl_speed_hz = I2C_SPEED}; //dodanie adxl345 do magistrali

    //Dodanie urzadzenia do magistrali, uchwyt jest wewnatrz uniwersalnego uchytu adxl
    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus_handle, &dev_cfg, &adxl.h.i2c));

    adxl.iftype = ADXL_IF_I2C;
    adxl.spi_3wire = false; // bez znaczenia w I2C, ale ustawiamy jasno
}
//================================================================
//INICJALIZACJA_SPI
static void init_spi(void)
{
    ESP_LOGI(TAG, "Inicjalizacja SPI");

    spi_bus_config_t buscfg = {
        .sclk_io_num = PIN_NUM_SCLK,
        .mosi_io_num = PIN_NUM_MOSI,
        .miso_io_num = PIN_NUM_MISO,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = 64
    };

    // uruchamiasz magistralę na danym kontrolerze (SPI2_HOST)
    ESP_ERROR_CHECK(spi_bus_initialize(ADXL_SPI_HOST, &buscfg, SPI_DMA_CH_AUTO));

    spi_device_interface_config_t devcfg = {
        .clock_speed_hz = 1 * 1000 * 1000,  // startowo 1 MHz
        .mode = 3,                          // ADXL345 zwykle mode 3
        .spics_io_num = PIN_NUM_CS,         // CS wybiera układ
        .queue_size = 1
    };

    //Dodanie urzadzenia do magistrali, uchwyt jest wewnatrz uniwersalnego uchytu adxl
    ESP_ERROR_CHECK(spi_bus_add_device(ADXL_SPI_HOST, &devcfg, &adxl.h.spi));

    adxl.iftype = ADXL_IF_SPI;
    adxl.spi_3wire = (ADXL_SPI_3WIRE ? true : false);
}

void app_main(void)
{

    if (ADXL_USE_SPI) {
        init_spi();
    } else {
        init_i2c();
    }

    ESP_LOGI(TAG, "Inicjalizacja ADXL345");
    ESP_ERROR_CHECK(configure_adxl(&adxl, &config));
    
 	//Konfiguracja przerwan w ESP32
 	gpio_config_t io_conf;
    io_conf.intr_type = GPIO_INTR_DISABLE; //przerwanie gdy zmieni sie z 0 na 1
    io_conf.mode = GPIO_MODE_INPUT;
    io_conf.pin_bit_mask = ((1ULL<<ADXL345_INT1_PIN));
    io_conf.pull_down_en = 0;
    io_conf.pull_up_en = 0;
    gpio_config(&io_conf);
    
   // gpio_install_isr_service(0);
 	//gpio_isr_handler_add(ADXL345_INT1_PIN, gpio_isr_handler, NULL);
 	
 	
 	ESP_LOGI(TAG, "ESP_WIFI_MODE_STA");
    wifi_init_sta();      // teraz w osobnym module
	adxl345_calibrate_offsets(&adxl, sample_offset, ADXL_MAX_SAMPLES, &config, &offset_param);
	xTaskCreate(init_task, "init_task", 4096, NULL, 10, NULL);
	ESP_LOGI("APP", "Starting FFT example");
    
}

// ----------------- Task inicjalizacji -----------------
static void init_task(void *arg)
{
   // esp_err_t err; //jakbym kiedsys chcial recznie obslugiwac konkretny blad przy inicjalizacjach

    

    ESP_LOGI(TAG, "Tworzenie tasków: measurement, sender, wifi_mqtt");

    // Task pomiarowy – priorytet trochę wyższy niż domyślny
    xTaskCreate(measurement_task, "measurement_task", 4096, NULL, 5, NULL);

    // Task wysyłania na serwer (szkielet – później go wypełnisz)
   xTaskCreate(sender_task, "sender_task", 4096, NULL, 4, &sender_task_handle);

    // Task Wi-Fi + MQTT (szkielet – później go wypełnisz)
    xTaskCreate(wifi_mqtt_task, "wifi_mqtt_task", 4096, NULL, 4, NULL);
	xTaskCreate(fft_task, "fft_task", 4096, NULL, 4, &fft_task_handle);

    ESP_LOGI(TAG, "Inicjalizacja zakonczona, usuwam init_task");
    
    dsps_fft2r_init_fc32(NULL, FFT_SIZE);
    
    //Maximum size of the FFT must be setup in menuconfig
	dsps_gen_w_r2_fc32(fft_sincos, FFT_SIZE);
	
	//Inicjalizacja okna Hann do FFT
	//pierwsze bylo tutaj potemc zat mowil ze zle i mam to miec stworzone dla realnej liczby fft_sample
	dsps_wind_hann_f32(window, FFT_SIZE);
	
    vTaskDelete(NULL);  // Usuwanie niepotrzebnego potem taska
}

// ----------------- Task pomiaru: 1 s co minutę -----------------

static void measurement_task(void *arg)
{
    ESP_LOGI(TAG, "measurement_task start");

    for (;;) {
		//vTaskDelay(pdMS_TO_TICKS(500));
		//esp_err_t err=adxl345_calibrate_offsets(dev_handle, sample_offset, ADXL_MAX_SAMPLES, &config, &offset_param);
		//vTaskDelay(pdMS_TO_TICKS(500));
		
        size_t samples = 0; //dobre do uzycia potem z rozmairem tablic??
        //dla jest domyślnie ma 32b, uzywa tego typu sizeof(), podobno tak sie w C to uzywa
		
        // 1. Pomiar ~1 s (używa DATA_READY, sample_buf, ADXL_MAX_SAMPLES)
     esp_err_t 	err = adxl345_measure_1s(&adxl, sample, ADXL_MAX_SAMPLES, &samples);
        
        if (err == ESP_OK) {
            ESP_LOGI(TAG, "Pomiar gotowy, probek: %u\n", (unsigned)samples);
			
    		for (uint16_t i = 0; i < 10; ++i) {
        		//float xg = sample[i].x;
       			//float yg = sample[i].y;
       			//float zg = sample[i].z;
        		//printf("%u: X = %0.4f m/s^2, Y = %0.4f m/s^2, Z = %0.4f m/s^2\n",i, xg, yg, zg);
        		//printf("%u: X = %0.4f LSB, Y = %0.4f LSB, Z = %0.4f LSB\n",i, xg, yg, zg);
        		printf("%u: X = %d LSB, Y = %d LSB, Z = %d LSB\n",i, sample[i].x, sample[i].y, sample[i].z);
    		}
    		
            //  Oblicz estymaty (RMS itp.) – na razie placeholder
            calculate(sample, samples);


       	 	} else {
            ESP_LOGE(TAG, "Blad pomiaru: %s", esp_err_to_name(err));
       		 }
        
        uint32_t samples_fft = samples;
		if (samples_fft > FFT_SIZE) samples_fft = (uint32_t)FFT_SIZE;
			
        
        xTaskNotify(fft_task_handle, samples_fft, eSetValueWithOverwrite);
		//if (fft_task_handle != NULL) {
		//	xTaskNotifyGive(fft_task_handle);
		
		//	}else {
        //    ESP_LOGE(TAG, "Blad pomiaru: %s", esp_err_to_name(err));
       // }
     
        
        //Po przeliczeniach uruchamiam task z wysyłem na serwer
       	xTaskNotifyGive(sender_task_handle);
        
      
       
        
        
        
        
        
        // 4. Czekamy do następnego pomiaru (tu: 1 minuta)
        vTaskDelay(pdMS_TO_TICKS(MEAS_INTERVAL_MS));
    }
}

 // ----------------- Task wysyłania na serwer (MQTT) -----------------

static void sender_task(void *arg)
{
    ESP_LOGI(TAG, "sender_task start");

    for (;;) {
        // Czekaj na powiadomienie z measurement_task
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

        esp_mqtt_client_handle_t client = wifi_mqtt_get_client();

        if (client == NULL) {
            ESP_LOGW("MQTT", "client == NULL, jeszcze nie gotowy");
            continue;
        }

        char payload[256];
        
int len = snprintf(payload, sizeof(payload),
                   "{"
                   "\"RMSx\": %.3f, \"RMSy\": %.3f, \"RMSz\": %.3f, "
                   "\"ZPx\": %.3f, \"ZPy\": %.3f, \"ZPz\": %.3f, "
                   "\"vRMSx\": %.3f, \"vRMSy\": %.3f, \"vRMSz\": %.3f"
                   "}",
                   estymaty.RMSx, estymaty.RMSy, estymaty.RMSz,
                   estymaty.ZPx, estymaty.ZPy, estymaty.ZPz,
                   estymaty.vRMSx, estymaty.vRMSy, estymaty.vRMSz);

if (len < 0 || len >= sizeof(payload)) {
    ESP_LOGE("MQTT", "payload truncated or error in snprintf");
}

        int msg_id = esp_mqtt_client_publish(
            client,
            "wibro/rms",
            payload,
            0,   // auto length
            1,   // QoS
            0    // retain
        );

        ESP_LOGI("MQTT", "published msg_id=%d, payload=%s", msg_id, payload);
    }
}

// ----------------- Task Wi-Fi + MQTT -----------------

static void wifi_mqtt_task(void *arg)
{
    ESP_LOGI(TAG, "wifi_mqtt_task start");

    // Tu w przyszłości:
    //  - inicjalizacja Wi-Fi (esp_netif_init, wifi_init_sta itp.)
    //  - inicjalizacja klienta MQTT (esp_mqtt_client_init/start)
    //  - obsługa reconnectów

    for (;;) {
        // Możesz tu np. sprawdzać status połączenia, logować itp.
        vTaskDelay(pdMS_TO_TICKS(5000));
    }
}

// ----------------- Placeholder na obliczenia estymat -----------------

static void calculate(const Sample_t *sample_LSB, size_t samples_count)
{
	//Musialem zrobic static z max rozmiarem bo mialem stackover flow
	static Results_t wyniki_g[ADXL_MAX_SAMPLES];
	static Results_t wyniki_v[ADXL_MAX_SAMPLES];
	
	for (size_t i = 0; i < samples_count; ++i) {
        		wyniki_g[i].gx = (sample_LSB[i].x*config.lsb_g*GRAWITACJA)-offset_param.gx;
       			wyniki_g[i].gy = (sample_LSB[i].y*config.lsb_g*GRAWITACJA)-offset_param.gy;
       			wyniki_g[i].gz = (sample_LSB[i].z*config.lsb_g*GRAWITACJA)-offset_param.gz;
       			
        		//printf("%u: X = %0.4f m/s^2, Y = %0.4f m/s^2, Z = %0.4f m/s^2\n",i, wyniki_g[i].gx, wyniki_g[i].gy, wyniki_g[i].gz);
        	
    		}
    		for (size_t i = 0; i < 50; ++i) {
        		printf("%u: X = %0.4f m/s^2, Y = %0.4f m/s^2, Z = %0.4f m/s^2\n",i, wyniki_g[i].gx, wyniki_g[i].gy, wyniki_g[i].gz);
    		}
///*//Usuwanie stalej DC z probek przyspieszen
	float mean_x=0, mean_y=0, mean_z=0;
	for(size_t i=0;i<samples_count; i++){
		mean_x+=wyniki_g[i].gx;
		mean_y+=wyniki_g[i].gy;
		mean_z+=wyniki_g[i].gz;
	}
	mean_x=mean_x/(float)samples_count;
	mean_y=mean_y/(float)samples_count;
	mean_z=mean_z/(float)samples_count;
	
	for(size_t i=0;i<samples_count; i++){
		wyniki_g[i].gx -= mean_x;
		wyniki_g[i].gy -= mean_y;
		wyniki_g[i].gz -=mean_z;
	}
	for (size_t i = 0; i < 50; ++i) {
		printf("%u: X = %0.4f m/s^2, Y = %0.4f m/s^2, Z = %0.4f m/s^2\n",i, wyniki_g[i].gx, wyniki_g[i].gy, wyniki_g[i].gz);
	}
		
  	
	acceleration_integration(wyniki_g, wyniki_v,samples_count,&config);
	
	//RMS z przyspieszeń
	RMSxyz(wyniki_g, samples_count, &estymaty.RMSx,&estymaty.RMSy,&estymaty.RMSz);
	//ESP_LOGI(TAG, "RMSx=%.4f RMSy=%.4f RMSz=%.4f\n", estymaty.RMSx,estymaty.RMSy,estymaty.RMSz);
	
	//RMS z prędkosci
	printf("\nPREDKOSCI\n");
	RMSxyz(wyniki_v, samples_count, &estymaty.vRMSx,&estymaty.vRMSy,&estymaty.vRMSz);
	
	//Wartośc maksymalna z przyspieszeń
	ZERO_PEAK(wyniki_g, samples_count);
    //ESP_LOGI(TAG,"Max X: %fMax Y: %fMax Z: %f\n",estymaty.ZPx,estymaty.ZPy,estymaty.ZPz);
    
	printf("aRMSx:%f,aRMSy:%f,aRMSz:%f\n",estymaty.RMSx,estymaty.RMSy,estymaty.RMSz);
	printf("aZPx:%f,aZPy:%f,aZPz:%f\n",estymaty.ZPx,estymaty.ZPy,estymaty.ZPz);
	printf("vRMSx:%f,vRMSy:%f,vRMSz:%f\n",estymaty.vRMSx,estymaty.vRMSy,estymaty.vRMSz);
	
	
	
	
//static float fft_input[FFT_SIZE * 2];    // Re[0], Im[0], ..., Re[N-1], Im[N-1]
//static float fft_sincos[FFT_SIZE * 2]; 

	// *** TU przygotowujesz dane do FFT ***
    prepare_fft_input_from_accel_X(wyniki_g, samples_count, fft_input, FFT_SIZE);
   /* for(size_t i=0; i<5;i++){
		
	printf("Przygotowane dane Re:%f Im:%f\n", fft_input[2*i], fft_input[2*i+1]);
	}
	*/
    
    ESP_LOGI(TAG, "calculate(): dostalem %u probek do analizy", samples_count);
}
///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
static void fft_task(void *arg)
{
    ESP_LOGI("FFT", "fft_task start");
    uint32_t samples_fft = 0;

    for (;;) {

        xTaskNotifyWait(0, 0, &samples_fft, portMAX_DELAY);
		float dfs = adxl345_odr_hz(&config)/FFT_SIZE;
/////////////////////////////
//	RMS z FFT BEZ okna Hann//
/////////////////////////////

        esp_err_t err = dsps_fft2r_fc32_ae32_(fft_input, FFT_SIZE, fft_sincos);
        if (err != ESP_OK) {
            ESP_LOGE("FFT", "FFT error (bez okna): %d", err);
            continue;
        }
        dsps_bit_rev_fc32(fft_input, FFT_SIZE);
        

        float amplituda = 0.0f;
		float sum = 0.0f;
		
		for (int k = 0; k <= FFT_SIZE/2; k++) {
   	 		amplituda = fft_input[2*k]*fft_input[2*k] + fft_input[2*k+1]*fft_input[2*k+1];// X[k]^2
   	 		if(k==0 || k==FFT_SIZE/2){ sum += amplituda;
    		}else{ sum += 2 * amplituda;
    		}
		}
			
		float RMS_fft = sqrtf(sum / (FFT_SIZE * samples_fft)); //RMS na podstawie wyników FFT

//////////////////////////////////////////////////
//PRZELICZANIE AMPLITUD na dobra jednostke
printf("Amplitudy przyspieszen\n");
		amplituda = 0.0f;
		sum = 0.0f;
		for (int k = 0; k <= FFT_SIZE/2; k++) {
		    amplituda = sqrtf(fft_input[2*k]*fft_input[2*k] + fft_input[2*k+1]*fft_input[2*k+1]);// X[k]

            if (k == 0 || k==FFT_SIZE/2) {
                fft_mag[k] = (amplituda / (float)samples_fft);
            } else {
                fft_mag[k] = 2*(amplituda / (float)samples_fft);
            }

            // jeśli nie chcesz spamować, ogranicz np. do pierwszych 50 Hz:
            if (k <= FFT_SIZE/2) {
                //printf("%d: %f Hz -> A_peak: %f m/s^2\n", k, k * dfs, fft_mag[k]);
            }
            printf("%f	%f\n",k * dfs,fft_mag[k]);
        }
        
		
/*	
//Test RMS Z OBLICZONYCH AMPLITUD W M/S2
float RMS_amplituda=0;
 float sumA2 = 0.0f;
    for (int k = 1; k < FFT_SIZE/2; k++) {  // pomijamy DC = 0
        float A = fft_mag[k];
        sumA2 += 0.5f * A * A;
    }
    RMS_amplituda=sqrtf(sumA2*samples_fft/FFT_SIZE); //normalizacja probek bo okno jest z sample_fft a nie FFT_SIZE
    printf("\nRMS z FFT z amplitud: %f\n",RMS_amplituda);
*/
  
///////////////////////////////////////////////////////////////////////////////////////
// RMS prędkości
		 float sum_v=0;
		 for (int k = 1; k <= FFT_SIZE/2; k++) {  // od 1, bo k=0 to DC
		 float f=dfs*k; //czestotliwosc danej amplitudy
		 float omega=2.0f*M_PI*f;
		 float A_v=fft_mag[k]/omega;
		 sum_v+=A_v*A_v*0.5;
		 }
		 float vFFT_RMS=sqrtf(sum_v*samples_fft/FFT_SIZE);
		 printf("Predkosc z calki: %f, Predkosc z FFT: %f \n", estymaty.vRMSx, vFFT_RMS);

////////////////////////
//Amplitudy predkosci
printf("Amplitudy predkosci\n");
for (size_t k = 0; k <= FFT_SIZE/2; k++){
	float f=dfs*k;
	float omega=2.0f*M_PI*f;
	fft_mag_v[k]= fft_mag[k]/omega;
	
	printf("%f	%f\n",f, fft_mag_v[k]);
	//printf("%d: %f Hz -> V_peak: %f m/s\n", k, f, v);
}

/*
//RMS proba 2, liczy te same wyniki, ejst git!!!!	 
		float sum_vv=0;
		for (int k = 25; k <= FFT_SIZE/2; k++) { //pomijamy DC
   	 		float x2 = fft_input[2*k]*fft_input[2*k] + fft_input[2*k+1]*fft_input[2*k+1];// X[k]^2
   	 		float f = dfs * k;
   	 		float omega = 2.0f * M_PI * f;
   	 		
   	 		if(k==FFT_SIZE/2){ sum_vv += x2 / (omega * omega);
    		}else{ sum_vv += 2.0f * x2 / (omega * omega);
    		}
		}
		float vFFT_RMS2 = sqrtf( sum_vv / (FFT_SIZE * samples_fft) );
		printf("Predkosc z calki: %f, Predkosc z FFT: %f \n", estymaty.vRMSx, vFFT_RMS2);
*/	
		

    }
    
}
