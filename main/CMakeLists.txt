idf_component_register(
    SRCS "main.c" "wifi_mqtt.c" # list the source files of this component
    INCLUDE_DIRS        # optional, add here public include directories
    PRIV_INCLUDE_DIRS   # optional, add here private include directories
    REQUIRES Moja_adxl345 nvs_flash esp_wifi esp_netif esp_event mqtt driver esp-dsp spiffs # optional, list the public requirements (component names)
    PRIV_REQUIRES       # optional, list the private requirements
)