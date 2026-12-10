# Un archivo fuente bien comentado y una página HTML embebida en flash.
idf_component_register(
    SRCS "main.c"
    INCLUDE_DIRS "."
    EMBED_TXTFILES "index.html"
    PRIV_REQUIRES esp_driver_gpio esp_driver_ledc esp_driver_i2c
                  esp_wifi esp_event esp_netif esp_http_server
                  nvs_flash esp_timer mbedtls esp-tls mqtt lwip heap
)
