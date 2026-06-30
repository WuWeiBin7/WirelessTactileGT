idf_component_register(
    SRCS "main.cpp"
    INCLUDE_DIRS "."
    REQUIRES usb_host_ch34x_vcp usb_host_cdc_acm esp_wifi nvs_flash esp_netif esp_event lwip
)
