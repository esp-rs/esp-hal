/* Code in the Espressif radio blobs that has to run from RAM. */
*( .phyiram  .phyiram.*)
*( .iram1  .iram1.*)
*( .high_perf_code_iram* )
*( .isr_iram* )
*( .conn_iram* )
*( .sleep_iram* )

#IF !ESP_HAL_CONFIG_PLACE_WIFI_FAST_PATH_IN_FLASH
/* Wi-Fi code that runs from RAM for performance only. Otherwise `esp_hal_text_radio.x` places it in
   flash. */
*( .wifi0iram  .wifi0iram.*)
*( .wifirxiram  .wifirxiram.*)
*( .wifislprxiram  .wifislprxiram.*)
*( .wifislpiram  .wifislpiram.*)
*( .wifiextrairam.* )
*( .coexiram.* )
*( .coexsleepiram* )
*( .wifiorslpiram* )
#ENDIF
