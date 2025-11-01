idf_component_register(
    SRCS "src/lin_err.c"
         "src/lin_tl.c"
         "src/lin_master.c"
    INCLUDE_DIRS "include"
    PRIV_INCLUDE_DIRS "src"
    REQUIRES
    PRIV_REQUIRES driver
                  esp_driver_gpio
                  esp_driver_uart
)
