idf_component_register(
    SRCS "app_main.c"
         "product/product.c"
         "hal/hal_led.c"
         "hal/hal_button.c"
         "hal/hal_bh1750.c"
         "hal/hal_radar.c"
         "zb/zb_core.c"
         "zb/zb_network.c"
         "zb/zb_cluster.c"
         "zb/zb_sensor.c"
         "zb/zb_ota.c"
    INCLUDE_DIRS "." "product" "hal" "zb" "../common/zcl_utility/include"
)
