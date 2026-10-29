idf_component_register(
    SRCS app_main.cpp settings.cpp heapmark.cpp net.cpp mic.cpp capture.cpp leds.cpp show.cpp http.cpp ota.cpp
         status.cpp bench.cpp ddp.cpp arbiter.cpp button.cpp hybrid_show.cpp fft_backend.cpp fft_check.cpp
         render_check.cpp
    INCLUDE_DIRS .
    LDFRAGMENTS linker.lf
    REQUIRES prph_core esp_eth esp_netif esp_event esp_http_server app_update esp_app_format nvs_flash
             esp_driver_i2s esp_driver_rmt esp_driver_gpio esp_timer heap esp_rom lwip)

# The same no-contraction float arithmetic as the desktop build of prph_core (see README "Float flags").
target_compile_options(${COMPONENT_LIB} PRIVATE -fno-fast-math -ffp-contract=off)
if(CONFIG_PRPH_SPIKE)
    target_compile_definitions(${COMPONENT_LIB} PRIVATE PRPH_SPIKE=1)
endif()
if(CONFIG_PRPH_DDP)
    target_compile_definitions(${COMPONENT_LIB} PRIVATE PRPH_DDP=1)
endif()
if(CONFIG_PRPH_HYBRID)
    target_compile_definitions(${COMPONENT_LIB} PRIVATE PRPH_HYBRID=1)
endif()
