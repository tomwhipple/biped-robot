idf_component_register(
    SRCS "app_main.cpp" "ctrl_task.cpp" "link_task.cpp" "cli.cpp" "imu_sampler.cpp"
         "scs_port_idf.cpp" "cal_store.cpp" "wifi_link.cpp" "obs_dump.cpp"
         "timesync.cpp" "flight_rec.cpp" "net_bench.cpp" "wifi_cli.cpp" "power_rail.cpp"
         "beacon.cpp"
         "pack_sense.cpp" "bench_loop.cpp"
    INCLUDE_DIRS "."
    REQUIRES scsbus linkproto obs policy imu battguard balance gaitplay flightrec fallguard flailguard getup railguard cmdslew wcli walkref benchloop
             driver esp_timer esp_system esp_hw_support nvs_flash freertos
             esp_wifi esp_netif esp_event lwip esp_app_format)
# Power lite reads RAIL_V on the ADC. Only there: esp_adc on the link line replaces
# the weak adc2_wifi_acquire stubs Wi-Fi links against, and a default image must not
# change. It is already part of the build, so a late link is enough (and an `if` in
# REQUIRES would not work: IDF reads those before this variable exists).
if(BIMO_POWER_LITE)
    target_link_libraries(${COMPONENT_LIB} PRIVATE idf::esp_adc)
endif()
# The leg odometry (leg_odom.h). Added late for the same reason: a default image
# must not change. legodom is header only.
if(BIMO_LEG_ODOM)
    target_sources(${COMPONENT_LIB} PRIVATE "leg_odom.cpp")
    target_link_libraries(${COMPONENT_LIB} PRIVATE idf::legodom)
endif()
