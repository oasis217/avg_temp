if(CONFIG_AVG_TEMP)
    zephyr_library()
    zephyr_library_sources(drivers/sensor/avg_temp.c)
endif()