idf_component_register(SRCS "payload_helper.cpp" "dog_finder_app.cpp" "adxl345.cpp" "main.cpp" "modem.cpp" INCLUDE_DIRS "."
    PRIV_REQUIRES esp_driver_i2c esp_driver_gpio esp_driver_uart esp_timer esp_hw_support
                  esp_event esp_http_client esp_netif esp_wifi)

set(supabase_ca_file "${CMAKE_CURRENT_SOURCE_DIR}/../supabase-ca.pem")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${supabase_ca_file}")
file(READ "${supabase_ca_file}" supabase_ca_pem)
file(CONFIGURE OUTPUT supabase_ca.h
    CONTENT [=[constexpr char supabase_ca_pem[] = R"pem(@supabase_ca_pem@)pem";
]=]
    @ONLY)
target_include_directories(${COMPONENT_LIB} PRIVATE "${CMAKE_CURRENT_BINARY_DIR}")
