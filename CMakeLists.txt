idf_component_register(
  SRCS "src/vista_bus.cpp" "src/ecp_protocol.cpp" "src/helper_funcs.cpp" "src/ecp_log.cpp"
  INCLUDE_DIRS "include"
  REQUIRES esp_driver_uart esp_driver_gpio esp_timer esp_hw_support esp_system freertos hal soc
)
# Only for ECP_BUS_DEBUG_PULSE, and only in the build when the app asks for it.
idf_component_optional_requires(PRIVATE esp_driver_rmt)
