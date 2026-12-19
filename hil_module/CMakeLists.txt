if(CONFIG_RM_SENTRY_HIL_MUJOCO)
  set(CMAKE_C_STANDARD 11)
  set(CMAKE_CXX_STANDARD 20)
  set(CMAKE_C_EXTENSIONS ON)
  set(CMAKE_CXX_EXTENSIONS ON)

  zephyr_library()
  zephyr_library_sources_ifdef(CONFIG_RM_SENTRY_HIL_CAN drivers/sim/sim_can.c)
  zephyr_library_sources_ifdef(CONFIG_RM_SENTRY_HIL_IMU drivers/sim/sim_imu.c)
  zephyr_library_sources_ifdef(CONFIG_RM_SENTRY_HIL_ASYNC_UART drivers/sim/sim_uart_async.c)
  target_sources(native_simulator INTERFACE ${CMAKE_CURRENT_SOURCE_DIR}/drivers/sim/sim_udp_bottom.c)
  target_sources(native_simulator INTERFACE ${CMAKE_CURRENT_SOURCE_DIR}/drivers/sim/sim_tty_bottom.c)

  # On unmodified skywalker_code main, SKYWALKER_IMU_BMI088 depends on BMI08X.
  # When BMI08X is disabled for native_sim, compile skywalker_code's bmi088_imu.cpp
  # here so Bmi088Imu binds cleanly to our Zephyr sensor driver without editing skywalker_code.
  if(CONFIG_RM_SENTRY_HIL_IMU AND NOT CONFIG_SKYWALKER_IMU_BMI088)
    if(NOT DEFINED SKYWALKER_CODE_SRC OR "${SKYWALKER_CODE_SRC}" STREQUAL "")
      set(SKYWALKER_CODE_SRC "${ZEPHYR_SKYWALKER_MODULE_DIR}")
    endif()
    zephyr_library_sources(${SKYWALKER_CODE_SRC}/drivers/imu/bmi088_imu.cpp)
    zephyr_library_include_directories(${SKYWALKER_CODE_SRC}/include)
  endif()
endif()
