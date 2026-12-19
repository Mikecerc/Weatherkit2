idf_component_register(SRCS "weather.cpp" "VectorMap.cpp" "hal/Ubx.cpp" INCLUDE_DIRS "." PRIV_REQUIRES lvgl__lvgl)
target_compile_features(${COMPONENT_LIB} PUBLIC cxx_std_17)
