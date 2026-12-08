# C++ only: the TraceKit device (commands, topics) and app_main. The C core is in components/furuta.
idf_component_register(SRCS main.cpp
                       PRIV_REQUIRES furuta TraceKit esp_system)
