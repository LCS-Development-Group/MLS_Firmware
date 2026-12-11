idf_component_register(
    SRCS "task_STP.cpp" "task_COM.cpp" "movement_profile.cpp" "TMC220x.cpp" "AS5600.cpp" "main.cpp" "interface.cpp"

    REQUIRES
    esp_driver_gpio 
    esp_driver_rmt
    
    INCLUDE_DIRS ".")
