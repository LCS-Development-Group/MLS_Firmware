idf_component_register(
    SRCS "movement_profile.cpp" "TMC220x.cpp" "AS5600.cpp" "main.cpp" "interface.cpp" "stepper.cpp"

    REQUIRES
    esp_driver_gpio 
    esp_driver_rmt
    
    INCLUDE_DIRS ".")
