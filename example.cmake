if (TARGET tinyusb_device)
    add_executable(hello_usb src/platforms/controller.c src/tentacle.c)
    target_include_directories(hello_usb PRIVATE include)
    target_link_libraries(hello_usb pico_stdlib hardware_pwm hardware_clocks m)
    # Apply strict diagnostics to application code, not SDK implementation units.
    set_source_files_properties(src/platforms/controller.c src/tentacle.c PROPERTIES
        COMPILE_OPTIONS "-Wall;-Wextra;-Wpedantic;-Wconversion;-Wsign-conversion;-Wshadow;-Wundef;-Wformat=2")
    pico_enable_stdio_usb(hello_usb 1)
    pico_enable_stdio_uart(hello_usb 0)
    pico_add_extra_outputs(hello_usb)
    example_auto_set_url(hello_usb)
elseif(PICO_ON_DEVICE)
    message(FATAL_ERROR "TinyUSB device support is required")
endif()
