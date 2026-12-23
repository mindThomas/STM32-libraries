set(LIBRARY_NAME STM32F4_InputCapture)
set(LIBRARY_DEPENDENCIES
    HAL::STM32::F4::TIM
    HAL::STM32::F4::TIMEx
    HAL::STM32::F4::DMA
    HAL::STM32::F4::RCC
    HAL::STM32::F4::GPIO
    HAL::STM32::F4::CORTEX
    HAL::STM32::F4::FLASH
    CMSIS::STM32::F4)
set(LIBRARY_SOURCES InputCapture.cpp)

message("       -- ${LIBRARY_NAME}")

add_library(${LIBRARY_NAME} INTERFACE)
target_sources(${LIBRARY_NAME} INTERFACE ${LIBRARY_SOURCES})
target_link_libraries(${LIBRARY_NAME} INTERFACE ${LIBRARY_DEPENDENCIES})
get_filename_component(INCLUDE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/.." ABSOLUTE)
target_include_directories(${LIBRARY_NAME} INTERFACE ${INCLUDE_PATH})

# Defines STM32F4_INPUTCAPTURE_USE_DEBUG when option is enabled
add_library_option_with_dependency(${LIBRARY_NAME} DEBUG Debug)
