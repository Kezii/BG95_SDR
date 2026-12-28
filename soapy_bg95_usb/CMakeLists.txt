cmake_minimum_required(VERSION 3.16)
project(bg95UsbSdrSupport LANGUAGES CXX VERSION 1.1.0)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(SoapySDR REQUIRED)
find_package(Threads REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(LIBUSB REQUIRED IMPORTED_TARGET libusb-1.0)

set(BG95_USB_SOURCES
    src/EdlSaharaLoader.cpp
    src/LibusbTransport.cpp
    src/Musb1Transport.cpp
    src/BG95UsbDevice.cpp
    src/Registration.cpp
)

SOAPY_SDR_MODULE_UTIL(
    TARGET bg95UsbSdrSupport
    SOURCES ${BG95_USB_SOURCES}
)

target_include_directories(bg95UsbSdrSupport PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src
)

target_compile_options(bg95UsbSdrSupport PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(bg95UsbSdrSupport PRIVATE
    PkgConfig::LIBUSB
    Threads::Threads
    ${CMAKE_DL_LIBS}
)

add_executable(bg95_edl_load
    src/bg95_edl_load_main.cpp
    src/EdlSaharaLoader.cpp
)
target_include_directories(bg95_edl_load PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src
)
target_compile_options(bg95_edl_load PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(bg95_edl_load PRIVATE
    SoapySDR
    PkgConfig::LIBUSB
    Threads::Threads
    ${CMAKE_DL_LIBS}
)

option(BG95_USB_BUILD_TESTS "Build C++ SoapySDR E2E client test" ON)
if(BG95_USB_BUILD_TESTS)
    add_executable(test_soapy_client tests/test_soapy_client.cpp)
    target_compile_options(test_soapy_client PRIVATE -Wall -Wextra -Wpedantic)
    target_link_libraries(test_soapy_client PRIVATE
        SoapySDR
        Threads::Threads
    )
endif()
