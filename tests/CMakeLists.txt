########################################################################
# Unit tests for TypeHelpers.hpp free functions
########################################################################
add_executable(test_type_helpers test_type_helpers.cpp)

target_include_directories(test_type_helpers PRIVATE
    ${CMAKE_SOURCE_DIR}
    ${SoapySDR_INCLUDE_DIRS}
    ${UHD_INCLUDE_DIRS}
    ${Boost_INCLUDE_DIRS}
)

target_link_libraries(test_type_helpers PRIVATE
    ${SoapySDR_LIBRARIES}
    ${UHD_LIBRARIES}
    ${Boost_LIBRARIES}
)

add_test(NAME type_helpers COMMAND test_type_helpers)

########################################################################
# Tests for the UHD-side module (UHDSoapyDevice.cpp) using a fake Soapy driver.
# Each test_uhd_soapy_*.cpp compiles the module source directly and is its own
# executable, so the fake driver registers once per process.
########################################################################
if(BUILD_SOAPY_SUPPORT)
    file(GLOB UHD_SOAPY_TEST_SOURCES CONFIGURE_DEPENDS
        ${CMAKE_CURRENT_SOURCE_DIR}/test_uhd_soapy_*.cpp)
    foreach(test_source ${UHD_SOAPY_TEST_SOURCES})
        get_filename_component(test_name ${test_source} NAME_WE)
        add_executable(${test_name} ${test_source})
        target_include_directories(${test_name} PRIVATE
            ${SOAPY_UHD_INCLUDE_DIRS}
            ${CMAKE_CURRENT_SOURCE_DIR})
        target_compile_definitions(${test_name} PRIVATE ${UHD_FEATURE_DEFS})
        target_link_libraries(${test_name} PRIVATE
            ${UHD_LIBRARIES}
            ${SoapySDR_LIBRARIES})
        add_test(NAME ${test_name} COMMAND ${test_name})
    endforeach()
endif()
