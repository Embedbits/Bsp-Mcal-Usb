#======================== Unit tests configuration ============================#
# Unit tests of Usb module. Registered in module CMakeLists.txt by
# UnitTesting_AddPath() and created by UnitTesting_Generate() in "UnitTest"
# build (see EmBi_Platform/CMake/UnitTesting/README.md).
#
# The test set is independent - it lists everything it needs: code under test,
# mocked headers, host emulation of the target and libraries built for host.

get_filename_component(USB_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../.." ABSOLUTE)
get_filename_component(MCAL_DIR "${USB_DIR}/.." ABSOLUTE)

# The same test source on every device line: the tests that need the USB_DRD_FS controller are ignored
# on the lines without it (see Test_Usb.c)
UnitTesting_Add_Test(
    NAME            Usb
    TEST_SOURCE     Test_Usb.c
    UUT_SOURCES     ${USB_DIR}/Usb.c
                    ${USB_DIR}/Usb_Ep.c
                    ${USB_DIR}/Usb_Pma.c
                    ${USB_DIR}/Usb_Xfer.c
                    ${USB_DIR}/Usb_Host.c
    MOCK_HEADERS    ${MCAL_DIR}/Rcc/Rcc_Port.h
                    ${MCAL_DIR}/Nvic/Nvic_Port.h
                    ${MCAL_DIR}/Gpio/Gpio_Port.h
                    ${MCAL_DIR}/Crs/Crs_Port.h
    INCLUDE_DIRS    ${USB_DIR}
                    ${MCAL_DIR}/Rcc
                    ${MCAL_DIR}/Nvic
                    ${MCAL_DIR}/Gpio
                    ${MCAL_DIR}/Crs
    LINK_LIBS       ut_RegMem                           # Registers in host memory
                    ut_CmsisHost                        # CMSIS core intrinsics on host
    FORCE_INCLUDES  ${UNIT_TESTING_CMSIS_HOST_HEADER}   # Replaces cmsis_gcc.h
    HOST_LIBS       Ral_Lib                             # ST LL compiled for host
    COVERAGE_EXCLUDE ".*/Ral/.*"
)
