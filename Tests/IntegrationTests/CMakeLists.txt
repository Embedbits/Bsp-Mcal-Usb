#===================== Integration tests configuration ========================#
# Integration tests of Usb module on target (STM32C0: compile and link only). Registered in module
# CMakeLists.txt by IntegrationTesting_AddPath() and created by
# IntegrationTesting_Generate() in "IntegrationTest" build
# (see EmBi_Platform/CMake/IntegrationTesting/README.md).
#
# The test set is independent - target interface (entry point, initialization,
# fault handlers, system reset) is implemented by ItTarget_Usb.c and
# all libraries of the firmware are listed here.

# StartUp calls BspMain() - the entry point of the test firmware is provided by
# the test set (BspMain.h, ItTarget_Usb.c)
if(NOT TARGET BspMain_Lib)
    add_library(BspMain_Lib INTERFACE)
    target_include_directories(BspMain_Lib INTERFACE ${CMAKE_CURRENT_SOURCE_DIR})
endif()

# Both sets are built for every device line: the tests that need the USB_DRD_FS controller are ignored on
# the lines without it, where the "not available" tests of ItTest_Usb.c run instead
IntegrationTesting_Add_Test(
    NAME            Usb
    TEST_SOURCE     ItTest_Usb.c
    SOURCES         ItTarget_Usb.c      # Target interface of the test set
    LINK_LIBS       StartUp_Lib         # Startup code (calls BspMain)
                    Nvic_Lib            # Fault handlers, system reset (ItTarget), SysTick handler
                    Rcc_Lib             # Kernel clock check, SysTick interval of the reference time base
                    Usb_Lib             # Module under test
    TIMEOUT         60
)

# Host mode: needs a full speed device (flash drive, hub) on the USB connector with VBUS (device test is
# ignored without it), see the description in ItTest_UsbHost.c
IntegrationTesting_Add_Test(
    NAME            UsbHost
    TEST_SOURCE     ItTest_UsbHost.c
    SOURCES         ItTarget_Usb.c      # Target interface of the test set
    LINK_LIBS       StartUp_Lib         # Startup code (calls BspMain)
                    Nvic_Lib            # Fault handlers, system reset (ItTarget), SysTick handler
                    Rcc_Lib             # Kernel clock check, SysTick interval of the reference time base
                    Gpio_Lib            # VBUS switch of the board
                    Usb_Lib             # Module under test
    TIMEOUT         60
)
