/**
 * \author Mr.Nobody
 * \file ItTest_Usb.c
 * \ingroup Usb
 * \brief Integration tests of Universal Serial Bus (USB) module on target.
 *
 * Usb module runs on the target with real dependent modules (no mocks). Every test case runs after
 * system reset of the target. Target specific code (entry point, initialization, fault handlers) is
 * in ItTarget_Usb.c.
 *
 * Tests without a host (registers of the real controller, endpoint status toggling, packet memory,
 * pull-up) run with any board. The enumeration test needs the USB connector of the board (PA11 / PA12)
 * connected to a USB host (PC) - it is ignored if no host starts the enumeration within a few seconds.
 * The test firmware answers the enumeration through the Usb module only (vendor specific device
 * 1209:0001 with two bulk endpoints, no driver needed - the host shows an unknown device).
 *
 * STM32C0: only STM32C071 has the USB_DRD_FS controller. Every test is defined on every device line
 * (the test runner ignores preprocessor conditions): the body of a test that needs the controller is
 * ignored on the lines without USB_DRD_FS, where the "not available" tests run instead (default
 * configuration with unused pins, every function returns USB_REQUEST_ERROR). The kernel clock is
 * HSIUSB48, the reference time base is SysTick (1 ms interrupt of the RCC module, Cortex-M0+ has no
 * DWT cycle counter). The tests are only compiled and linked for STM32C0 (no STM32C0 board in the
 * inventory), they were never run on hardware and need no USB cable except the enumeration test.
 */

/* ============================= INCLUDES =================================== */
#include "unity.h"                          /* Unity testing framework        */
#include "IntegrationTesting.h"             /* Integration testing on target  */
#include "Usb_Port.h"                       /* Module under test              */
#include "Rcc_Port.h"                       /* Kernel clock check, SysTick    */
#include "Nvic_Port.h"                      /* SysTick handler                */
#include "Stm32_usb.h"                      /* USB registers                  */
#include "Stm32_crs.h"                      /* CRS registers                  */
#include "Stm32_pwr.h"                      /* PWR registers                  */
/* ============================= TYPEDEFS =================================== */

/* ======================= FORWARD DECLARATIONS ============================= */

#if defined(USB_DRD_FS)
static void                 ItUsb_Init                  ( usb_ClkSource_t clkSource,
                                                          const usb_Callbacks_t * const callbacks );
static void                 ItUsb_Init_RefTime          ( void );
static uint32_t             ItUsb_Get_ElapsedMs         ( uint32_t startCnt );
static void                 ItUsb_SysTickHandler        ( void );
static volatile uint32_t *  ItUsb_Get_ChepReg           ( uint32_t epNum );
static void                 ItUsb_Open_Ep               ( usb_EpAddr_t epAddr,
                                                          usb_EpType_t epType,
                                                          usb_EpMaxPacket_t maxPacket );

static void                 ItUsb_ResetCallback         ( usb_PeriphId_t usbId );
static void                 ItUsb_SetupCallback         ( usb_PeriphId_t usbId,
                                                          const usb_SetupPacket_t * const setupPacket );
static void                 ItUsb_XferCallback          ( usb_PeriphId_t usbId,
                                                          usb_EpAddr_t epAddr,
                                                          usb_DataCnt_t xferCnt,
                                                          usb_XferResult_t xferResult );
static void                 ItUsb_Send_Control          ( const uint8_t * data,
                                                          uint32_t dataLen,
                                                          uint32_t requestedLen );
#endif /* USB_DRD_FS */

/* ========================= SYMBOLIC CONSTANTS ============================= */

/** Message of the tests ignored on the device lines without the USB_DRD_FS controller */
#define IT_USB_NO_DRD_MSG                   "MCU without USB_DRD_FS"

#if defined(STM32C0)
/** Clock source of the kernel clock of the tests (HSIUSB48, 48 MHz) */
#define IT_USB_CLK_SRC                      ( USB_CLK_SOURCE_HSIUSB48 )

/** RCC identification of the kernel clock of the tests */
#define IT_USB_RCC_ID                       ( RCC_PERIPH_USB_HSIUSB48 )
#else
/** Clock source of the kernel clock of the tests (HSI48, 48 MHz) */
#define IT_USB_CLK_SRC                      ( USB_CLK_SOURCE_HSI48 )

/** RCC identification of the kernel clock of the tests */
#define IT_USB_RCC_ID                       ( RCC_PERIPH_USB_HSI48 )
#endif /* STM32C0 */

/** SysTick interval of the reference time base [ms] */
#define IT_USB_SYSTICK_INTERVAL_MS          ( 1u )

/** Packet memory offset of the word access test (behind the buffer descriptor table of the 8 endpoints) */
#define IT_USB_PMA_TEST_OFFSET              ( 0x100u )

/** Size of the packet memory access word in bytes */
#define IT_USB_WORD_SIZE                    ( 4u )

/** Count of bits of a byte */
#define IT_USB_BYTE_BITS                    ( 8u )

/** Count of the words of the packet memory access test */
#define IT_USB_PMA_TEST_WORDS               ( 4u )

/** First word of the packet memory access test, every next word is increased by \ref IT_USB_PMA_TEST_STEP */
#define IT_USB_PMA_TEST_PATTERN             ( 0x01020304u )

/** Increment of the pattern between two words of the packet memory access test */
#define IT_USB_PMA_TEST_STEP                ( 0x10101010u )

/** Time in which the host shall start the enumeration after the connection (first SETUP packet) */
#define IT_USB_HOST_DETECT_MS               ( 3000u )

/** Time in which the host shall finish the enumeration (device configured) after the first bus reset */
#define IT_USB_ENUMERATION_MS               ( 10000u )

/** Bound of the loops waiting for the host [loops]: the longest wait (IT_USB_ENUMERATION_MS at 48 MHz, at least
 *  10 clocks per loop) takes less than 48 million loops, so the bound never ends a wait earlier */
#define IT_USB_WAIT_LOOPS                   ( 1000000000u )

/** Kernel clock required by the controller */
#define IT_USB_KERNEL_CLK_HZ                ( 48000000u )

/** Address of the bulk IN endpoint of the test device */
#define IT_USB_EP_BULK_IN                   ( USB_EP_ADDR_IN( 1u ) )

/** Address of the bulk OUT endpoint of the test device */
#define IT_USB_EP_BULK_OUT                  ( USB_EP_ADDR_OUT( 1u ) )

/*------------------------- Standard request codes ----------------------------*/

#define IT_USB_REQ_GET_STATUS               ( 0x00u )
#define IT_USB_REQ_CLEAR_FEATURE            ( 0x01u )
#define IT_USB_REQ_SET_ADDRESS              ( 0x05u )
#define IT_USB_REQ_GET_DESCRIPTOR           ( 0x06u )
#define IT_USB_REQ_GET_CONFIGURATION        ( 0x08u )
#define IT_USB_REQ_SET_CONFIGURATION        ( 0x09u )
#define IT_USB_REQ_GET_INTERFACE            ( 0x0Au )
#define IT_USB_REQ_SET_INTERFACE            ( 0x0Bu )

/** Descriptor types (high byte of wValue of GET_DESCRIPTOR) */
#define IT_USB_DESC_DEVICE                  ( 0x01u )
#define IT_USB_DESC_CONFIGURATION           ( 0x02u )

/** Request recipient endpoint (bmRequestType bits 4:0) and the mask of the recipient */
#define IT_USB_RECIPIENT_MASK               ( 0x1Fu )
#define IT_USB_RECIPIENT_ENDPOINT           ( 0x02u )

/** Feature selector ENDPOINT_HALT */
#define IT_USB_FEATURE_ENDPOINT_HALT        ( 0x00u )

/** Size of the buffer for data stage replies */
#define IT_USB_REPLY_SIZE                   ( 2u )

/** Endpoint address in wIndex of an endpoint request (low byte) */
#define IT_USB_INDEX_EP_MASK                ( 0xFFu )

/** Value of the only configuration of the test device */
#define IT_USB_CONFIG_VALUE                 ( 1u )

/** Maximal packet size of the endpoint 0 and of the bulk endpoints of the test device */
#define IT_USB_MAX_PACKET                   ( 64u )

/** Interrupt IN endpoint of the endpoint register test: number and maximal packet size */
#define IT_USB_EP_INT_NUM                   ( 2u )
#define IT_USB_EP_INT_MAX_PACKET            ( 8u )

/** Size of the packet of the packet memory test (not a multiple of the word size) */
#define IT_USB_TX_LEN                       ( 13u )

/** Fields of the buffer descriptor: address mask, count mask and position, NUM_BLOCK position */
#define IT_USB_BD_ADDR_MASK                 ( 0x0000FFFFu )
#define IT_USB_BD_COUNT_MASK                ( 0x03FF0000u )
#define IT_USB_BD_COUNT_POS                 ( 16u )
#define IT_USB_BD_NBLK_POS                  ( 26u )

/*--------------------------- Descriptor fields -------------------------------*/

/** Descriptor lengths (USB 2.0 specification 9.6): device, configuration, interface, endpoint */
#define IT_USB_DESC_LEN_DEVICE              ( 18u )
#define IT_USB_DESC_LEN_CONFIGURATION       ( 9u )
#define IT_USB_DESC_LEN_INTERFACE           ( 9u )
#define IT_USB_DESC_LEN_ENDPOINT            ( 7u )

/** Descriptor types interface and endpoint */
#define IT_USB_DESC_INTERFACE               ( 0x04u )
#define IT_USB_DESC_ENDPOINT                ( 0x05u )

/** bcdUSB 2.00: low and high byte */
#define IT_USB_BCD_USB_LOW                  ( 0x00u )
#define IT_USB_BCD_USB_HIGH                 ( 0x02u )

/** Class code vendor specific (device class and interface class) */
#define IT_USB_CLASS_VENDOR                 ( 0xFFu )

/** idVendor 0x1209 (pid.codes): low and high byte */
#define IT_USB_VID_LOW                      ( 0x09u )
#define IT_USB_VID_HIGH                     ( 0x12u )

/** idProduct 0x0001 (pid.codes test product): low and high byte */
#define IT_USB_PID_LOW                      ( 0x01u )
#define IT_USB_PID_HIGH                     ( 0x00u )

/** bcdDevice 1.00: low and high byte */
#define IT_USB_BCD_DEVICE_LOW               ( 0x00u )
#define IT_USB_BCD_DEVICE_HIGH              ( 0x01u )

/** Count of the endpoints of the interface (bulk IN, bulk OUT) */
#define IT_USB_INTERFACE_EP_CNT             ( 2u )

/** wTotalLength of the configuration descriptor (configuration, interface and the endpoints: 32 bytes) */
#define IT_USB_CONFIG_TOTAL_LEN             ( IT_USB_DESC_LEN_CONFIGURATION +                          \
                                              IT_USB_DESC_LEN_INTERFACE     +                          \
                                              ( IT_USB_INTERFACE_EP_CNT * IT_USB_DESC_LEN_ENDPOINT ) )

/** bmAttributes of the configuration: bus powered (bit 7 reserved, set) */
#define IT_USB_CONFIG_ATTRIBUTES            ( 0x80u )

/** bMaxPower of the configuration: 100 mA (2 mA units) */
#define IT_USB_CONFIG_MAX_POWER             ( 0x32u )

/** bmAttributes of the endpoint: bulk transfer type */
#define IT_USB_EP_ATTR_BULK                 ( 0x02u )

/* ============================== MACROS ==================================== */

/* ========================== LOCAL VARIABLES =============================== */

#if defined(USB_DRD_FS)
/** Reference time counted by the SysTick interrupt [ms] */
static volatile uint32_t    itUsb_RefTime_ms;

/** Count of the bus resets reported by the callback */
static volatile uint32_t    itUsb_ResetCnt;

/** Count of the SETUP packets received (the reset events alone do not prove a host - an open bus with the pull-up
 *  on produces them too) */
static volatile uint32_t    itUsb_SetupCnt;

/** Device is configured by the host (SET_CONFIGURATION with the value 1) */
static volatile uint32_t    itUsb_Configured;

/** Host read the whole configuration descriptor (hosts without a driver for the device do not configure it) */
static volatile uint32_t    itUsb_ConfigRead;

/** Count of requests answered by STALL */
static volatile uint32_t    itUsb_StallCnt;

/** Count of the control transfers with a data stage finished */
static volatile uint32_t    itUsb_ControlDoneCnt;

/** Value of the active configuration */
static volatile uint8_t     itUsb_ConfigValue;

/** Buffer for the short data stage replies (valid until the transfer finishes) */
static uint8_t              itUsb_Reply[ IT_USB_REPLY_SIZE ];

/** Device descriptor of the test device (vendor specific class, VID 0x1209 PID 0x0001 of pid.codes for tests) */
static const uint8_t        itUsb_DeviceDescriptor[] =
{
    IT_USB_DESC_LEN_DEVICE,                         /* bLength                                   */
    IT_USB_DESC_DEVICE,                             /* bDescriptorType                           */
    IT_USB_BCD_USB_LOW, IT_USB_BCD_USB_HIGH,        /* bcdUSB 2.00                               */
    IT_USB_CLASS_VENDOR,                            /* bDeviceClass: vendor specific             */
    0u,                                             /* bDeviceSubClass                           */
    0u,                                             /* bDeviceProtocol                           */
    IT_USB_MAX_PACKET,                              /* bMaxPacketSize0                           */
    IT_USB_VID_LOW, IT_USB_VID_HIGH,                /* idVendor 0x1209                           */
    IT_USB_PID_LOW, IT_USB_PID_HIGH,                /* idProduct 0x0001                          */
    IT_USB_BCD_DEVICE_LOW, IT_USB_BCD_DEVICE_HIGH,  /* bcdDevice 1.00                            */
    0u,                                             /* iManufacturer                             */
    0u,                                             /* iProduct                                  */
    0u,                                             /* iSerialNumber                             */
    1u                                              /* bNumConfigurations                        */
};

/** Configuration descriptor: one vendor specific interface with a bulk IN and a bulk OUT endpoint */
static const uint8_t        itUsb_ConfigDescriptor[] =
{
    IT_USB_DESC_LEN_CONFIGURATION,                  /* Configuration: bLength                    */
    IT_USB_DESC_CONFIGURATION,                      /* bDescriptorType                           */
    IT_USB_CONFIG_TOTAL_LEN, 0u,                    /* wTotalLength 32                           */
    1u,                                             /* bNumInterfaces                            */
    IT_USB_CONFIG_VALUE,                            /* bConfigurationValue                       */
    0u,                                             /* iConfiguration                            */
    IT_USB_CONFIG_ATTRIBUTES,                       /* bmAttributes: bus powered                 */
    IT_USB_CONFIG_MAX_POWER,                        /* bMaxPower: 100 mA                         */
    IT_USB_DESC_LEN_INTERFACE,                      /* Interface 0: bLength                      */
    IT_USB_DESC_INTERFACE,                          /* bDescriptorType                           */
    0u,                                             /* bInterfaceNumber                          */
    0u,                                             /* bAlternateSetting                         */
    IT_USB_INTERFACE_EP_CNT,                        /* bNumEndpoints                             */
    IT_USB_CLASS_VENDOR,                            /* bInterfaceClass: vendor specific          */
    0u,                                             /* bInterfaceSubClass                        */
    0u,                                             /* bInterfaceProtocol                        */
    0u,                                             /* iInterface                                */
    IT_USB_DESC_LEN_ENDPOINT,                       /* Endpoint 1 IN: bLength                    */
    IT_USB_DESC_ENDPOINT,                           /* bDescriptorType                           */
    IT_USB_EP_BULK_IN,                              /* bEndpointAddress                          */
    IT_USB_EP_ATTR_BULK,                            /* bmAttributes: bulk                        */
    IT_USB_MAX_PACKET, 0u,                          /* wMaxPacketSize 64                         */
    0u,                                             /* bInterval                                 */
    IT_USB_DESC_LEN_ENDPOINT,                       /* Endpoint 1 OUT: bLength                   */
    IT_USB_DESC_ENDPOINT,                           /* bDescriptorType                           */
    IT_USB_EP_BULK_OUT,                             /* bEndpointAddress                          */
    IT_USB_EP_ATTR_BULK,                            /* bmAttributes: bulk                        */
    IT_USB_MAX_PACKET, 0u,                          /* wMaxPacketSize 64                         */
    0u                                              /* bInterval                                 */
};

/** Callbacks of the enumeration test */
static const usb_Callbacks_t itUsb_Callbacks =
{
    .ResetCallback   = ItUsb_ResetCallback,
    .SuspendCallback = USB_NULL_PTR,
    .ResumeCallback  = USB_NULL_PTR,
    .SofCallback     = USB_NULL_PTR,
    .SetupCallback   = ItUsb_SetupCallback,
    .XferCallback    = ItUsb_XferCallback,
    .ErrorCallback   = USB_NULL_PTR,
};
#endif /* USB_DRD_FS */

/* ======================= SETUP / TEARDOWN ================================= */

void setUp( void )
{
#if defined(USB_DRD_FS)
    itUsb_ResetCnt       = 0u;
    itUsb_SetupCnt       = 0u;
    itUsb_Configured     = 0u;
    itUsb_ConfigRead     = 0u;
    itUsb_StallCnt       = 0u;
    itUsb_ControlDoneCnt = 0u;
    itUsb_ConfigValue    = 0u;
#endif /* USB_DRD_FS */
}


void tearDown( void )
{
    /* Every test case runs after system reset */
}

/* =============================== TESTS ==================================== */

/**
 * \brief   Usb_Get_ModuleVersion() returns version of the module on target.
 *
 * \par Expected results
 * - Version is 1.0.0 (Major 1, Minor 0, Patch 0).
 */
void It_Usb_Get_ModuleVersion_ReturnsVersion( void )
{
    usb_ModuleVersion_t version = Usb_Get_ModuleVersion();

    TEST_ASSERT_EQUAL_UINT8( 1u, version.Major );
    TEST_ASSERT_EQUAL_UINT8( 0u, version.Minor );
    TEST_ASSERT_EQUAL_UINT8( 0u, version.Patch );
}


/**
 * \brief   The default configuration is filled, the DM and DP pins are not configured on the lines without the
 *          controller.
 *
 * \par Expected results
 * - USB_REQUEST_OK, device mode, interrupt servicing, USB_DM_PIN_UNUSED and USB_DP_PIN_UNUSED (the pin items
 *   exist only on the devices with the controller).
 * - USB_NULL_PTR pointer: USB_REQUEST_ERROR.
 * - Ignored on the lines with USB_DRD_FS.
 */
void It_Usb_NoDrd_DefaultConfig_PinsUnused( void )
{
#if !defined(USB_DRD_FS)
    usb_BusConfig_t config;

    TEST_ASSERT_EQUAL( USB_REQUEST_OK, Usb_Get_DefaultConfig( &config ) );

    TEST_ASSERT_EQUAL( USB_MODE_DEVICE, config.Mode );
    TEST_ASSERT_EQUAL( USB_SERVICE_MODE_ISR, config.ServiceMode );
    TEST_ASSERT_EQUAL( USB_DM_PIN_UNUSED, config.DmPin );
    TEST_ASSERT_EQUAL( USB_DP_PIN_UNUSED, config.DpPin );

    TEST_ASSERT_EQUAL( USB_REQUEST_ERROR, Usb_Get_DefaultConfig( USB_NULL_PTR ) );
#else
    TEST_IGNORE_MESSAGE( "USB_DRD_FS exists: the not available behaviour applies to the lines without USB" );
#endif /* !USB_DRD_FS */
}


/**
 * \brief   The controller functions report that the controller is not available.
 *
 * \par Expected results
 * - USB_REQUEST_ERROR from Usb_Init() (device and host mode), Usb_Deinit(), the device control, the state
 *   getters and the endpoint initialization.
 * - Usb_Task() returns (nothing to service).
 * - Ignored on the lines with USB_DRD_FS.
 */
void It_Usb_NoDrd_Functions_ReturnError( void )
{
#if !defined(USB_DRD_FS)
    usb_BusConfig_t     config;
    usb_EpConfig_t      epConfig;
    usb_DeviceState_t   devState  = USB_DEVICE_STATE_CNT;
    usb_HostPortState_t portState = USB_HOST_PORT_CNT;

    TEST_ASSERT_EQUAL( USB_REQUEST_OK, Usb_Get_DefaultConfig( &config ) );

    TEST_ASSERT_EQUAL( USB_REQUEST_ERROR, Usb_Init( &config ) );

    config.Mode = USB_MODE_HOST;
    TEST_ASSERT_EQUAL( USB_REQUEST_ERROR, Usb_Init( &config ) );

    epConfig.Address       = IT_USB_EP_BULK_IN;
    epConfig.Type          = USB_EP_TYPE_BULK;
    epConfig.MaxPacketSize = IT_USB_MAX_PACKET;
    epConfig.BufferMode    = USB_EP_BUFFER_SINGLE;

    TEST_ASSERT_EQUAL( USB_REQUEST_ERROR, Usb_Deinit( USB_PERIPH_FS ) );
    TEST_ASSERT_EQUAL( USB_REQUEST_ERROR, Usb_Set_DeviceConnect( USB_PERIPH_FS ) );
    TEST_ASSERT_EQUAL( USB_REQUEST_ERROR, Usb_Set_DeviceDisconnect( USB_PERIPH_FS ) );
    TEST_ASSERT_EQUAL( USB_REQUEST_ERROR, Usb_Get_DeviceState( USB_PERIPH_FS, &devState ) );
    TEST_ASSERT_EQUAL( USB_REQUEST_ERROR, Usb_Get_HostPortState( USB_PERIPH_FS, &portState ) );
    TEST_ASSERT_EQUAL( USB_REQUEST_ERROR, Usb_Init_Endpoint( USB_PERIPH_FS, &epConfig ) );

    Usb_Task();
#else
    TEST_IGNORE_MESSAGE( "USB_DRD_FS exists: the not available behaviour applies to the lines without USB" );
#endif /* !USB_DRD_FS */
}


/**
 * \brief   Usb_Init() powers up the real controller and Usb_Deinit() powers it down.
 *
 * \details Initialization with the HSI48 kernel clock, polling servicing, no host needed.
 *
 * \par Expected results
 * - Kernel clock 48 MHz, controller out of reset and power down, interrupts enabled in CNTR, pull-up off.
 * - HSI48 (STM32C0: HSIUSB48, Crs module) trimming by the clock recovery system running, VDDUSB supply valid
 *   (where it exists).
 * - After Usb_Deinit(): the clock of the controller is released (the controller was put in reset and power down
 *   before; the registers of a peripheral without a clock are not accessible and read 0).
 */
void It_Usb_Init_PowersUpAndDeinitPowersDown( void )
{
#if defined(USB_DRD_FS)
    rcc_FreqHz_t        kernelClk = 0u;
    rcc_FunctionState_t clkState  = RCC_FUNCTION_ACTIVE;

    ItUsb_Init( IT_USB_CLK_SRC, USB_NULL_PTR );

    TEST_ASSERT_EQUAL( RCC_REQUEST_OK, Rcc_Get_PeriphClk( IT_USB_RCC_ID, &kernelClk ) );
    TEST_ASSERT_EQUAL_UINT32( IT_USB_KERNEL_CLK_HZ, kernelClk );

    TEST_ASSERT_BITS_LOW( USB_CNTR_PDWN | USB_CNTR_USBRST | USB_CNTR_HOST, USB_DRD_FS->CNTR );
    TEST_ASSERT_BITS_HIGH( USB_CNTR_CTRM | USB_CNTR_RESETM | USB_CNTR_SUSPM | USB_CNTR_WKUPM, USB_DRD_FS->CNTR );
    TEST_ASSERT_BITS_LOW( USB_BCDR_DPPU, USB_DRD_FS->BCDR );

    TEST_ASSERT_BITS_HIGH( CRS_CR_AUTOTRIMEN | CRS_CR_CEN, CRS->CR );
#if defined(PWR_USBSCR_USB33SV)
    TEST_ASSERT_BITS_HIGH( PWR_USBSCR_USB33SV, PWR->USBSCR );
#endif

    TEST_ASSERT_EQUAL( USB_REQUEST_OK, Usb_Deinit( USB_PERIPH_FS ) );

    TEST_ASSERT_EQUAL( RCC_REQUEST_OK, Rcc_Get_PeriphState( IT_USB_RCC_ID, &clkState ) );
    TEST_ASSERT_EQUAL( RCC_FUNCTION_INACTIVE, clkState );
#else
    TEST_IGNORE_MESSAGE( IT_USB_NO_DRD_MSG );
#endif /* USB_DRD_FS */
}


/**
 * \brief   Soft connect switches the DP pull-up of the real controller.
 *
 * \par Expected results
 * - BCDR.DPPU set by Usb_Set_DeviceConnect(), cleared by Usb_Set_DeviceDisconnect().
 */
void It_Usb_DeviceConnect_SwitchesPullUp( void )
{
#if defined(USB_DRD_FS)
    ItUsb_Init( IT_USB_CLK_SRC, USB_NULL_PTR );

    TEST_ASSERT_EQUAL( USB_REQUEST_OK, Usb_Set_DeviceConnect( USB_PERIPH_FS ) );
    TEST_ASSERT_BITS_HIGH( USB_BCDR_DPPU, USB_DRD_FS->BCDR );

    TEST_ASSERT_EQUAL( USB_REQUEST_OK, Usb_Set_DeviceDisconnect( USB_PERIPH_FS ) );
    TEST_ASSERT_BITS_LOW( USB_BCDR_DPPU, USB_DRD_FS->BCDR );
#else
    TEST_IGNORE_MESSAGE( IT_USB_NO_DRD_MSG );
#endif /* USB_DRD_FS */
}


/**
 * \brief   Endpoint registers of the real controller follow the status toggling of the module.
 *
 * \details Bulk IN, bulk OUT and interrupt IN endpoint are initialized (without a host), stalled and
 *          unstalled. The status fields of the endpoint registers toggle by writing 1 in the real
 *          controller, so the real registers prove the toggle handling.
 *
 * \par Expected results
 * - Initialized: transfer type and address set, STAT_TX / STAT_RX = NAK, data toggles cleared.
 * - Stall: STALL, unstall: NAK. Deinitialization: DISABLED.
 * - Receive buffer descriptor of the 64 byte OUT endpoint: 32-byte blocks (BLSIZE = 1, NUM_BLOCK = 1).
 */
void It_Usb_Endpoints_StatusToggleOnRealController( void )
{
#if defined(USB_DRD_FS)
    ItUsb_Init( IT_USB_CLK_SRC, USB_NULL_PTR );

    ItUsb_Open_Ep( IT_USB_EP_BULK_IN, USB_EP_TYPE_BULK, IT_USB_MAX_PACKET );
    ItUsb_Open_Ep( IT_USB_EP_BULK_OUT, USB_EP_TYPE_BULK, IT_USB_MAX_PACKET );
    ItUsb_Open_Ep( USB_EP_ADDR_IN( IT_USB_EP_INT_NUM ), USB_EP_TYPE_INTERRUPT, IT_USB_EP_INT_MAX_PACKET );

    TEST_ASSERT_EQUAL_HEX32( USB_EP_BULK, *ItUsb_Get_ChepReg( 1u ) & USB_EP_UTYPE );
    TEST_ASSERT_EQUAL_HEX32( 1u,          *ItUsb_Get_ChepReg( 1u ) & USB_CHEP_ADDR );
    TEST_ASSERT_EQUAL_HEX32( USB_EP_TX_NAK, *ItUsb_Get_ChepReg( 1u ) & USB_CHEP_TX_STTX );
    TEST_ASSERT_EQUAL_HEX32( USB_EP_RX_NAK, *ItUsb_Get_ChepReg( 1u ) & USB_CHEP_RX_STRX );
    TEST_ASSERT_BITS_LOW( USB_CHEP_DTOG_TX | USB_CHEP_DTOG_RX, *ItUsb_Get_ChepReg( 1u ) );
    TEST_ASSERT_EQUAL_HEX32( USB_EP_INTERRUPT, *ItUsb_Get_ChepReg( IT_USB_EP_INT_NUM ) & USB_EP_UTYPE );
    TEST_ASSERT_EQUAL_HEX32( USB_EP_TX_NAK,    *ItUsb_Get_ChepReg( IT_USB_EP_INT_NUM ) & USB_CHEP_TX_STTX );

    TEST_ASSERT_BITS_HIGH( USB_CNTRX_BLSIZE, (USB_DRD_PMA_BUFF + 1u)->RXBD );
    TEST_ASSERT_EQUAL_UINT32( 1u, ( (USB_DRD_PMA_BUFF + 1u)->RXBD & USB_CNTRX_NBLK_MSK ) >> IT_USB_BD_NBLK_POS );

    TEST_ASSERT_EQUAL( USB_REQUEST_OK, Usb_Set_EpStallActive( USB_PERIPH_FS, IT_USB_EP_BULK_IN ) );
    TEST_ASSERT_EQUAL_HEX32( USB_EP_TX_STALL, *ItUsb_Get_ChepReg( 1u ) & USB_CHEP_TX_STTX );
    TEST_ASSERT_EQUAL( USB_REQUEST_OK, Usb_Set_EpStallActive( USB_PERIPH_FS, IT_USB_EP_BULK_OUT ) );
    TEST_ASSERT_EQUAL_HEX32( USB_EP_RX_STALL, *ItUsb_Get_ChepReg( 1u ) & USB_CHEP_RX_STRX );

    TEST_ASSERT_EQUAL( USB_REQUEST_OK, Usb_Set_EpStallInactive( USB_PERIPH_FS, IT_USB_EP_BULK_IN ) );
    TEST_ASSERT_EQUAL_HEX32( USB_EP_TX_NAK, *ItUsb_Get_ChepReg( 1u ) & USB_CHEP_TX_STTX );
    TEST_ASSERT_EQUAL( USB_REQUEST_OK, Usb_Set_EpStallInactive( USB_PERIPH_FS, IT_USB_EP_BULK_OUT ) );
    TEST_ASSERT_EQUAL_HEX32( USB_EP_RX_NAK, *ItUsb_Get_ChepReg( 1u ) & USB_CHEP_RX_STRX );

    TEST_ASSERT_EQUAL( USB_REQUEST_OK, Usb_Deinit_Endpoint( USB_PERIPH_FS, IT_USB_EP_BULK_IN ) );
    TEST_ASSERT_EQUAL_HEX32( USB_EP_TX_DIS, *ItUsb_Get_ChepReg( 1u ) & USB_CHEP_TX_STTX );
    TEST_ASSERT_EQUAL( USB_REQUEST_OK, Usb_Deinit_Endpoint( USB_PERIPH_FS, IT_USB_EP_BULK_OUT ) );
    TEST_ASSERT_EQUAL_HEX32( USB_EP_RX_DIS, *ItUsb_Get_ChepReg( 1u ) & USB_CHEP_RX_STRX );
#else
    TEST_IGNORE_MESSAGE( IT_USB_NO_DRD_MSG );
#endif /* USB_DRD_FS */
}


/**
 * \brief   Transmit data reach the packet memory of the real controller by 32-bit accesses.
 *
 * \details Bulk IN endpoint, 13 bytes (not a multiple of the word size) from an unaligned address are given
 *          to the controller (no host - the packet stays in the packet memory), then the transfer is stopped.
 *
 * \par Expected results
 * - Packet memory holds the 13 bytes, the packet length is 13, STAT_TX = VALID, endpoint busy.
 * - After Usb_Set_EpXferStop(): STAT_TX = NAK, endpoint idle.
 */
void It_Usb_Set_EpTxStart_DataInPacketMemory( void )
{
#if defined(USB_DRD_FS)
    static uint8_t            txData[ IT_USB_TX_LEN + 1u ];
    const volatile uint32_t * pmaWords = USB_NULL_PTR;
    usb_EpState_t             epState  = USB_EP_STATE_CNT;
    uint32_t                  pmaAddr  = 0u;

    /* Counting pattern, the packet starts at byte 1 (unaligned address) */
    for( uint32_t byteIdx = 0u; ( IT_USB_TX_LEN + 1u ) > byteIdx; byteIdx++ )
    {
        txData[ byteIdx ] = (uint8_t)byteIdx;
    }

    ItUsb_Init( IT_USB_CLK_SRC, USB_NULL_PTR );
    ItUsb_Open_Ep( IT_USB_EP_BULK_IN, USB_EP_TYPE_BULK, IT_USB_MAX_PACKET );

    pmaAddr  = (USB_DRD_PMA_BUFF + 1u)->TXBD & IT_USB_BD_ADDR_MASK;
    pmaWords = (const volatile uint32_t *)(uintptr_t)( USB_DRD_PMAADDR + pmaAddr );

    TEST_ASSERT_EQUAL( USB_REQUEST_OK,
                       Usb_Set_EpTxStart( USB_PERIPH_FS, IT_USB_EP_BULK_IN, &txData[ 1 ], IT_USB_TX_LEN ) );

    /* The packet memory is read by aligned 32-bit words only (Cortex-M0+, RM0490: 32-bit access scheme) */
    for( uint32_t byteIdx = 0u; IT_USB_TX_LEN > byteIdx; byteIdx++ )
    {
        const uint32_t wordValue = pmaWords[ byteIdx / IT_USB_WORD_SIZE ];
        const uint8_t  pmaByte   = (uint8_t)( wordValue >> ( IT_USB_BYTE_BITS * ( byteIdx % IT_USB_WORD_SIZE ) ) );

        TEST_ASSERT_EQUAL_HEX8( txData[ 1u + byteIdx ], pmaByte );
    }

    TEST_ASSERT_EQUAL_UINT32( IT_USB_TX_LEN,
                              ( (USB_DRD_PMA_BUFF + 1u)->TXBD & IT_USB_BD_COUNT_MASK ) >> IT_USB_BD_COUNT_POS );
    TEST_ASSERT_EQUAL_HEX32( USB_EP_TX_VALID, *ItUsb_Get_ChepReg( 1u ) & USB_CHEP_TX_STTX );
    TEST_ASSERT_EQUAL( USB_REQUEST_OK, Usb_Get_EpState( USB_PERIPH_FS, IT_USB_EP_BULK_IN, &epState ) );
    TEST_ASSERT_EQUAL( USB_EP_STATE_BUSY, epState );

    TEST_ASSERT_EQUAL( USB_REQUEST_OK, Usb_Set_EpXferStop( USB_PERIPH_FS, IT_USB_EP_BULK_IN ) );
    TEST_ASSERT_EQUAL_HEX32( USB_EP_TX_NAK, *ItUsb_Get_ChepReg( 1u ) & USB_CHEP_TX_STTX );
    TEST_ASSERT_EQUAL( USB_REQUEST_OK, Usb_Get_EpState( USB_PERIPH_FS, IT_USB_EP_BULK_IN, &epState ) );
    TEST_ASSERT_EQUAL( USB_EP_STATE_IDLE, epState );
#else
    TEST_IGNORE_MESSAGE( IT_USB_NO_DRD_MSG );
#endif /* USB_DRD_FS */
}


/**
 * \brief   The packet memory of the real controller is written and read by aligned 32-bit words.
 *
 * \details The controller is powered, a word pattern is written behind the buffer descriptor table and read back.
 *          The access is by 32-bit words only (Cortex-M0+: no unaligned access, RM0490: 32-bit access scheme).
 *
 * \par Expected results
 * - Every word of the pattern is read back unchanged.
 */
void It_Usb_PacketMemory_WordAccessReadsBack( void )
{
#if defined(USB_DRD_FS)
    volatile uint32_t * pmaWords = (volatile uint32_t *)(uintptr_t)( USB_DRD_PMAADDR + IT_USB_PMA_TEST_OFFSET );

    ItUsb_Init( IT_USB_CLK_SRC, USB_NULL_PTR );

    for( uint32_t wordIdx = 0u; IT_USB_PMA_TEST_WORDS > wordIdx; wordIdx++ )
    {
        pmaWords[ wordIdx ] = IT_USB_PMA_TEST_PATTERN + ( wordIdx * IT_USB_PMA_TEST_STEP );
    }

    for( uint32_t wordIdx = 0u; IT_USB_PMA_TEST_WORDS > wordIdx; wordIdx++ )
    {
        TEST_ASSERT_EQUAL_HEX32( IT_USB_PMA_TEST_PATTERN + ( wordIdx * IT_USB_PMA_TEST_STEP ), pmaWords[ wordIdx ] );
    }
#else
    TEST_IGNORE_MESSAGE( IT_USB_NO_DRD_MSG );
#endif /* USB_DRD_FS */
}


/**
 * \brief   The device state of the real controller follows the connection (reset and suspend state without a host).
 *
 * \details No cable is needed: the pull-up is switched by the module, the controller reports no bus event.
 *
 * \par Expected results
 * - After Usb_Init(): device state DISCONNECTED, address 0, frame number readable (the bus event flags are not
 *   checked - an idle bus raises the suspend flag after 3 ms).
 * - After Usb_Set_DeviceConnect(): CONNECTED (no host - no bus reset yet), after Usb_Set_DeviceDisconnect():
 *   DISCONNECTED.
 */
void It_Usb_DeviceState_FollowsConnection( void )
{
#if defined(USB_DRD_FS)
    usb_DeviceState_t devState = USB_DEVICE_STATE_CNT;
    usb_DevAddr_t     devAddr  = USB_DEV_ADDR_MAX;
    usb_FrameNumber_t frameNum = 0u;

    ItUsb_Init( IT_USB_CLK_SRC, USB_NULL_PTR );

    TEST_ASSERT_EQUAL( USB_REQUEST_OK, Usb_Get_DeviceState( USB_PERIPH_FS, &devState ) );
    TEST_ASSERT_EQUAL( USB_DEVICE_STATE_DISCONNECTED, devState );
    TEST_ASSERT_EQUAL( USB_REQUEST_OK, Usb_Get_DeviceAddress( USB_PERIPH_FS, &devAddr ) );
    TEST_ASSERT_EQUAL_UINT8( 0u, devAddr );
    TEST_ASSERT_EQUAL( USB_REQUEST_OK, Usb_Get_FrameNumber( USB_PERIPH_FS, &frameNum ) );

    TEST_ASSERT_EQUAL( USB_REQUEST_OK, Usb_Set_DeviceConnect( USB_PERIPH_FS ) );
    TEST_ASSERT_EQUAL( USB_REQUEST_OK, Usb_Get_DeviceState( USB_PERIPH_FS, &devState ) );
    TEST_ASSERT_EQUAL( USB_DEVICE_STATE_CONNECTED, devState );

    TEST_ASSERT_EQUAL( USB_REQUEST_OK, Usb_Set_DeviceDisconnect( USB_PERIPH_FS ) );
    TEST_ASSERT_EQUAL( USB_REQUEST_OK, Usb_Get_DeviceState( USB_PERIPH_FS, &devState ) );
    TEST_ASSERT_EQUAL( USB_DEVICE_STATE_DISCONNECTED, devState );
#else
    TEST_IGNORE_MESSAGE( IT_USB_NO_DRD_MSG );
#endif /* USB_DRD_FS */
}


/**
 * \brief   An invalid configuration is refused and leaves the kernel clock of the controller off.
 *
 * \par Expected results
 * - USB_NULL_PTR configuration, clock source out of the range, endpoint 0 size out of the set: USB_REQUEST_ERROR.
 * - The kernel clock of the controller stays inactive, endpoint functions of an uninitialized controller refuse the
 *   call.
 */
void It_Usb_Init_InvalidConfig_ReturnsErrorAndKeepsClockOff( void )
{
#if defined(USB_DRD_FS)
    usb_BusConfig_t     config;
    usb_EpState_t       epState  = USB_EP_STATE_CNT;
    rcc_FunctionState_t clkState = RCC_FUNCTION_ACTIVE;

    TEST_ASSERT_EQUAL( USB_REQUEST_OK, Usb_Get_DefaultConfig( &config ) );
    TEST_ASSERT_EQUAL( USB_REQUEST_ERROR, Usb_Init( USB_NULL_PTR ) );

    config.ClkSource = USB_CLK_SOURCE_CNT;
    TEST_ASSERT_EQUAL( USB_REQUEST_ERROR, Usb_Init( &config ) );

    TEST_ASSERT_EQUAL( USB_REQUEST_OK, Usb_Get_DefaultConfig( &config ) );
    config.Ep0MaxPacketSize = 0u;
    TEST_ASSERT_EQUAL( USB_REQUEST_ERROR, Usb_Init( &config ) );

    TEST_ASSERT_EQUAL( RCC_REQUEST_OK, Rcc_Get_PeriphState( IT_USB_RCC_ID, &clkState ) );
    TEST_ASSERT_EQUAL( RCC_FUNCTION_INACTIVE, clkState );
    TEST_ASSERT_EQUAL( USB_REQUEST_ERROR, Usb_Get_EpState( USB_PERIPH_FS, IT_USB_EP_BULK_IN, &epState ) );
#else
    TEST_IGNORE_MESSAGE( IT_USB_NO_DRD_MSG );
#endif /* USB_DRD_FS */
}


/**
 * \brief   The host enumerates the device and configures it.
 *
 * \details The device connects to the bus and answers the standard requests of the host (descriptors, address,
 *          configuration) through the Usb module, serviced by Usb_Task(). The test needs the USB connector of the
 *          board connected to a host (PC). It is ignored if no SETUP packet (the first request of a host) arrives
 *          within a few seconds. The bus reset events do not prove a host: without a host (open bus, no VBUS) the
 *          suspend handling of the controller with the pull-up on produces them as well.
 *
 * \par Expected results
 * - SETUP packet within 3 s after the connection (otherwise the test is ignored: no host connected).
 * - Within 10 s after the reset: address assigned (device state addressed) and the whole configuration
 *   descriptor read by the host or SET_CONFIGURATION(1) received (hosts configure the device only if a driver
 *   is loaded for it; the bulk endpoints are initialized and idle after SET_CONFIGURATION).
 */
void It_Usb_Enumeration_HostConfiguresDevice( void )
{
#if defined(USB_DRD_FS)
    usb_DeviceState_t devState  = USB_DEVICE_STATE_CNT;
    usb_EpState_t     epState   = USB_EP_STATE_CNT;
    uint32_t          startCnt  = 0u;
    uint32_t          elapsedMs = 0u;

    ItUsb_Init_RefTime();
    ItUsb_Init( IT_USB_CLK_SRC, &itUsb_Callbacks );

    startCnt = itUsb_RefTime_ms;
    TEST_ASSERT_EQUAL( USB_REQUEST_OK, Usb_Set_DeviceConnect( USB_PERIPH_FS ) );

    for( uint32_t loopIdx = 0u;
         ( IT_USB_WAIT_LOOPS > loopIdx ) &&
         ( 0u == itUsb_SetupCnt ) &&
         ( IT_USB_HOST_DETECT_MS > elapsedMs );
         loopIdx++ )
    {
        Usb_Task();
        elapsedMs = ItUsb_Get_ElapsedMs( startCnt );
    }

    if( 0u == itUsb_SetupCnt )
    {
        TEST_IGNORE_MESSAGE( "No USB host connected (connect the board USB connector to a PC)" );
    }
    else
    {
        /* Host connected */
    }

    startCnt  = itUsb_RefTime_ms;
    elapsedMs = 0u;

    for( uint32_t loopIdx = 0u;
         ( IT_USB_WAIT_LOOPS > loopIdx ) &&
         ( 0u == itUsb_Configured ) &&
         ( 0u == itUsb_ConfigRead ) &&
         ( IT_USB_ENUMERATION_MS > elapsedMs );
         loopIdx++ )
    {
        Usb_Task();
        elapsedMs = ItUsb_Get_ElapsedMs( startCnt );
    }

    TEST_ASSERT_TRUE_MESSAGE( ( 0u != itUsb_Configured ) ||
                              ( 0u != itUsb_ConfigRead  ),
                              "Host did not read the configuration descriptor" );
    TEST_ASSERT_EQUAL( USB_REQUEST_OK, Usb_Get_DeviceState( USB_PERIPH_FS, &devState ) );
    TEST_ASSERT_EQUAL( USB_DEVICE_STATE_ADDRESSED, devState );
    TEST_ASSERT_TRUE( 0u < itUsb_ControlDoneCnt );

    if( 0u != itUsb_Configured )
    {
        TEST_ASSERT_EQUAL( USB_REQUEST_OK, Usb_Get_EpState( USB_PERIPH_FS, IT_USB_EP_BULK_IN, &epState ) );
        TEST_ASSERT_EQUAL( USB_EP_STATE_IDLE, epState );
        TEST_ASSERT_EQUAL( USB_REQUEST_OK, Usb_Get_EpState( USB_PERIPH_FS, IT_USB_EP_BULK_OUT, &epState ) );
        TEST_ASSERT_EQUAL( USB_EP_STATE_IDLE, epState );
    }
    else
    {
        /* The host does not configure a device without a driver (bulk endpoints are initialized by
         * SET_CONFIGURATION) */
    }
#else
    TEST_IGNORE_MESSAGE( IT_USB_NO_DRD_MSG );
#endif /* USB_DRD_FS */
}

/* ========================== LOCAL FUNCTIONS =============================== */

#if defined(USB_DRD_FS)
/**
 * \brief Initializes the controller with polling servicing and checks the result.
 *
 * \param clkSource [in]: Kernel clock source
 * \param callbacks [in]: Event callbacks (USB_NULL_PTR - none)
 */
static void ItUsb_Init( usb_ClkSource_t clkSource, const usb_Callbacks_t * const callbacks )
{
    usb_BusConfig_t config;

    TEST_ASSERT_EQUAL( USB_REQUEST_OK, Usb_Get_DefaultConfig( &config ) );

    config.ClkSource    = clkSource;
    config.ServiceMode  = USB_SERVICE_MODE_POLL;
    config.Callbacks    = callbacks;

    TEST_ASSERT_EQUAL( USB_REQUEST_OK, Usb_Init( &config ) );
}


/** \brief Starts the reference time base: SysTick interrupt every 1 ms, counted by \ref ItUsb_SysTickHandler */
static void ItUsb_Init_RefTime( void )
{
    itUsb_RefTime_ms = 0u;

    TEST_ASSERT_EQUAL( NVIC_REQUEST_OK, Nvic_Set_CoreIrq_Handler( NVIC_CORE_IRQ_SYSTICK, ItUsb_SysTickHandler ) );
    TEST_ASSERT_EQUAL( RCC_REQUEST_OK, Rcc_Set_SysTickInterval( IT_USB_SYSTICK_INTERVAL_MS ) );
}


/** \brief SysTick interrupt - counts the reference time */
static void ItUsb_SysTickHandler( void )
{
    itUsb_RefTime_ms++;
}


/**
 * \brief Time elapsed from a reference time value in milliseconds.
 *
 * \param startCnt [in]: Reference time at the start [ms]
 *
 * \return Elapsed time in milliseconds
 */
static uint32_t ItUsb_Get_ElapsedMs( uint32_t startCnt )
{
    return ( itUsb_RefTime_ms - startCnt );
}


/** \brief Endpoint register of an endpoint number */
static volatile uint32_t * ItUsb_Get_ChepReg( uint32_t epNum )
{
    return ( &USB_DRD_FS->CHEP0R + epNum );
}


/** \brief Initializes an endpoint and checks the result */
static void ItUsb_Open_Ep( usb_EpAddr_t epAddr, usb_EpType_t epType, usb_EpMaxPacket_t maxPacket )
{
    usb_EpConfig_t epConfig;

    epConfig.Address       = epAddr;
    epConfig.Type          = epType;
    epConfig.MaxPacketSize = maxPacket;
    epConfig.BufferMode    = USB_EP_BUFFER_SINGLE;

    TEST_ASSERT_EQUAL( USB_REQUEST_OK, Usb_Init_Endpoint( USB_PERIPH_FS, &epConfig ) );
}


/** \brief Bus reset callback - counts the resets (the module initialized the endpoint 0) */
static void ItUsb_ResetCallback( usb_PeriphId_t usbId )
{
    (void)usbId;

    itUsb_ResetCnt ++;
    itUsb_Configured  = 0u;
    itUsb_ConfigRead  = 0u;
    itUsb_ConfigValue = 0u;
}


/**
 * \brief Sends the data stage of a control read transfer (shortened to the requested length).
 *
 * \param data         [in]: Data
 * \param dataLen      [in]: Count of available bytes
 * \param requestedLen [in]: wLength of the request
 */
static void ItUsb_Send_Control( const uint8_t * data, uint32_t dataLen, uint32_t requestedLen )
{
    uint32_t           sendLen  = dataLen;
    usb_RequestState_t reqState = USB_REQUEST_ERROR;

    if( requestedLen < dataLen )
    {
        sendLen = requestedLen;
    }
    else
    {
        /* The whole data is sent */
    }

    reqState = Usb_Set_EpTxStart( USB_PERIPH_FS, USB_EP_ADDR_IN( 0u ), data, sendLen );

    if( USB_REQUEST_OK != reqState )
    {
        itUsb_StallCnt ++;
    }
    else
    {
        /* Data stage started */
    }
}


/**
 * \brief SETUP callback - the test device answers the standard requests of the enumeration.
 *
 * \param usbId       [in]: USB controller identification
 * \param setupPacket [in]: Received SETUP packet
 */
static void ItUsb_SetupCallback( usb_PeriphId_t usbId, const usb_SetupPacket_t * const setupPacket )
{
    const uint8_t  recipient   = (uint8_t)( setupPacket->RequestType & IT_USB_RECIPIENT_MASK );
    const uint8_t  descType    = (uint8_t)( setupPacket->Value >> IT_USB_BYTE_BITS );
    usb_FlagState_t handled    = USB_FLAG_INACTIVE;

    itUsb_SetupCnt ++;

    if( IT_USB_REQ_GET_DESCRIPTOR == setupPacket->Request )
    {
        if( IT_USB_DESC_DEVICE == descType )
        {
            ItUsb_Send_Control( itUsb_DeviceDescriptor, sizeof( itUsb_DeviceDescriptor ), setupPacket->Length );
            handled = USB_FLAG_ACTIVE;
        }
        else if( IT_USB_DESC_CONFIGURATION == descType )
        {
            ItUsb_Send_Control( itUsb_ConfigDescriptor, sizeof( itUsb_ConfigDescriptor ), setupPacket->Length );
            handled = USB_FLAG_ACTIVE;

            if( sizeof( itUsb_ConfigDescriptor ) <= setupPacket->Length )
            {
                itUsb_ConfigRead = 1u;
            }
            else
            {
                /* The host reads only the beginning of the descriptor */
            }
        }
        else
        {
            /* Strings, device qualifier and others are not supported (stall) */
        }
    }
    else if( IT_USB_REQ_SET_ADDRESS == setupPacket->Request )
    {
        const usb_DevAddr_t      devAddr   = (usb_DevAddr_t)( setupPacket->Value & USB_DEV_ADDR_MAX );
        const usb_RequestState_t addrState = Usb_Set_DeviceAddress( usbId, devAddr );

        if( USB_REQUEST_OK == addrState )
        {
            (void)Usb_Set_EpTxStart( usbId, USB_EP_ADDR_IN( 0u ), USB_NULL_PTR, 0u );
            handled = USB_FLAG_ACTIVE;
        }
        else
        {
            /* Address not set (stall) */
        }
    }
    else if( IT_USB_REQ_SET_CONFIGURATION == setupPacket->Request )
    {
        if( IT_USB_CONFIG_VALUE == setupPacket->Value )
        {
            usb_EpConfig_t     epConfig;
            usb_RequestState_t initState = USB_REQUEST_ERROR;

            epConfig.Address       = IT_USB_EP_BULK_IN;
            epConfig.Type          = USB_EP_TYPE_BULK;
            epConfig.MaxPacketSize = IT_USB_MAX_PACKET;
            epConfig.BufferMode    = USB_EP_BUFFER_SINGLE;

            (void)Usb_Deinit_Endpoint( usbId, IT_USB_EP_BULK_IN );
            (void)Usb_Deinit_Endpoint( usbId, IT_USB_EP_BULK_OUT );

            initState = Usb_Init_Endpoint( usbId, &epConfig );

            if( USB_REQUEST_OK == initState )
            {
                epConfig.Address = IT_USB_EP_BULK_OUT;

                initState = Usb_Init_Endpoint( usbId, &epConfig );

                if( USB_REQUEST_OK == initState )
                {
                    itUsb_ConfigValue = IT_USB_CONFIG_VALUE;
                    itUsb_Configured  = 1u;

                    (void)Usb_Set_EpTxStart( usbId, USB_EP_ADDR_IN( 0u ), USB_NULL_PTR, 0u );
                    handled = USB_FLAG_ACTIVE;
                }
                else
                {
                    /* Bulk OUT endpoint not initialized (stall) */
                }
            }
            else
            {
                /* Bulk IN endpoint not initialized (stall) */
            }
        }
        else if( 0u == setupPacket->Value )
        {
            itUsb_ConfigValue = 0u;
            itUsb_Configured  = 0u;

            (void)Usb_Set_EpTxStart( usbId, USB_EP_ADDR_IN( 0u ), USB_NULL_PTR, 0u );
            handled = USB_FLAG_ACTIVE;
        }
        else
        {
            /* Unknown configuration (stall) */
        }
    }
    else if( IT_USB_REQ_GET_CONFIGURATION == setupPacket->Request )
    {
        itUsb_Reply[ 0 ] = itUsb_ConfigValue;
        ItUsb_Send_Control( itUsb_Reply, 1u, setupPacket->Length );
        handled = USB_FLAG_ACTIVE;
    }
    else if( IT_USB_REQ_GET_STATUS == setupPacket->Request )
    {
        itUsb_Reply[ 0 ] = 0u;
        itUsb_Reply[ 1 ] = 0u;
        ItUsb_Send_Control( itUsb_Reply, IT_USB_REPLY_SIZE, setupPacket->Length );
        handled = USB_FLAG_ACTIVE;
    }
    else if( ( IT_USB_REQ_CLEAR_FEATURE     == setupPacket->Request ) &&
             ( IT_USB_RECIPIENT_ENDPOINT    == recipient            ) &&
             ( IT_USB_FEATURE_ENDPOINT_HALT == setupPacket->Value   )    )
    {
        (void)Usb_Set_EpStallInactive( usbId, (usb_EpAddr_t)( setupPacket->Index & IT_USB_INDEX_EP_MASK ) );
        (void)Usb_Set_EpTxStart( usbId, USB_EP_ADDR_IN( 0u ), USB_NULL_PTR, 0u );
        handled = USB_FLAG_ACTIVE;
    }
    else if( IT_USB_REQ_GET_INTERFACE == setupPacket->Request )
    {
        itUsb_Reply[ 0 ] = 0u;
        ItUsb_Send_Control( itUsb_Reply, 1u, setupPacket->Length );
        handled = USB_FLAG_ACTIVE;
    }
    else if( ( IT_USB_REQ_SET_INTERFACE == setupPacket->Request ) &&
             ( 0u                       == setupPacket->Value   )    )
    {
        (void)Usb_Set_EpTxStart( usbId, USB_EP_ADDR_IN( 0u ), USB_NULL_PTR, 0u );
        handled = USB_FLAG_ACTIVE;
    }
    else
    {
        /* Not supported request (stall) */
    }

    if( USB_FLAG_ACTIVE != handled )
    {
        (void)Usb_Set_EpStallActive( usbId, USB_EP_ADDR_IN( 0u ) );
        (void)Usb_Set_EpStallActive( usbId, USB_EP_ADDR_OUT( 0u ) );

        itUsb_StallCnt ++;
    }
    else
    {
        /* Request is answered */
    }

}


/**
 * \brief Transfer callback - counts the finished data stages of the control transfers.
 *
 * \param usbId      [in]: USB controller identification
 * \param epAddr     [in]: Endpoint address
 * \param xferCnt    [in]: Count of transferred bytes
 * \param xferResult [in]: Result of the transfer
 */
static void ItUsb_XferCallback( usb_PeriphId_t usbId,
                                usb_EpAddr_t epAddr,
                                usb_DataCnt_t xferCnt,
                                usb_XferResult_t xferResult )
{
    (void)usbId;

    if( ( USB_EP_ADDR_IN( 0u ) == epAddr     ) &&
        ( 0u                   <  xferCnt    ) &&
        ( USB_XFER_RESULT_OK   == xferResult )    )
    {
        itUsb_ControlDoneCnt ++;
    }
    else
    {
        /* Status stage or aborted transfer */
    }
}
#endif /* USB_DRD_FS */
