/***************************** Include Files *********************************/

#include "xparameters.h"
#include "xiic.h"
#include <string.h>
#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"
#include "xil_exception.h"
#include "xil_printf.h"
#include "cpu0_storage_trace.h"
#if CPU0_EEPROM_LOG && CPU0_EEPROM_TIMING
#define PARAM_COUNT_IO(addr, field) do { \
    unsigned a_ = (addr); \
    if ((a_ >= 0x1000U && a_ < 0x1090U) || (a_ >= 0x1e00U && a_ < 0x2000U)) \
        ++cpu0_param_io.field; \
} while (0)
#else
#define PARAM_COUNT_IO(addr, field) ((void)0)
#endif
#ifdef SDT
#include "xinterrupt_wrap.h"
#endif

/************************** Constant Definitions *****************************/

/*
 * The following constants map to the XPAR parameters created in the
 * xparameters.h file. They are defined here such that a user can easily
 * change all the needed parameters in one place.
 */
#define	XIIC_BASEADDRESS		XPAR_XIIC_0_BASEADDR

#define INTC_DEVICE_ID		XPAR_SCUGIC_SINGLE_DEVICE_ID
#define IIC_INTR_ID		XPAR_FABRIC_IIC_0_VEC_ID
#define INTC			 	XScuGic
#define INTC_HANDLER		XScuGic_InterruptHandler


/*
 * The following constant defines the address of the IIC Slave device on the
 * IIC bus. Note that since the address is only 7 bits, this constant is the
 * address divided by 2.
 * The 7 bit IIC Slave address of the IIC EEPROM on the ML300/ML310/ML403/ML410/
 * ML501/ML505/ML507/ML510 boards is 0x50. The 7 bit IIC Slave address of the
 * IIC EEPROM on the ML605/SP601/SP605/KC705/ZC702/ZC706 boards is 0x54.
 * Please refer the User Guide's of the respective boards for further
 * information about the IIC slave address of IIC EEPROM's.
 */
#define EEPROM_ADDRESS 		0x50	/* 0xA0 as an 8 bit number. */

/*
 * The IIC_MUX_ADDRESS defines the address of the IIC MUX device on the
 * IIC bus. Note that since the address is only 7 bits, this constant is the
 * address divided by 2.
 * The IIC Slaves on the KC705/ZC702/ZC706 boards are connected to an
 * IIC MUX.
 * IIC_EEPROM_CHANNEL is the Channel number of EEPROM for IIC Mux. On KC705 it
 * is 0x08 and ZC702 is 0x04.Please refer the User Guide's of the respective
 * boards for further information about the Channel number to use EEPROM.
 */
#define IIC_MUX_ADDRESS 		0x74
#define IIC_EEPROM_CHANNEL		0x01

/*
 * This define should be uncommented if there is IIC MUX on the board to which
 * this EEPROM is connected. The boards that have IIC MUX are KC705/ZC702/ZC706.
 */
#define IIC_MUX_ENABLE

/*
 * The page size determines how much data should be written at a time.
 * The ML310/ML300 board supports a page size of 32 and 16.
 * The write function should be called with this as a maximum byte count.
 */
#define PAGE_SIZE   32

/*
 * The Starting address in the IIC EEPROM on which this test is performed.
 */
#define EEPROM_TEST_START_ADDRESS   128

/**************************** Type Definitions *******************************/

/*
 * The AddressType for ML300/ML310/ML410/ML510 boards should be u16 as the address
 * pointer in the on board EEPROM is 2 bytes.
 * The AddressType for ML403/ML501/ML505/ML507/ML605/SP601/SP605/KC705/ZC702
 * /ZC706 boards should be u8 as the address pointer in the on board EEPROM is
 * 1 bytes.
 */
typedef u16 AddressType;

/***************** Macros (Inline Functions) Definitions *********************/

/************************** Function Prototypes ******************************/

int IicEepromExample();

int EepromWriteData(u8 *buffer, u16 byte_count);

int EepromReadData(AddressType Address, u8 *BufferPtr, u16 ByteCount);

static void SendHandler(XIic *InstancePtr);

static void ReceiveHandler(XIic *InstancePtr);

static void StatusHandler(XIic *InstancePtr, int Event);

/************************** Variable Definitions *****************************/

XIic IicInstance;	/* The instance of the IIC device. */

/*
 * Write buffer for writing a page.
 */
static SemaphoreHandle_t g_eeprom_mutex;
#define EEPROM_TIMEOUT_TICKS (pdMS_TO_TICKS(40U) + 1U)

u8 ReadBuffer[PAGE_SIZE];	/* Read buffer for reading a page. */

volatile u8 TransmitComplete;	/* Flag to check completion of Transmission */
volatile u8 ReceiveComplete;	/* Flag to check completion of Reception */

u8 EepromIicAddr;		/* Variable for storing Eeprom IIC address */

/************************** Function Definitions *****************************/

/*****************************************************************************/
/**
* Main function to call the High level EEPROM example.
*
*
* @return	XST_SUCCESS if successful else XST_FAILURE.
*
* @note		None.
*
******************************************************************************/
int Eeprom_Init(void)
{
	int Status;

	xil_printf("IIC eeprom Init\r\n");

	g_eeprom_mutex = xSemaphoreCreateMutex();
	if (g_eeprom_mutex == NULL) return XST_FAILURE;
	Status = IicEepromExample();
	if (Status != XST_SUCCESS) {
		xil_printf("IIC eeprom Example Failed\r\n");
		return XST_FAILURE;
	}
	xil_printf("Successfully ran IIC eeprom Example\r\n");
	return XST_SUCCESS;
}

/*****************************************************************************/
/**
* This function writes, reads, and verifies the data to the IIC EEPROM. It
* does the write as a single page write, performs a buffered read.
*
*
* @return	XST_SUCCESS if successful else XST_FAILURE.
*
* @note		None.
*
******************************************************************************/
int IicEepromExample(void)
{
	// u32 Index;
	int Status;
	XIic_Config *ConfigPtr;	/* Pointer to configuration data */
	// AddressType Address = EEPROM_TEST_START_ADDRESS;
	EepromIicAddr = EEPROM_ADDRESS;

	/*
	 * Initialize the IIC driver so that it is ready to use.
	 */

	ConfigPtr = XIic_LookupConfig(XIIC_BASEADDRESS);
	if (ConfigPtr == NULL) {
		return XST_FAILURE;
	}

	Status = XIic_CfgInitialize(&IicInstance, ConfigPtr,
				    ConfigPtr->BaseAddress);
	if (Status != XST_SUCCESS) {
		return XST_FAILURE;
	}

	/*
	 * Setup the Interrupt System.
	 */

	Status = XSetupInterruptSystem(&IicInstance, &XIic_InterruptHandler,
				       ConfigPtr->IntrId, ConfigPtr->IntrParent,
				       XINTERRUPT_DEFAULT_PRIORITY);
	if (Status != XST_SUCCESS) {
		return XST_FAILURE;
	}

	/*
	 * Set the Handlers for transmit and reception.
	 */
	XIic_SetSendHandler(&IicInstance, &IicInstance,
			    (XIic_Handler) SendHandler);
	XIic_SetRecvHandler(&IicInstance, &IicInstance,
			    (XIic_Handler) ReceiveHandler);
	XIic_SetStatusHandler(&IicInstance, &IicInstance,
			      (XIic_StatusHandler) StatusHandler);



	// /*
	//  * Initialize the data to write and the read buffer.
	//  */
	// if (sizeof(Address) == 1) {
	// 	WriteBuffer[0] = (u8) (EEPROM_TEST_START_ADDRESS);
	// 	EepromIicAddr |= (EEPROM_TEST_START_ADDRESS >> 8) & 0x7;
	// } else {
	// 	WriteBuffer[0] = (u8) (EEPROM_TEST_START_ADDRESS >> 8);
	// 	WriteBuffer[1] = (u8) (EEPROM_TEST_START_ADDRESS);
	// 	ReadBuffer[Index] = 0;
	// }

	// for (Index = 0; Index < PAGE_SIZE; Index++) {
	// 	WriteBuffer[sizeof(Address) + Index] = 0xFF;
	// 	ReadBuffer[Index] = 0;
	// }

	/*
	 * Set the Slave address.
	 */
	Status = XIic_SetAddress(&IicInstance, XII_ADDR_TO_SEND_TYPE,
				 EepromIicAddr);
	if (Status != XST_SUCCESS) {
		return XST_FAILURE;
	}


	// /*
	//  * Write to the EEPROM.
	//  */
	// Status = EepromWriteData(sizeof(Address) + PAGE_SIZE);
	// if (Status != XST_SUCCESS) {
	// 	return XST_FAILURE;
	// }

	// /*
	//  * Read from the EEPROM.
	//  */
	// Status = EepromReadData(ReadBuffer, PAGE_SIZE);
	// if (Status != XST_SUCCESS) {
	// 	return XST_FAILURE;
	// }

	// /*
	//  * Verify the data read against the data written.
	//  */
	// for (Index = 0; Index < PAGE_SIZE; Index++) {
	// 	if (ReadBuffer[Index] != WriteBuffer[Index + sizeof(Address)]) {
	// 		return XST_FAILURE;
	// 	}

	// 	ReadBuffer[Index] = 0;
	// }

	// /*
	//  * Initialize the data to write and the read buffer.
	//  */
	// if (sizeof(Address) == 1) {
	// 	WriteBuffer[0] = (u8) (EEPROM_TEST_START_ADDRESS);
	// } else {
	// 	WriteBuffer[0] = (u8) (EEPROM_TEST_START_ADDRESS >> 8);
	// 	WriteBuffer[1] = (u8) (EEPROM_TEST_START_ADDRESS);
	// 	ReadBuffer[Index] = 0;
	// }

	// for (Index = 0; Index < PAGE_SIZE; Index++) {
	// 	WriteBuffer[sizeof(Address) + Index] = Index;
	// 	ReadBuffer[Index] = 0;
	// }

	// /*
	//  * Write to the EEPROM.
	//  */
	// Status = EepromWriteData(sizeof(Address) + PAGE_SIZE);
	// if (Status != XST_SUCCESS) {
	// 	return XST_FAILURE;
	// }

	// /*
	//  * Read from the EEPROM.
	//  */
	// Status = EepromReadData(ReadBuffer, PAGE_SIZE);
	// if (Status != XST_SUCCESS) {
	// 	return XST_FAILURE;
	// }

	// /*
	//  * Verify the data read against the data written.
	//  */
	// for (Index = 0; Index < PAGE_SIZE; Index++) {
	// 	if (ReadBuffer[Index] != WriteBuffer[Index + sizeof(Address)]) {
	// 		return XST_FAILURE;
	// 	}

	// 	ReadBuffer[Index] = 0;
	// }

	return XST_SUCCESS;
}

/*****************************************************************************/
/**
* This function writes a buffer of data to the IIC serial EEPROM.
*
* @param	ByteCount contains the number of bytes in the buffer to be
*		written.
*
* @return	XST_SUCCESS if successful else XST_FAILURE.
*
* @note		The Byte count should not exceed the page size of the EEPROM as
*		noted by the constant PAGE_SIZE.
*
******************************************************************************/
static int eeprom_send(u8 *buffer, u16 byte_count)
{
    TickType_t start = xTaskGetTickCount();
    TransmitComplete = 1U;
    IicInstance.Stats.TxErrors = 0U;
    if (XIic_Start(&IicInstance) != XST_SUCCESS ||
        XIic_MasterSend(&IicInstance, buffer, byte_count) != XST_SUCCESS)
        return XST_FAILURE;

    while (xTaskGetTickCount() - start < EEPROM_TIMEOUT_TICKS) {
        if (!XIic_IsIicBusy(&IicInstance)) {
            if (IicInstance.Stats.TxErrors != 0U) {
                /* The EEPROM can NACK while its previous page is being written. */
                PARAM_COUNT_IO(((unsigned)buffer[0] << 8) | buffer[1], retries);
                IicInstance.Stats.TxErrors = 0U;
                TransmitComplete = 1U;
                if (XIic_Start(&IicInstance) != XST_SUCCESS ||
                    XIic_MasterSend(&IicInstance, buffer, byte_count) != XST_SUCCESS)
                    return XST_FAILURE;
            } else if (!TransmitComplete) {
                return XIic_Stop(&IicInstance);
            }
        }
        vTaskDelay(1U);
    }
    return XST_FAILURE;
}

static int eeprom_read_locked(AddressType address, u8 *buffer, u16 byte_count);

static int eeprom_write_verified(u8 *buffer, u16 byte_count, int compare_first)
{
    if (!buffer || byte_count <= sizeof(AddressType) ||
        byte_count > sizeof(AddressType) + PAGE_SIZE) return XST_FAILURE;
    AddressType address = ((u16)buffer[0] << 8) | buffer[1];
    u16 length = byte_count - sizeof(AddressType);
    if ((unsigned)address + length > 8192U ||
        address % PAGE_SIZE + length > PAGE_SIZE || !g_eeprom_mutex ||
        xSemaphoreTake(g_eeprom_mutex, EEPROM_TIMEOUT_TICKS) != pdTRUE)
        return XST_FAILURE;

    /* Only the journal can supply a pre-compared write. Both paths hold the
       bus lock through the write-cycle ACK poll and device readback. */
    /* Keep flag writes one byte wide, but use the legacy two-byte IIC read. */
    u16 read_length = (length == 1U && address < 8191U) ? 2U : length;
    u8 previous[PAGE_SIZE];
    int result = compare_first ? eeprom_read_locked(address, previous, read_length)
                               : XST_SUCCESS;
    const u8 *payload = buffer + sizeof(AddressType);
    if (result == XST_SUCCESS && (!compare_first || memcmp(previous, payload, length) != 0)) {
        PARAM_COUNT_IO(address, writes);
        result = eeprom_send(buffer, byte_count);
        if (result == XST_SUCCESS) {
            result = eeprom_read_locked(address, previous, read_length);
            if (result == XST_SUCCESS && memcmp(previous, payload, length) != 0)
                result = XST_FAILURE;
        }
    } else if (result == XST_SUCCESS) {
        PARAM_COUNT_IO(address, skipped);
    }
    if (result != XST_SUCCESS) XIic_Reset(&IicInstance);
    xSemaphoreGive(g_eeprom_mutex);
    return result;
}

int EepromWriteData(u8 *buffer, u16 byte_count)
{
    return eeprom_write_verified(buffer, byte_count, 1);
}

int EepromWriteChanged(u8 *buffer, u16 byte_count)
{
    return eeprom_write_verified(buffer, byte_count, 0);
}

/*****************************************************************************/
/**
* This function reads data from the IIC serial EEPROM into a specified buffer.
*
* @param	BufferPtr contains the address of the data buffer to be filled.
* @param	ByteCount contains the number of bytes in the buffer to be read.
*
* @return	XST_SUCCESS if successful else XST_FAILURE.
*
* @note		None.
*
******************************************************************************/
static int eeprom_read_locked(AddressType address, u8 *buffer, u16 byte_count)
{
    PARAM_COUNT_IO(address, reads);
    u8 pointer[sizeof(AddressType)] = {(u8)(address >> 8), (u8)address};
    int result = eeprom_send(pointer, sizeof(pointer));
    if (result == XST_SUCCESS) {
        TickType_t start = xTaskGetTickCount();
        ReceiveComplete = 1U;
        result = XST_FAILURE;
        if (XIic_Start(&IicInstance) == XST_SUCCESS &&
            XIic_MasterRecv(&IicInstance, buffer, byte_count) == XST_SUCCESS) {
            while (xTaskGetTickCount() - start < EEPROM_TIMEOUT_TICKS) {
                if (!ReceiveComplete && !XIic_IsIicBusy(&IicInstance)) {
                    result = XIic_Stop(&IicInstance);
                    break;
                }
                vTaskDelay(1U);
            }
        }
    }
    return result;
}

int EepromReadData(AddressType address, u8 *buffer, u16 byte_count)
{
    if (!buffer || !byte_count || (unsigned)address + byte_count > 8192U ||
        !g_eeprom_mutex ||
        xSemaphoreTake(g_eeprom_mutex, EEPROM_TIMEOUT_TICKS) != pdTRUE)
        return XST_FAILURE;
    int result = eeprom_read_locked(address, buffer, byte_count);
    if (result != XST_SUCCESS) XIic_Reset(&IicInstance);
    xSemaphoreGive(g_eeprom_mutex);
    return result;
}

/*****************************************************************************/
/**
* This Send handler is called asynchronously from an interrupt
* context and indicates that data in the specified buffer has been sent.
*
* @param	InstancePtr is not used, but contains a pointer to the IIC
*		device driver instance which the handler is being called for.
*
* @return	None.
*
* @note		None.
*
******************************************************************************/
static void SendHandler(XIic *InstancePtr)
{
	TransmitComplete = 0;
}

/*****************************************************************************/
/**
* This Receive handler is called asynchronously from an interrupt
* context and indicates that data in the specified buffer has been Received.
*
* @param	InstancePtr is not used, but contains a pointer to the IIC
*		device driver instance which the handler is being called for.
*
* @return	None.
*
* @note		None.
*
******************************************************************************/
static void ReceiveHandler(XIic *InstancePtr)
{
	ReceiveComplete = 0;
}

/*****************************************************************************/
/**
* This Status handler is called asynchronously from an interrupt
* context and indicates the events that have occurred.
*
* @param	InstancePtr is a pointer to the IIC driver instance for which
*		the handler is being called for.
* @param	Event indicates the condition that has occurred.
*
* @return	None.
*
* @note		None.
*
******************************************************************************/
static void StatusHandler(XIic *InstancePtr, int Event)
{

}

