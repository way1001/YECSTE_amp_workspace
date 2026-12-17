/*
 * line.c
 *
 *  Created on: 2025/10/12
 *      Author: fj-way
 */

/***************************** Include Files *********************************/

#include "xparameters.h"
#include "xgpiops.h"
#include "xstatus.h"
#include "xscugic.h"
#include "xplatform_info.h"
#include "xil_printf.h"
#include "ax58100hw.h"
#include "xinterrupt_wrap.h"
#include "cpu1_fpu_irq.h"

/************************** Constant Definitions ****************************/

#define ETHERCAT_PRIORITY_SAFE   0x20  // =32，安全且比0xA0优先级高

#define   PIN_IRQ     54
#define   PIN_SYNC0   55
#define   PIN_SYNC1   56

#define GPIO_INTERRUPT_ID	XPAR_XGPIOPS_0_INTERRUPTS

#define	XGPIOPS_BASEADDR	XPAR_XGPIOPS_0_BASEADDR

static int GpioIntrExample(XGpioPs *Gpio, UINTPTR BaseAddress);

static void IntrHandler(void *CallBackRef, u32 Bank, u32 Status);

static XGpioPs Gpio; /* The Instance of the GPIO Driver */
CPU1_FPU_IRQ_ENTRY(cpu1_gpio_fpu_irq, XGpioPs_IntrHandler)

int LINE_Init(void)
{
	int Status;

    Status = GpioIntrExample(&Gpio, XGPIOPS_BASEADDR);
	if (Status != XST_SUCCESS) {
		xil_printf("GPIO Interrupt Example Test Failed\r\n");
		return XST_FAILURE;
	}

	xil_printf("Successfully ran GPIO Interrupt Example Test\r\n");
	return XST_SUCCESS;
}

int GpioIntrExample(XGpioPs *Gpio, UINTPTR BaseAddress)
{
	XGpioPs_Config *ConfigPtr;
	int Status;

	/* Initialize the Gpio driver. */
	ConfigPtr = XGpioPs_LookupConfig(BaseAddress);

	if (ConfigPtr == NULL) {
		return XST_FAILURE;
	}
	
	Status = XGpioPs_CfgInitialize(Gpio, ConfigPtr, ConfigPtr->BaseAddr);
	if (Status != XST_SUCCESS)
		return XST_FAILURE;

	/* Run a self-test on the GPIO device. */
	Status = XGpioPs_SelfTest(Gpio);
	if (Status != XST_SUCCESS) {
		return XST_FAILURE;
	}


	XGpioPs_SetDirectionPin(Gpio, PIN_IRQ, 0);
	// XGpioPs_SetDirectionPin(Gpio, PIN_SYNC0, 0);
	// XGpioPs_SetDirectionPin(Gpio, PIN_SYNC1, 0);

	/* Enable falling edge interrupts for the pin. */
	XGpioPs_SetIntrTypePin(Gpio, PIN_IRQ, XGPIOPS_IRQ_TYPE_EDGE_FALLING);

	// XGpioPs_SetIntrTypePin(Gpio, PIN_SYNC0, XGPIOPS_IRQ_TYPE_EDGE_FALLING);

	// XGpioPs_SetIntrTypePin(Gpio, PIN_SYNC1, XGPIOPS_IRQ_TYPE_EDGE_FALLING);



	/* Set the handler for gpio interrupts. */
	XGpioPs_SetCallbackHandler(Gpio, (void *)Gpio, IntrHandler);


	Status = XSetupInterruptSystem(Gpio, (void *)&cpu1_gpio_fpu_irq,
				       GPIO_INTERRUPT_ID,
				       XPAR_XGPIOPS_0_INTERRUPT_PARENT,
				       XINTERRUPT_DEFAULT_PRIORITY);

	if (Status != XST_SUCCESS) {
		return XST_FAILURE;
	}

u32 irq_val = XGpioPs_ReadPin(Gpio, PIN_IRQ);
u32 sync0_val = XGpioPs_ReadPin(Gpio, PIN_SYNC0);
u32 sync1_val = XGpioPs_ReadPin(Gpio, PIN_SYNC1);
xil_printf("Initial pin values: IRQ=%d, SYNC0=%d, SYNC1=%d\r\n", 
           irq_val, sync0_val, sync1_val);
	return XST_SUCCESS;
}


static void IntrHandler(void *CallBackRef, u32 Bank, u32 Status)
{
	XGpioPs *Gpio = (XGpioPs *)CallBackRef;
	(void)Gpio;
// 	u32 IntrStatus;
// 	u32 irq_stat, sync0_stat, sync1_stat;

// 	// (void)Bank;
// 	// (void)Status;

//     u32 bank_stat; // 整个bank的中断状态

//     xil_printf("IntrHandler entered, Bank=%d, Status=0x%x\r\n", Bank, Status);

//     // 读取整个bank的中断状态（而非单个引脚）
// for (volatile int i = 0; i < 1000; i++); // 短暂延迟
// bank_stat = XGpioPs_IntrGetStatus(Gpio, Bank);
//     xil_printf("Bank %d interrupt status: 0x%x\r\n", Bank, bank_stat);

// 	    // 读取中断状态（清零前）
//     irq_stat = XGpioPs_IntrGetStatusPin(Gpio, PIN_IRQ);
//     sync0_stat = XGpioPs_IntrGetStatusPin(Gpio, PIN_SYNC0);
//     sync1_stat = XGpioPs_IntrGetStatusPin(Gpio, PIN_SYNC1);
//     xil_printf("Before clear: IRQ=%d, SYNC0=%d, SYNC1=%d\r\n", 
//                irq_stat, sync0_stat, sync1_stat);



// 	IntrStatus = XGpioPs_IntrGetStatusPin(Gpio, PIN_IRQ);
// 	if (IntrStatus != (u32)0) {
// 		XGpioPs_IntrClearPin(Gpio, PIN_IRQ);
// 		EcatIsr();
// 	}

// 	IntrStatus = XGpioPs_IntrGetStatusPin(Gpio, PIN_SYNC0);
// 	if (IntrStatus != (u32)0) {
// 		//XGpioPs_IntrClearPin(GpioInstancePtr, PIN_SYNC0);
// 		//KeyNumber |= 0x02;
// 		XGpioPs_IntrClearPin(Gpio, PIN_SYNC0);
// 		Sync0Isr();
// 		//return;
// 	}

// 	IntrStatus = XGpioPs_IntrGetStatusPin(Gpio, PIN_SYNC1);
// 	if (IntrStatus != (u32)0) {
// 		XGpioPs_IntrClearPin(Gpio, PIN_SYNC1);
// 		Sync1Isr();
// 	}
    // xil_printf("IntrHandler entered, Bank=%d, Status=0x%x\r\n", Bank, Status);

    // 方法1：直接使用Status参数判断（推荐）
    if (Bank == 2) {  // 你的引脚都在Bank2
        if (Status & (1 << (PIN_IRQ - 54))) {    // 54对应bit0
            // XGpioPs_IntrClearPin(Gpio, PIN_IRQ);
            EcatIsr();
        }
        if (Status & (1 << (PIN_SYNC0 - 54))) {  // 55对应bit1  
            // XGpioPs_IntrClearPin(Gpio, PIN_SYNC0);
            Sync0Isr();
        }
        if (Status & (1 << (PIN_SYNC1 - 54))) {  // 56对应bit2
            // XGpioPs_IntrClearPin(Gpio, PIN_SYNC1);
            Sync1Isr();
        }
    }

}

// /*
//  * The following constants map to the names of the hardware instances that
//  * were created in the EDK XPS system.  They are defined here such that
//  * the user can easily change all the needed device IDs in one place.
//  */
// // #define GPIO_DEVICE_ID		XPAR_XGPIOPS_0_DEVICE_ID
// #define GPIO_GPIO0_BASEADDR XPAR_GPIO0_BASEADDR
// #define INTC_DEVICE_ID		XPAR_SCUGIC_SINGLE_DEVICE_ID
// #define GPIO_INTERRUPT_ID	XPAR_XGPIOPS_0_INTR

// /* The following constants define the GPIO banks that are used. */
// #define GPIO_BANK	        XGPIOPS_BANK2  /* Bank 0 of the GPIO Device */

// /*
//  * The following constant is used to wait after an KEY is turned on to make
//  * sure that it is visible to the human eye.  This constant might need to be
//  * tuned for faster or slower processor speeds.
//  */
// #define   PIN_IRQ     54
// #define   PIN_SYNC0   55
// #define   PIN_SYNC1   56

// /**************************** Type Definitions ******************************/

// /***************** Macros (Inline Functions) Definitions *******************/

// /************************** Function Prototypes ****************************/

// // int LINE_InitDevice(XScuGic *IntcInstancePtr, XGpioPs *GpioInstancePtr, u16 DeviceId);
// int LINE_InitDevice(XScuGic *IntcInstancePtr, XGpioPs *GpioInstancePtr, u32 BaseAddress);
// static int LINE_SetupIntrSystem(XScuGic *GicInstancePtr, XGpioPs *GpioInstancePtr,
// 				u16 GpioIntrId);
// static void LINE_IntrHandler(void *CallBackRef, u32 Bank, u32 Status);

// /************************** Variable Definitions **************************/


// /*
//  * The following are declared globally so they are zeroed and so they are
//  * easily accessible from a debugger.
//  */
// //extern XGpioPs GpioInstance; /* The Instance of the GPIO Driver */

// XScuGic xInterruptController; /* The Instance of the Interrupt Controller Driver */


// volatile int KeyNumber = 0;

// XGpioPs GpioInstance;


// /*****************************************************************************/
// /**
// *
// * Main function to call the example.
// *
// * @param	None
// *
// * @return
// *		- XST_SUCCESS if the example has completed successfully.
// *		- XST_FAILURE if the example has failed.
// *
// * @note		None
// *
// ******************************************************************************/
// int LINE_Init(void)
// {
// 	int Status;

// 	Status = LINE_InitDevice(&xInterruptController, &GpioInstance, GPIO_GPIO0_BASEADDR);
// 	return Status;
// }



// /*****************************************************************************/
// /**
// *
// * Main function to call the example.
// *
// * @param	None
// *
// * @return
// *		- XST_SUCCESS if the example has completed successfully.
// *		- XST_FAILURE if the example has failed.
// *
// * @note		None
// *
// ******************************************************************************/
// void LINE_Test(void)
// {

// 	while (1) {
// 		/*
// 		 * Wait for the first timer counter to expire as indicated by
// 		 * the shared variable which the handler will increment.
// 		 */
// 		if(KeyNumber != 0){
// 			if(KeyNumber & 0x01)
// 				xil_printf("KEY0 is press down.\r\n");

// 			if(KeyNumber & 0x02)
// 				xil_printf("KEY1 is press down.\r\n");

// 			if(KeyNumber & 0x04)
// 				xil_printf("KEY2 is press down.\r\n");

// 			KeyNumber = 0;
// 		}
// 	}
// }


// /****************************************************************************/
// /**
// * This function shows the usage of interrupt fucntionality of the GPIO device.
// * It is responsible for initializing the GPIO device, setting up interrupts and
// * providing a foreground loop such that interrupts can occur in the background.
// *
// * @param	Intc is a pointer to the XScuGic driver Instance.
// * @param	Gpio is a pointer to the XGpioPs driver Instance.
// * @param	DeviceId is the XPAR_<Gpio_Instance>_PS_DEVICE_ID value
// *		from xparameters.h.
// * @param	GpioIntrId is XPAR_<GIC>_<GPIO_Instance>_VEC_ID value
// *		from xparameters.h
// *
// * @return
// *		- XST_SUCCESS if the example has completed successfully.
// *		- XST_FAILURE if the example has failed.
// *
// * @note		None
// *
// *****************************************************************************/
// // int LINE_InitDevice(XScuGic *IntcInstancePtr, XGpioPs *GpioInstancePtr, u16 DeviceId)
// int LINE_InitDevice(XScuGic *IntcInstancePtr, XGpioPs *GpioInstancePtr, u32 BaseAddress)
// {
// 	XGpioPs_Config *ConfigPtr;
// 	int Status;

// 	/* Initialize the Gpio driver. */
// 	ConfigPtr = XGpioPs_LookupConfig(BaseAddress);

// 	if (ConfigPtr == NULL) {
// 		return XST_FAILURE;
// 	}
// 	XGpioPs_CfgInitialize(GpioInstancePtr, ConfigPtr, ConfigPtr->BaseAddr);

// 	/* Run a self-test on the GPIO device. */
// 	Status = XGpioPs_SelfTest(GpioInstancePtr);
// 	if (Status != XST_SUCCESS) {
// 		return XST_FAILURE;
// 	}

// 	/* Set the direction for the specified pin to be input */
// 	XGpioPs_SetDirectionPin(GpioInstancePtr, PIN_IRQ, 0);
// 	XGpioPs_SetDirectionPin(GpioInstancePtr, PIN_SYNC0, 0);
// 	XGpioPs_SetDirectionPin(GpioInstancePtr, PIN_SYNC1, 0);

// 	LINE_SetupIntrSystem(IntcInstancePtr, GpioInstancePtr, GPIO_INTERRUPT_ID);

// 	/* Enable falling edge interrupts for the pin. */
// 	XGpioPs_SetIntrTypePin(GpioInstancePtr, PIN_IRQ, XGPIOPS_IRQ_TYPE_EDGE_FALLING);

// 	XGpioPs_SetIntrTypePin(GpioInstancePtr, PIN_SYNC0, XGPIOPS_IRQ_TYPE_EDGE_FALLING);

// 	XGpioPs_SetIntrTypePin(GpioInstancePtr, PIN_SYNC1, XGPIOPS_IRQ_TYPE_EDGE_FALLING);

// 	/* Clear interrupts status for the pin. */
// 	XGpioPs_IntrClearPin(GpioInstancePtr, PIN_IRQ);

// 	XGpioPs_IntrClearPin(GpioInstancePtr, PIN_SYNC0);

// 	XGpioPs_IntrClearPin(GpioInstancePtr, PIN_SYNC1);

// 	/* Enable interrupts for the pin. */
// 	//XGpioPs_IntrEnablePin(GpioInstancePtr, PIN_IRQ);

// 	//XGpioPs_IntrEnablePin(GpioInstancePtr, PIN_SYNC0);

// 	//XGpioPs_IntrEnablePin(GpioInstancePtr, PIN_SYNC1);

// 	return XST_SUCCESS;
// }



// /*****************************************************************************/
// /**
// *
// * This function sets up the interrupt system for the example. It enables falling
// * edge interrupts for all the pins of bank 0 in the GPIO device.
// *
// * @param	GicInstancePtr is a pointer to the XScuGic driver Instance.
// * @param	GpioInstancePtr contains a pointer to the instance of the GPIO
// *		component which is going to be connected to the interrupt
// *		controller.
// * @param	GpioIntrId is the interrupt Id and is typically
// *		XPAR_<GICPS>_<GPIOPS_instance>_VEC_ID value from
// *		xparameters.h.
// *
// * @return	XST_SUCCESS if successful, otherwise XST_FAILURE.
// *
// * @note		None.
// *
// ****************************************************************************/
// static int LINE_SetupIntrSystem(XScuGic *GicInstancePtr, XGpioPs *GpioInstancePtr,
// 				u16 GpioIntrId)
// {
// 	int Status;

// 	XScuGic_Config *IntcConfig; /* Instance of the interrupt controller */

// 	Xil_ExceptionInit();

// 	/*
// 	 * Initialize the interrupt controller driver so that it is ready to
// 	 * use.
// 	 */
// 	IntcConfig = XScuGic_LookupConfig(INTC_DEVICE_ID);
// 	if (NULL == IntcConfig) {
// 		return XST_FAILURE;
// 	}

// 	Status = XScuGic_CfgInitialize(GicInstancePtr, IntcConfig,
// 					IntcConfig->CpuBaseAddress);
// 	if (Status != XST_SUCCESS) {
// 		return XST_FAILURE;
// 	}


// 	/*
// 	 * Connect the interrupt controller interrupt handler to the hardware
// 	 * interrupt handling logic in the processor.
// 	 */
// 	Xil_ExceptionRegisterHandler(XIL_EXCEPTION_ID_INT,
// 				(Xil_ExceptionHandler)XScuGic_InterruptHandler,
// 				GicInstancePtr);

// 	/*
// 	 * Connect the device driver handler that will be called when an
// 	 * interrupt for the device occurs, the handler defined above performs
// 	 * the specific interrupt processing for the device.
// 	 */
// 	Status = XScuGic_Connect(GicInstancePtr, GpioIntrId,
// 				(Xil_ExceptionHandler)LINE_IntrHandler,
// 				(void *)GpioInstancePtr);
// 	if (Status != XST_SUCCESS) {
// 		return Status;
// 	}

// 	/* Enable the interrupt for the GPIO device. */
// 	XScuGic_Enable(GicInstancePtr, GpioIntrId);


// 	/* Enable interrupts in the Processor. */
// 	//Xil_ExceptionEnableMask(XIL_EXCEPTION_IRQ);

// 	return XST_SUCCESS;
// }






// /****************************************************************************/
// /**
// * This function is the user layer callback function for the bank 0 interrupts of
// * the GPIO device. It checks if all the switches have been pressed to stop the
// * interrupt processing and exit from the example.
// *
// * @param	CallBackRef is a pointer to the upper layer callback reference.
// * @param	Status is the Interrupt status of the GPIO bank.
// *
// * @return	None.
// *
// * @note		None.
// *
// ******************************************************************************/
void ESC_EnableInterrupt(void)
{
	/* Enable interrupts for the pin. */
	XGpioPs_IntrEnablePin(&Gpio, PIN_IRQ);
}


// /****************************************************************************/
// /**
// * This function is the user layer callback function for the bank 0 interrupts of
// * the GPIO device. It checks if all the switches have been pressed to stop the
// * interrupt processing and exit from the example.
// *
// * @param	CallBackRef is a pointer to the upper layer callback reference.
// * @param	Status is the Interrupt status of the GPIO bank.
// *
// * @return	None.
// *
// * @note		None.
// *
// ******************************************************************************/
void ESC_DisableInterrupt(void)
{
	/* Enable interrupts for the pin. */
	XGpioPs_IntrDisablePin(&Gpio, PIN_IRQ);
}


// /****************************************************************************/
// /**
// * This function is the user layer callback function for the bank 0 interrupts of
// * the GPIO device. It checks if all the switches have been pressed to stop the
// * interrupt processing and exit from the example.
// *
// * @param	CallBackRef is a pointer to the upper layer callback reference.
// * @param	Status is the Interrupt status of the GPIO bank.
// *
// * @return	None.
// *
// * @note		None.
// *
// ******************************************************************************/
void ESC_ClearInterruptFlag(void)
{
	/* Clear interrupts flag for the pin. */
	XGpioPs_IntrClearPin(&Gpio, PIN_IRQ);
}


// /****************************************************************************/
// /**
// * This function is the user layer callback function for the bank 0 interrupts of
// * the GPIO device. It checks if all the switches have been pressed to stop the
// * interrupt processing and exit from the example.
// *
// * @param	CallBackRef is a pointer to the upper layer callback reference.
// * @param	Status is the Interrupt status of the GPIO bank.
// *
// * @return	None.
// *
// * @note		None.
// *
// ******************************************************************************/
int ESC_CheckInterruptActive(void)
{
	u32 PinStatus;

	/* Push the switch button */
	PinStatus = XGpioPs_ReadPin(&Gpio, PIN_IRQ);

// 	u32 lvl  = XGpioPs_ReadPin(&Gpio, PIN_IRQ);        // 脚电平
// u32 sts  = XGpioPs_IntrGetStatusPin(&Gpio, PIN_IRQ); // 中断标志
// u32 ena  = XGpioPs_IntrGetEnabledPin(&Gpio, PIN_IRQ); // 是否已使能
// xil_printf("lvl=%d sts=%d ena=%d\r\n", lvl, sts, ena);

	if (PinStatus == (u32)0)
		return TRUE;
	else
		return FALSE;
}


// /****************************************************************************/
// /**
// * This function is the user layer callback function for the bank 0 interrupts of
// * the GPIO device. It checks if all the switches have been pressed to stop the
// * interrupt processing and exit from the example.
// *
// * @param	CallBackRef is a pointer to the upper layer callback reference.
// * @param	Status is the Interrupt status of the GPIO bank.
// *
// * @return	None.
// *
// * @note		None.
// *
// ******************************************************************************/
void SYNC0_EnableInterrupt(void)
{
	/* Enable interrupts for the pin. */
	XGpioPs_IntrEnablePin(&Gpio, PIN_SYNC0);
}


// /****************************************************************************/
// /**
// * This function is the user layer callback function for the bank 0 interrupts of
// * the GPIO device. It checks if all the switches have been pressed to stop the
// * interrupt processing and exit from the example.
// *
// * @param	CallBackRef is a pointer to the upper layer callback reference.
// * @param	Status is the Interrupt status of the GPIO bank.
// *
// * @return	None.
// *
// * @note		None.
// *
// ******************************************************************************/
void SYNC0_DisableInterrupt(void)
{
	/* Enable interrupts for the pin. */
	XGpioPs_IntrDisablePin(&Gpio, PIN_SYNC0);
}


// /****************************************************************************/
// /**
// * This function is the user layer callback function for the bank 0 interrupts of
// * the GPIO device. It checks if all the switches have been pressed to stop the
// * interrupt processing and exit from the example.
// *
// * @param	CallBackRef is a pointer to the upper layer callback reference.
// * @param	Status is the Interrupt status of the GPIO bank.
// *
// * @return	None.
// *
// * @note		None.
// *
// ******************************************************************************/
void SYNC0_ClearInterruptFlag(void)
{
	/* Clear interrupts flag for the pin. */
	XGpioPs_IntrClearPin(&Gpio, PIN_SYNC0);
}



// /****************************************************************************/
// /**
// * This function is the user layer callback function for the bank 0 interrupts of
// * the GPIO device. It checks if all the switches have been pressed to stop the
// * interrupt processing and exit from the example.
// *
// * @param	CallBackRef is a pointer to the upper layer callback reference.
// * @param	Status is the Interrupt status of the GPIO bank.
// *
// * @return	None.
// *
// * @note		None.
// *
// ******************************************************************************/
int SYNC0_CheckInterruptActive(void)
{
	u32 PinStatus;

	/* Push the switch button */
	PinStatus = XGpioPs_ReadPin(&Gpio, PIN_SYNC0);
	if (PinStatus == (u32)0)
		return TRUE;
	else
		return FALSE;
}




// /****************************************************************************/
// /**
// * This function is the user layer callback function for the bank 0 interrupts of
// * the GPIO device. It checks if all the switches have been pressed to stop the
// * interrupt processing and exit from the example.
// *
// * @param	CallBackRef is a pointer to the upper layer callback reference.
// * @param	Status is the Interrupt status of the GPIO bank.
// *
// * @return	None.
// *
// * @note		None.
// *
// ******************************************************************************/
void SYNC1_EnableInterrupt(void)
{
	/* Enable interrupts for the pin. */
	XGpioPs_IntrEnablePin(&Gpio, PIN_SYNC1);
}


// /****************************************************************************/
// /**
// * This function is the user layer callback function for the bank 0 interrupts of
// * the GPIO device. It checks if all the switches have been pressed to stop the
// * interrupt processing and exit from the example.
// *
// * @param	CallBackRef is a pointer to the upper layer callback reference.
// * @param	Status is the Interrupt status of the GPIO bank.
// *
// * @return	None.
// *
// * @note		None.
// *
// ******************************************************************************/
void SYNC1_DisableInterrupt(void)
{
	/* Enable interrupts for the pin. */
	XGpioPs_IntrDisablePin(&Gpio, PIN_SYNC1);
}


// /****************************************************************************/
// /**
// * This function is the user layer callback function for the bank 0 interrupts of
// * the GPIO device. It checks if all the switches have been pressed to stop the
// * interrupt processing and exit from the example.
// *
// * @param	CallBackRef is a pointer to the upper layer callback reference.
// * @param	Status is the Interrupt status of the GPIO bank.
// *
// * @return	None.
// *
// * @note		None.
// *
// ******************************************************************************/
void SYNC1_ClearInterruptFlag(void)
{
	/* Clear interrupts flag for the pin. */
	XGpioPs_IntrClearPin(&Gpio, PIN_SYNC1);
}



// /****************************************************************************/
// /**
// * This function is the user layer callback function for the bank 0 interrupts of
// * the GPIO device. It checks if all the switches have been pressed to stop the
// * interrupt processing and exit from the example.
// *
// * @param	CallBackRef is a pointer to the upper layer callback reference.
// * @param	Status is the Interrupt status of the GPIO bank.
// *
// * @return	None.
// *
// * @note		None.
// *
// ******************************************************************************/
int SYNC1_CheckInterruptActive(void)
{
	u32 PinStatus;

	/* Push the switch button */
	PinStatus = XGpioPs_ReadPin(&Gpio, PIN_SYNC1);
	if (PinStatus == (u32)0)
		return TRUE;
	else
		return FALSE;
}


// /****************************************************************************/
// /**
// * This function is the user layer callback function for the bank 0 interrupts of
// * the GPIO device. It checks if all the switches have been pressed to stop the
// * interrupt processing and exit from the example.
// *
// * @param	CallBackRef is a pointer to the upper layer callback reference.
// * @param	Status is the Interrupt status of the GPIO bank.
// *
// * @return	None.
// *
// * @note		None.
// *
// ******************************************************************************/
// static void LINE_IntrHandler(void *CallBackRef, u32 Bank, u32 Status)
// {
// 	XGpioPs *GpioInstancePtr = (XGpioPs *)CallBackRef;

// 	u32 IntrStatus;
// //	u32 IntrEnable;
// //
// //	/* Push the switch button */
// //	IntrStatus = XGpioPs_IntrGetStatusPin(GpioInstancePtr, PIN_IRQ);
// //	IntrEnable = XGpioPs_IntrGetEnabledPin(GpioInstancePtr, PIN_IRQ);
// //	if (IntrStatus && IntrEnable != (u32)0) {
// //		//XGpioPs_IntrClearPin(GpioInstancePtr, PIN_IRQ);
// //		//KeyNumber |= 0x01;
// //		EcatIsr();
// //	}
// //
// //	/* Push the switch button */
// //	IntrStatus = XGpioPs_IntrGetStatusPin(GpioInstancePtr, PIN_SYNC0);
// //	IntrEnable = XGpioPs_IntrGetEnabledPin(GpioInstancePtr, PIN_SYNC0);
// //	if (IntrStatus && IntrEnable != (u32)0) {
// //		//XGpioPs_IntrClearPin(GpioInstancePtr, PIN_SYNC0);
// //		//KeyNumber |= 0x02;
// //		Sync0Isr();
// //	}
// //
// //	/* Push the switch button */
// //	IntrStatus = XGpioPs_IntrGetStatusPin(GpioInstancePtr, PIN_SYNC1);
// //	IntrEnable = XGpioPs_IntrGetEnabledPin(GpioInstancePtr, PIN_SYNC1);
// //	if (IntrStatus && IntrEnable != (u32)0) {
// //		//XGpioPs_IntrClearPin(GpioInstancePtr, PIN_SYNC1);
// //		//KeyNumber |= 0x04;
// //		Sync1Isr();
// //	}



// 	/* Push the switch button */
// 	IntrStatus = XGpioPs_IntrGetStatusPin(GpioInstancePtr, PIN_IRQ);
// 	if (IntrStatus != (u32)0) {
// 		//XGpioPs_IntrClearPin(GpioInstancePtr, PIN_IRQ);
// 		//KeyNumber |= 0x01;
// 		EcatIsr();
// 		//return;
// 	}

// 	/* Push the switch button */
// 	IntrStatus = XGpioPs_IntrGetStatusPin(GpioInstancePtr, PIN_SYNC0);
// 	if (IntrStatus != (u32)0) {
// 		//XGpioPs_IntrClearPin(GpioInstancePtr, PIN_SYNC0);
// 		//KeyNumber |= 0x02;
// 		Sync0Isr();
// 		//return;
// 	}

// 	/* Push the switch button */
// 	IntrStatus = XGpioPs_IntrGetStatusPin(GpioInstancePtr, PIN_SYNC1);
// 	if (IntrStatus != (u32)0) {
// 		//XGpioPs_IntrClearPin(GpioInstancePtr, PIN_SYNC1);
// 		//KeyNumber |= 0x04;
// 		Sync1Isr();
// 		//return;
// 	}
// }


