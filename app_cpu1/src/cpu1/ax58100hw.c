/*******************************************************************************
 ax58100 Hardware Abtraction Layer - Implementation file

  Company:
    Microchip Technology Inc.

  File Name:
    58100_HW.c

  Description:
    This file  cContains the functional implementation of ax58100 Hardware
Abtraction Layer

  Change History:
    Version		Changes
        0.1			Initial version.
        0.2			-
        0.3			-
        0.4			*Disabled Sync Manager & Application Layer Event
Requests. *Commented out the ISR call backs related to Sync Manager & AL Event
Request. 1.0			*Enabled Sync Manager & Application Layer Event
Requests. *Added ISR call backs related to Sync Manager & AL Event Request.
*******************************************************************************/

/*******************************************************************************
Copyright (c) 2015 released Microchip Technology Inc.  All rights reserved.

Microchip licenses to you the right to use, modify, copy and distribute
Software only when embedded on a Microchip microcontroller or digital signal
controller that is integrated into your product or third party product
(pursuant to the sublicense terms in the accompanying license agreement).

You should refer to the license agreement accompanying this Software for
additional information regarding your rights and obligations.

SOFTWARE AND DOCUMENTATION ARE PROVIDED AS IS WITHOUT WARRANTY OF ANY KIND,
EITHER EXPRESS OR IMPLIED, INCLUDING WITHOUT LIMITATION, ANY WARRANTY OF
MERCHANTABILITY, TITLE, NON-INFRINGEMENT AND FITNESS FOR A PARTICULAR PURPOSE.
IN NO EVENT SHALL MICROCHIP OR ITS LICENSORS BE LIABLE OR OBLIGATED UNDER
CONTRACT, NEGLIGENCE, STRICT LIABILITY, CONTRIBUTION, BREACH OF WARRANTY, OR
OTHER LEGAL EQUITABLE THEORY ANY DIRECT OR INDIRECT DAMAGES OR EXPENSES
INCLUDING BUT NOT LIMITED TO ANY INCIDENTAL, SPECIAL, INDIRECT, PUNITIVE OR
CONSEQUENTIAL DAMAGES, LOST PROFITS OR LOST DATA, COST OF PROCUREMENT OF
SUBSTITUTE GOODS, TECHNOLOGY, SERVICES, OR ANY CLAIMS BY THIRD PARTIES
(INCLUDING BUT NOT LIMITED TO ANY DEFENSE THEREOF), OR OTHER SIMILAR COSTS.
 *******************************************************************************/

///////////////////////////////////////////////////////////////////////////////
// Included files

#include "xil_exception.h"
#include "xil_printf.h"
#include "xparameters.h"
#include "xscugic.h"
#include "xstatus.h"
#include <stdio.h>
#include <xil_io.h>

#include "ecat_def.h"

#include "ecatslv.h"

#define _58100_HW_ 1
#include "ax58100hw.h"

#undef _58100_HW_
#define _58100_HW_ 0

//#include "ax58100hw.h"

#include "ecatappl.h"

//#include "line.h"
//#include "spi_driver.h"
// #include "timer.h"

///////////////////////////////////////////////////////////////////////////////
// Internal Type Defines

typedef union {
  unsigned short Word;
  unsigned char Byte[2];
} UBYTETOWORD;

typedef union {
  UINT8 Byte[2];
  UINT16 Word;
} UALEVENT;

/*-----------------------------------------------------------------------------------------
------
------    LED defines
------
-----------------------------------------------------------------------------------------*/

//#define LED_ECATRED                    LATDbits.LATD1

// #define USE_SPI
//#define HBI_INDEXED_16BIT
///////////////////////////////////////////////////////////////////////////////
// Global Interrupt setting

#define DISABLE_GLOBAL_INT Xil_ExceptionDisable()
#define ENABLE_GLOBAL_INT Xil_ExceptionEnable()
#define DISABLE_AL_EVENT_INT DISABLE_GLOBAL_INT
#define ENABLE_AL_EVENT_INT ENABLE_GLOBAL_INT

///////////////////////////////////////////////////////////////////////////////
// ESC Interrupt
// 0 - falling edge 1-
#define ACK_ESC_INT ESC_ClearInterruptFlag()
#define IS_ESC_INT_ACTIVE (ESC_CheckInterruptActive() == TRUE)

///////////////////////////////////////////////////////////////////////////////
// SYNC0 Interrupt
#define DISABLE_SYNC0_INT SYNC0_DisableInterrupt()
#define ENABLE_SYNC0_INT SYNC0_EnableInterrupt()
#define ACK_SYNC0_INT SYNC0_ClearInterruptFlag()
#define IS_SYNC0_INT_ACTIVE (SYNC0_CheckInterruptActive() == TRUE)

///////////////////////////////////////////////////////////////////////////////
// SYNC1 Interrupt
#define DISABLE_SYNC1_INT SYNC1_DisableInterrupt()
#define ENABLE_SYNC1_INT SYNC1_EnableInterrupt()
#define ACK_SYNC1_INT SYNC1_ClearInterruptFlag()
#define IS_SYNC1_INT_ACTIVE (SYNC1_CheckInterruptActive() == TRUE)

///////////////////////////////////////////////////////////////////////////////
// Hardware timer
#define STOP_ECAT_TIMER TIMER_Stop()             // EXTMR_Stop()
#define INIT_ECAT_TIMER TIMER_Init()             // EXTMR_Init()
#define START_ECAT_TIMER TIMER_Start()           // EXTMR_Start()
#define ACK_TIMER_INT TIMER_ClearInterruptFlag() // EXTMR_ClearInterruptFlag()

//#define  DISABLE_TIMER_INT        TTC_DisableInterrupt()
//#define  ENABLE_TIMER_INT         TTC_EnableInterrupt()

///////////////////////////////////////////////////////////////////////////////
// Internal Variables

UALEVENT EscALEvent; // contains the content of the ALEvent register (0x220),
                     // this variable is updated on each Access to the Esc
UINT16 nAlEventMask; // current ALEventMask (content of register 0x204:0x205)
TSYNCMAN TmpSyncMan;

///////////////////////////////////////////////////////////////////////////////
// Internal functions
/*
 * 描述:  mem_copy_u16
 * 功能:  存储器拷贝，一次拷贝2个字节
 * 入口:  dst---目标地址的指针
 * 		 src---源地址的指针
 *		 size_of_u16---拷贝的长度---单位是word
 * 出口:  无
 */

// void mem_copy_u16(volatile unsigned short *dst, volatile unsigned short *src,
// unsigned long size_of_u16)
// {
// 	for (; size_of_u16 > 0; size_of_u16--)
// 	{
// 		*dst++ = *src++;
// 	}
// }

/*******************************************************************************
  Function:
    void GetInterruptRegister(void)

  Summary:
    The function operates a SPI access without addressing.

  Description:
    The first two bytes of an access to the EtherCAT ASIC always deliver the
  AL_Event register (0x220). It will be saved in the global "EscALEvent"
  *****************************************************************************/

// static void GetInterruptRegister(void)
// {
//       DISABLE_AL_EVENT_INT;
//       HW_EscRead((MEM_ADDR*)EscALEvent.Byte, ESC_AL_EVENT_OFFSET, 2);
//       ENABLE_AL_EVENT_INT;

// }

/*******************************************************************************
  Function:
    void ISR_GetInterruptRegister(void)

  Summary:
    The function operates a SPI access without addressing.
        Shall be implemented if interrupts are supported else this function is
  equal to "GetInterruptRegsiter()"

  Description:
    The first two bytes of an access to the EtherCAT ASIC always deliver the
  AL_Event register (0x220). It will be saved in the global "EscALEvent"
  *****************************************************************************/

// static void ISR_GetInterruptRegister(void)
// {
// 	HW_EscReadIsr((MEM_ADDR*)EscALEvent.Byte, ESC_AL_EVENT_OFFSET, 2);
// }

///////////////////////////////////////////////////////////////////////////////
// Exported HW Access functions

/*******************************************************************************
  Function:
    UINT8 HW_Init(void)

  Summary:
    This function intialize the Process Data Interface (PDI) and the host
  controller.

  Description:

  *****************************************************************************/
//   u32 epc_read(u32 offset) {
//     // 计算绝对地址 = 基地址 + 偏移量（偏移量需按 EPC 时序要求对齐，如 16/32
//     位） u32 addr = XPAR_AXI_EPC_0_BASEADDR + offset;
//     // 通过 Xilinx 库函数读取 32 位数据（根据 EPC 位宽可调整为 8/16 位）
// return Xil_In16(addr);
// }

UINT8 HW_Init(void) {

  UINT32 intMask;

  UINT16 u16PdiCtrl = 0;
  UINT32 timeout;

  /* ---------- 1. 等待 PDI 就绪（加超时） ---------- */
  timeout = 10000000; /* 根据主频调整，一般 100ms~1s 足够 */
  do {
    HW_EscReadWord(u16PdiCtrl, ESC_PDI_CONTROL_OFFSET);
    if (--timeout == 0) {
      xil_printf("[HW_Init] PDI control timeout, u16PdiCtrl=0x%d\r\n",
                 u16PdiCtrl);
      return XST_FAILURE;
    }
  } while ((u16PdiCtrl & 0xFF) != 0x08);

  /* ---------- 2. Configure AL Event Mask as 16-bit register ---------- */
  timeout = 1000000;
  do {
    UINT16 eventMask = 0x0093U;
    HW_EscWriteWord(eventMask, ESC_AL_EVENTMASK_OFFSET);
    eventMask = 0U;
    HW_EscReadWord(eventMask, ESC_AL_EVENTMASK_OFFSET);
    if (eventMask == 0x0093U) {
      xil_printf("[HW_Init] AL EventMask ready: 0x%x\r\n", (unsigned int)eventMask);
      break;
    }
    if (--timeout == 0U) {
      xil_printf("[HW_Init] AL EventMask timeout, readback=0x%x\r\n", (unsigned int)eventMask);
      return XST_FAILURE;
    }
  } while (1);
  {
    UINT16 eventMask = 0U;
    HW_EscWriteWord(eventMask, ESC_AL_EVENTMASK_OFFSET);
  }

  /* ---------- 3. 这里只做配置，不开任何中断/定时器 ---------- */
  /* ENABLE_SYNC0_INT / ENABLE_SYNC1_INT / INIT_ECAT_TIMER /
     START_ECAT_TIMER / ENABLE_ESC_INT / ENABLE_GLOBAL_INT
     全部搬到 HW_StartInterrupts() */

  //   //	/* Check Chip ID */
  //   //	if (HW_CheckVendorProductID() < 0)
  //   //	{
  //   //		return 2;
  //   //	}

  // #if DC_SUPPORTED

  //   // INIT_SYNC0_INT
  //   // INIT_SYNC1_INT

  //   ENABLE_SYNC0_INT;
  //   ENABLE_SYNC1_INT;

  // #endif
  //   INIT_ECAT_TIMER;
  //   START_ECAT_TIMER;

  //   //    INIT_ESC_INT;
  //   // HW_ResetALEventMask(0);
  //   ENABLE_ESC_INT();

  //   /* enable all interrupts */
  //   ENABLE_GLOBAL_INT;

  return 0;
}

/*******************************************************************************
  Function:
    void HW_StartInterrupts(void)

  Summary:
    在 SSC 初始化完成、EtherCAT 任务已经跑起来之后，再打开所有中断和定时器。
    严禁在调度器启动前调用。
  *****************************************************************************/
void HW_StartInterrupts(void) {
#if DC_SUPPORTED
  ENABLE_SYNC0_INT;
  ENABLE_SYNC1_INT;
#endif

  START_ECAT_TIMER;

  ENABLE_ESC_INT();

  ENABLE_GLOBAL_INT;
}

/*******************************************************************************
  Function:
    void HW_Release(void)

  Summary:
    This function shall be implemented if hardware resources need to be release
        when the sample application stops

  Description:
  *****************************************************************************/

void HW_Release(void) {}

/*******************************************************************************
  Function:
    UINT16 HW_GetALEventRegister(void)

  Summary:
    This function gets the current content of ALEvent register.

  Description:
    Returns first two Bytes of ALEvent register (0x220)
  *****************************************************************************/

// UINT16 HW_GetALEventRegister(void)
// {
//     GetInterruptRegister();
//     return EscALEvent.Word;
// }

/*******************************************************************************
  Function:
    UINT16 HW_GetALEventRegister_Isr(void)

  Summary:
    The SPI PDI requires an extra ESC read access functions from interrupts
  service routines. The behaviour is equal to "HW_GetALEventRegister()"

  Description:
    Returns  first two Bytes of ALEvent register (0x220)
  *****************************************************************************/

// UINT16 HW_GetALEventRegister_Isr(void)
// {
//      ISR_GetInterruptRegister();
//     return EscALEvent.Word;
// }

/*******************************************************************************
  Function:
    void HW_EscRead( MEM_ADDR *pData, UINT16 Address, UINT16 Len )

  Summary:
    This function operates the SPI read access to the EtherCAT ASIC.

  Description:
    Input param:
     pData    - Pointer to a byte array which holds data to write or saves read
  data. Address  - EtherCAT ASIC address ( upper limit is 0x1FFF )    for
  access. Len      - Access size in Bytes.
  *****************************************************************************/

// void HW_EscRead( MEM_ADDR *pData, UINT16 Address, UINT16 Len )
// {
//     UINT8 *pTmpData = (UINT8 *)pData;

// 	DISABLE_AL_EVENT_INT;

//     //SPI_ReadData (Address, pTmpData, Len);

//     ENABLE_AL_EVENT_INT;
// }

/////////////////////////////////////////////////////////////////////////////////////////
/**
 \param pData        Pointer to a byte array which holds data to write or saves
read data. \param Address     EtherCAT ASIC address ( upper limit is 0x1FFF )
for access. \param Len            Access size in Bytes.

\brief  The SPI PDI requires an extra ESC read access functions from interrupts
service routines. The behaviour is equal to "HW_EscRead()"
*////////////////////////////////////////////////////////////////////////////////////////

/*******************************************************************************
  Function:
    void HW_EscReadIsr( MEM_ADDR *pData, UINT16 Address, UINT16 Len )

  Summary:
    The SPI PDI requires an extra ESC read access functions from interrupts
  service routines. The behaviour is equal to "HW_EscRead()"

  Description:
    Input param:
    pData          - Pointer to a byte array which holds data to write or saves
  read data. param Address  - EtherCAT ASIC address ( upper limit is 0x1FFF )
  for access. param Len      - Access size in Bytes.
  *****************************************************************************/

// void HW_EscReadIsr( MEM_ADDR *pData, UINT16 Address, UINT16 Len )
// {

//    UINT8 *pTmpData = (UINT8 *)pData;

//    //SPI_ReadData (Address, pTmpData, Len);

// }

/*******************************************************************************
  Function:
    void HW_EscWrite( MEM_ADDR *pData, UINT16 Address, UINT16 Len )

  Summary:
    This function operates the SPI write access to the EtherCAT ASIC.

  Description:
    Input param:
    pData          - Pointer to a byte array which holds data to write or saves
  write data. param Address  - EtherCAT ASIC address ( upper limit is 0x1FFF )
  for access. param Len      - Access size in Bytes.
  *****************************************************************************/

// void HW_EscWrite( MEM_ADDR *pData, UINT16 Address, UINT16 Len )
// {

//     UINT8 *pTmpData = (UINT8 *)pData;

//     DISABLE_AL_EVENT_INT;

//     //SPI_WriteData (Address, pTmpData, Len);

//     ENABLE_AL_EVENT_INT;
// }

/*******************************************************************************
  Function:
    void HW_EscWriteIsr( MEM_ADDR *pData, UINT16 Address, UINT16 Len )

  Summary:
    The SPI PDI requires an extra ESC write access functions from interrupts
  service routines. The behaviour is equal to "HW_EscWrite()"

  Description:
    Input param:
    pData          - Pointer to a byte array which holds data to write or saves
  write data. param Address  - EtherCAT ASIC address ( upper limit is 0x1FFF )
  for access. param Len      - Access size in Bytes.
  *****************************************************************************/

// void HW_EscWriteIsr( MEM_ADDR *pData, UINT16 Address, UINT16 Len )
// {
//     UINT8 *pTmpData = (UINT8 *)pData;

// 	//SPI_WriteData (Address, pTmpData, Len);
// }

/*******************************************************************************
  Function:
    void HW_DisableSyncManChannel(UINT8 channel)

  Summary:
    This function disables a Sync Manager channel

  Description:
    Input param: channel - Sync Manager channel
  *****************************************************************************/

void HW_DisableSyncManChannel(UINT8 channel) {
  UINT16 Offset;

  volatile UINT32 smStatus = SM_SETTING_PDI_DISABLE;
  smStatus = SWAPDWORD(smStatus);

  Offset = (ESC_SYNCMAN_CONTROL_OFFSET + (SIZEOF_SM_REGISTER * channel));

  HW_EscWriteDWord(smStatus, Offset);

  /*wait until SyncManager is disabled*/
  do {
    HW_EscReadDWord(smStatus, Offset);

    smStatus = SWAPDWORD(smStatus);

  } while (!(smStatus & SM_SETTING_PDI_DISABLE));
}

/*******************************************************************************
  Function:
    void HW_EnableSyncManChannel(UINT8 channel)

  Summary:
    This function enables a Sync Manager channel

  Description:
    Input param: channel - Sync Manager channel
  *****************************************************************************/

void HW_EnableSyncManChannel(UINT8 channel) {
  UINT16 Offset;

  volatile UINT32 smStatus = 0x00000000;

  Offset = (ESC_SYNCMAN_CONTROL_OFFSET + (SIZEOF_SM_REGISTER * channel));

  HW_EscWriteDWord(smStatus, Offset);

  /*wait until SyncManager is enabled*/
  do {
    HW_EscReadDWord(smStatus, Offset);

    smStatus = SWAPDWORD(smStatus);

  } while ((smStatus & SM_SETTING_PDI_DISABLE));
}

/*******************************************************************************
  Function:
    TSYNCMAN ESCMEM * HW_GetSyncMan(UINT8 channel)

  Summary:
    This function is called to read the SYNC Manager channel descriptions of the
             process data SYNC Managers.

  Description:
    Input param: channel - Sync Manager channel information requested
        Returns: Pointer to the SYNC Manager channel description
  *****************************************************************************/

TSYNCMAN ESCMEM *HW_GetSyncMan(UINT8 channel) {
  // get a temporary structure of the Sync Manager
  HW_EscRead((MEM_ADDR *)&TmpSyncMan,
             ESC_SYNCMAN_REG_OFFSET + (channel * SIZEOF_SM_REGISTER),
             SIZEOF_SM_REGISTER);

  return &TmpSyncMan;
}

/*******************************************************************************

 \param RunLed            desired EtherCAT Run led state
 \param ErrLed            desired EtherCAT Error led state

  \brief    This function updates the EtherCAT run and error led
  *****************************************************************************/
void HW_SetLed(UINT8 RunLed, UINT8 ErrLed) {
  /* Here RunLed is not used. Because on chip supported RUN Led is available*/
  // LED_ECATRED   = ErrLed;
}

/*******************************************************************************
  Function:
    void __ISR(_EXTERNAL_0_VECTOR, ipl7srs) ExtInterruptHandler(void)

  Summary:
    Interrupt service routine for the PDI interrupt from the EtherCAT Slave
  Controller

  *****************************************************************************/

void EcatIsr(void) {
  // DISABLE_ESC_INT();

  PDI_Isr();

  /* reset the interrupt flag */
  ACK_ESC_INT;
  // ENABLE_ESC_INT();
}

#ifdef DC_SUPPORTED

/*******************************************************************************
  Function:
    void __ISR(_EXTERNAL_1_VECTOR, ipl5) Sync0Isr(void)

  Summary:
    Interrupt service routine for the interrupts from SYNC0
  *****************************************************************************/

void Sync0Isr(void) {
  // DISABLE_ESC_INT();

  Sync0_Isr();

  /* reset the interrupt flag */
  ACK_SYNC0_INT;
  // ENABLE_ESC_INT();
}

/*******************************************************************************
  Function:
    void __ISR(_EXTERNAL_2_VECTOR, ipl4) Sync1Isr(void)


  Summary:
    Interrupt service routine for the interrupts from SYNC1
  *****************************************************************************/

void Sync1Isr(void) {
  // DISABLE_ESC_INT();
  Sync1_Isr();

  /* reset the interrupt flag */
  ACK_SYNC1_INT;

  // ENABLE_ESC_INT();
}

/*******************************************************************************
  Function:
    void __ISR(_EXTERNAL_2_VECTOR, ipl4) Sync1Isr(void)


  Summary:
    Interrupt service routine for the interrupts from SYNC1
  *****************************************************************************/
void TimerIsr(void) {
  ECAT_CheckTimer();

  /* reset the interrupt flag */
  ACK_TIMER_INT;

  // bTimer5Interrupt = 1;
  // mT5ClearIntFlag(); //clear flag
}

#endif // DC_SUPPORTED
