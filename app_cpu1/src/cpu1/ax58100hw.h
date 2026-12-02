/*******************************************************************************
 LAN9252 - Hardware Abtraction Layer header file.

  Company:
    Microchip Technology Inc.

  File Name:
    9252_HW.h

  Description:
    This file contains the defines, function protypes for LAN9252 Hardware
Abtraction Layer

  Change History:
    Version		Changes
        0.1			Initial version.
        0.2			-
        0.3			-
        0.4			-
        1.0			-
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

#ifndef _58100_HW_H_
#define _58100_HW_H_

///////////////////////////////////////////////////////////////////////////////
// Includes
#include "esc.h"
#include "line.h"
#include "timer.h"

#define REG(x) (*((volatile unsigned long *)(x)))
#define REG_U16(x) (*((volatile unsigned short int *)(x)))

typedef union {
  unsigned short int Val;
  unsigned char v[2];
  struct {
    unsigned char LB;
    unsigned char HB;
  } byte;
  struct {
    unsigned char b0 : 1;
    unsigned char b1 : 1;
    unsigned char b2 : 1;
    unsigned char b3 : 1;
    unsigned char b4 : 1;
    unsigned char b5 : 1;
    unsigned char b6 : 1;
    unsigned char b7 : 1;
    unsigned char b8 : 1;
    unsigned char b9 : 1;
    unsigned char b10 : 1;
    unsigned char b11 : 1;
    unsigned char b12 : 1;
    unsigned char b13 : 1;
    unsigned char b14 : 1;
    unsigned char b15 : 1;
  } bits;
} UINT16_VAL, UINT16_BITS;

typedef union {
  unsigned long Val;
  unsigned short int w[2];
  unsigned char v[4];
  struct {
    unsigned short int LW;
    unsigned short int HW;
  } word;
  struct {
    unsigned char LB;
    unsigned char HB;
    unsigned char UB;
    unsigned char MB;
  } byte;
  struct {
    unsigned short int low;
    unsigned short int high;
  } wordUnion;
  struct {
    unsigned char b0 : 1;
    unsigned char b1 : 1;
    unsigned char b2 : 1;
    unsigned char b3 : 1;
    unsigned char b4 : 1;
    unsigned char b5 : 1;
    unsigned char b6 : 1;
    unsigned char b7 : 1;
    unsigned char b8 : 1;
    unsigned char b9 : 1;
    unsigned char b10 : 1;
    unsigned char b11 : 1;
    unsigned char b12 : 1;
    unsigned char b13 : 1;
    unsigned char b14 : 1;
    unsigned char b15 : 1;
    unsigned char b16 : 1;
    unsigned char b17 : 1;
    unsigned char b18 : 1;
    unsigned char b19 : 1;
    unsigned char b20 : 1;
    unsigned char b21 : 1;
    unsigned char b22 : 1;
    unsigned char b23 : 1;
    unsigned char b24 : 1;
    unsigned char b25 : 1;
    unsigned char b26 : 1;
    unsigned char b27 : 1;
    unsigned char b28 : 1;
    unsigned char b29 : 1;
    unsigned char b30 : 1;
    unsigned char b31 : 1;
  } bits;
} UINT32_VAL;
///////////////////////////////////////////////////////////////////////////////
// Defines, types

#define ESC_RD 0x02 /**< \brief Indicates a read access to ESC or EEPROM*/
#define ESC_WR 0x04 /**< \brief Indicates a write access to ESC or EEPROM.*/

#define ESC_MEM_ADDR UINT8 /**< \brief ESC address type (8Bit)*/
// #define ESC_MEM_ADDR    UINT16 /**< \brief ESC address type (16Bit)*/
// #define ESC_MEM_SHIFT   0 /**< \brief shift to convert Byte address to ESC
// address type*/

///////////////////////////////////////////////////////////////////////////////
// 58100 HW DEFINES
//  #define AXI_EPC_PDI_BASEADDR XPAR_AXI_EPC_0_BASEADDR
#define AX58100_EPC_BASEADDR XPAR_AXI_EPC_0_BASEADDR
#define ESC_MEM_SHIFT 1
#define pEsc ((volatile UINT16 *)AX58100_EPC_BASEADDR)

///////////////////////////////////////////////////////////////////////////////

///////////////////////////////////////////////////////////////////////////////
// Hardware timer settings

#define ECAT_TIMER_INC_P_MS 1667 /**< \brief 312 ticks per ms*/

///////////////////////////////////////////////////////////////////////////////
// Interrupt and Timer Defines

#ifndef DISABLE_ESC_INT
#define DISABLE_ESC_INT()                                                      \
  ESC_DisableInterrupt() /**< \brief Disable interrupt source INT1*/
#endif
#ifndef ENABLE_ESC_INT
#define ENABLE_ESC_INT()                                                       \
  ESC_EnableInterrupt() /**< \brief Enable interrupt source INT1*/
#endif

// TODO
#ifndef HW_GetTimer
#define HW_GetTimer()                                                          \
  TIMER_GetCounter() /**< \brief Access to the hardware timer*/
#endif

#ifndef HW_ClearTimer
#define HW_ClearTimer()                                                        \
  TIMER_ClearCounter() /**< \brief Clear the hardware timer*/
#endif

///////////////////////////////////////////////////////////////////////////////
// Interrupt and Timer defines
// #define     HW_GetALEventRegister()             (*(volatile UINT16 ESCMEM
// *)(AX58100_EPC_BASEADDR+(ESC_AL_EVENT_OFFSET))) /**< \brief Returns the first
// 16Bit of the AL Event register (0x220)*/ #define HW_GetALEventRegister_Isr
// HW_GetALEventRegister /**< \brief Returns the first 16Bit of the AL Event
// register (0x220).<br>Called from ISRs.*/

// //#define     HW_EscRead(pData,Address,Len)		ESCMEMCPY((MEM_ADDR
// *)(pData), (ESC_MEM_ADDR ESCMEM *)(ET1100_PDI_BASEADDR+((Address))), (Len))
// /**< \brief Generic ESC (register and DPRAM) read access.*/ #define
// HW_EscRead(pData,Address,Len)		memcpy((MEM_ADDR *)(pData),
// (ESC_MEM_ADDR ESCMEM *)(AX58100_EPC_BASEADDR+((Address))), (Len/2)) /**<
// \brief Generic ESC (register and DPRAM) read access.*/

// #define     HW_EscReadIsr                       HW_EscRead /**< \brief
// Generic ESC (register and DPRAM) read access.<br>Called for ISRs.*/
// //#define     HW_EscReadDWord(DWordValue, Address)	((DWordValue) =
// (UINT32)(*(volatile UINT32 *)(ET1100_PDI_BASEADDR+(Address)))) /**< \brief
// 32Bit specific ESC (register and DPRAM) read access.*/
// #define     HW_EscReadDWord(DWordValue, Address)	\
// 	((UINT32_VAL*)(&DWordValue))->word.LW = REG_U16(AX58100_EPC_BASEADDR +
// Address);\
// 	((UINT32_VAL*)(&DWordValue))->word.HW = REG_U16(AX58100_EPC_BASEADDR +
// Address + 2)
// //#define     HW_EscReadDWordIsr(DWordValue, Address) ((DWordValue) =
// (UINT32)(*(volatile UINT32 *)(ET1100_PDI_BASEADDR+(Address))))  /**< \brief
// 32Bit specific ESC (register and DPRAM) read access.<br>Called from ISRs.*/
// #define     HW_EscReadDWordIsr(DWordValue, Address)
// HW_EscReadDWord(DWordValue, Address) #if !ESC_32BIT_ACCESS #define
// HW_EscReadWord(WordValue, Address)  ((WordValue) = (*(volatile UINT16
// *)(AX58100_EPC_BASEADDR+(Address)))) /**< \brief 16Bit specific ESC (register
// and DPRAM) read access.*/ #define     HW_EscReadWordIsr(WordValue, Address)
// HW_EscReadWord(WordValue, Address) /**< \brief 16Bit specific ESC (register
// and DPRAM) read access.<br>Called from ISRs.*/ #if !ESC_16BIT_ACCESS #define
// HW_EscReadByte(ByteValue, Address)  ((ByteValue) = (*(volatile UINT8
// *)(AX58100_EPC_BASEADDR+Address))) /**< \brief 8Bit specific ESC (register
// and DPRAM) read access.*/ #define     HW_EscReadByteIsr(ByteValue, Address)
// HW_EscReadByte(ByteValue, Address) /**< \brief 8Bit specific ESC (register
// and DPRAM) read access.<br>Called from ISRs.*/ #endif #endif
// //#define     HW_EscReadMbxMem(pData,Address,Len) ESCMBXMEMCPY((MEM_ADDR
// *)(pData), (ESC_MEM_ADDR ESCMEM *)(ET1100_PDI_BASEADDR+((Address))), (Len))
// /**< \brief Macro to copy data from the application mailbox memory(not the
// ESC memory, this access is handled by HW_EscRead).*/ #define
// HW_EscReadMbxMem(pData,Address,Len) memcpy((MEM_ADDR *)(pData), (ESC_MEM_ADDR
// ESCMEM *)(AX58100_EPC_BASEADDR+((Address))), (Len/2)) /**< \brief Macro to
// copy data from the application mailbox memory(not the ESC memory, this access
// is handled by HW_EscRead).*/

// //#define     HW_EscWrite(pData,Address,Len)      ESCMEMCPY((ESC_MEM_ADDR
// ESCMEM *)(ET1100_PDI_BASEADDR+(Address)), (MEM_ADDR *)(pData), (Len)) /**<
// \brief Generic ESC (register and DPRAM) write access.*/ #define
// HW_EscWrite(pData,Address,Len)      memcpy((ESC_MEM_ADDR ESCMEM
// *)(AX58100_EPC_BASEADDR+(Address)), (MEM_ADDR *)(pData), (Len/2)) /**< \brief
// Generic ESC (register and DPRAM) write access.*/

// #define     HW_EscWriteIsr                      HW_EscWrite /**< \brief
// Generic ESC (register and DPRAM) write access.<br>Called for ISRs.*/
// //#define     HW_EscWriteDWord(DWordValue, Address)   ((*(volatile UINT32
// *)(ET1100_PDI_BASEADDR+(Address))) = (DWordValue)) /**< \brief 32Bit specific
// ESC (register and DPRAM) write access.*/
// #define     HW_EscWriteDWord(DWordValue, Address)	\
// 		REG_U16(AX58100_EPC_BASEADDR + Address) =
// (((UINT32_VAL*)(&DWordValue))->word.LW);\ 		REG_U16(AX58100_EPC_BASEADDR +
// Address + 2) = (((UINT32_VAL*)(&DWordValue))->word.HW) #define
// HW_EscWriteDWordIsr(DWordValue, Address) HW_EscWriteDWord(DWordValue,
// Address) /**< \brief 32Bit specific ESC (register and DPRAM) write
// access.<br>Called from ISRs.*/ #if !ESC_32BIT_ACCESS #define
// HW_EscWriteWord(WordValue, Address) ((*(volatile UINT16
// *)(AX58100_EPC_BASEADDR+(Address))) = (WordValue)) /**< \brief 16Bit specific
// ESC (register and DPRAM) write access.*/ #define
// HW_EscWriteWordIsr(WordValue, Address) HW_EscWriteWord(WordValue, Address)
// /**< \brief 16Bit specific ESC (register and DPRAM) write access.<br>Called
// from ISRs.*/ #if !ESC_16BIT_ACCESS #define     HW_EscWriteByte(ByteValue,
// Address) ((*(volatile UINT8 *)(AX58100_EPC_BASEADDR+Address)) = (ByteValue))
// /**< \brief 8Bit specific ESC (register and DPRAM) write access.*/ #define
// HW_EscWriteByteIsr(ByteValue, Address) HW_EscWriteByte(ByteValue, Address)
// /**< \brief 8Bit specific ESC (register and DPRAM) write access.<br>Called
// from ISRs.*/ #endif #endif
// //#define     HW_EscWriteMbxMem(pData,Address,Len)
// ESCMBXMEMCPY(((ESC_MEM_ADDR ESCMEM
// *)(ET1100_PDI_BASEADDR+((Address)))),(MEM_ADDR *)(pData), (Len)) /**< \brief
// Macro to copy data from the application mailbox memory (not the ESC memory,
// this access is handled by HW_EscWrite).*/ #define
// HW_EscWriteMbxMem(pData,Address,Len)    memcpy(((ESC_MEM_ADDR ESCMEM
// *)(AX58100_EPC_BASEADDR+((Address)))),(MEM_ADDR *)(pData), (Len)) /**< \brief
// Macro to copy data from the application mailbox memory (not the ESC memory,
// this access is handled by HW_EscWrite).*/

/* 32-bit 读写宏函数 —— 直接展开，无符号、零开销 */
#define _EPC_Read32(addr)                                                      \
  ((uint32_t)(pEsc[(addr) >> 1]) | ((uint32_t)(pEsc[((addr) + 2) >> 1]) << 16))

#define _EPC_Write32(addr, v)                                                  \
  do {                                                                         \
    pEsc[(addr) >> 1] = (uint16_t)(v);                                         \
    pEsc[((addr) + 2) >> 1] = (uint16_t)((v) >> 16);                           \
  } while (0)

/* 3. 事件寄存器（0x220） ---------------------------------------------*/
#define HW_GetALEventRegister() (pEsc[0x220 >> 1])
#define HW_GetALEventRegister_Isr HW_GetALEventRegister

/* 4. 8-bit 访问（AXI-EPC 硬件 BE 已处理） -----------------------------*/
#define HW_EscReadByte(ByteValue, Address)                                     \
  do {                                                                         \
    (ByteValue) = *(volatile uint8_t *)((uint32_t)pEsc + (Address));           \
  } while (0)

#define HW_EscWriteByte(ByteValue, Address)                                    \
  do {                                                                         \
    *(volatile uint8_t *)((uint32_t)pEsc + (Address)) = (ByteValue);           \
  } while (0)

/* 5. 16-bit 原生访问 --------------------------------------------------*/
#define HW_EscReadWord(WordValue, Address)                                     \
  do {                                                                         \
    (WordValue) = pEsc[(Address) >> 1];                                        \
  } while (0)

#define HW_EscWriteWord(WordValue, Address)                                    \
  do {                                                                         \
    pEsc[(Address) >> 1] = (WordValue);                                        \
  } while (0)

/* 6. 32-bit 访问（两次 16-bit） ---------------------------------------*/
// #define HW_EscReadDWord(DWordValue, Address) \
//     do{ (DWordValue) = _EPC_Read32(Address); }while(0)

// #define HW_EscWriteDWord(DWordValue, Address) \
//     do{ _EPC_Write32(Address, DWordValue); }while(0)
#define HW_EscReadDWord(DWordValue, Address)                                   \
  ((DWordValue) = _EPC_Read32(Address))

#define HW_EscWriteDWord(DWordValue, Address) _EPC_Write32(Address, DWordValue)

// #define     HW_EscReadDWord(DWordValue, Address)	\
// 	((UINT32_VAL*)(&DWordValue))->word.LW = REG_U16(AX58100_EPC_BASEADDR + Address);\
// 	((UINT32_VAL*)(&DWordValue))->word.HW = REG_U16(AX58100_EPC_BASEADDR + Address + 2)
// #define     HW_EscWriteDWord(DWordValue, Address)	\
// 		REG_U16(AX58100_EPC_BASEADDR + Address) = (((UINT32_VAL*)(&DWordValue))->word.LW);\
// 		REG_U16(AX58100_EPC_BASEADDR + Address + 2) = (((UINT32_VAL*)(&DWordValue))->word.HW)
/* 7. 块读写（邮箱/过程数据） -----------------------------------------*/
#define HW_EscRead(pData, Address, Len)                                        \
  ESCMEMCPY((MEM_ADDR *)(pData), &pEsc[(Address) >> ESC_MEM_SHIFT], (Len))

#define HW_EscWrite(pData, Address, Len)                                       \
  ESCMEMCPY(&pEsc[(Address) >> ESC_MEM_SHIFT], (MEM_ADDR *)(pData), (Len))

/* 8. ISR 别名（保持 SSC 原样） ----------------------------------------*/
#define HW_EscReadIsr HW_EscRead
#define HW_EscReadDWordIsr HW_EscReadDWord
#define HW_EscReadWordIsr HW_EscReadWord
#define HW_EscReadByteIsr HW_EscReadByte
#define HW_EscWriteIsr HW_EscWrite
#define HW_EscWriteDWordIsr HW_EscWriteDWord
#define HW_EscWriteWordIsr HW_EscWriteWord
#define HW_EscWriteByteIsr HW_EscWriteByte

/* 邮箱内存读/写 —— 块拷贝，16-bit 总线对齐 */
#define HW_EscReadMbxMem(pData, Address, Len)                                  \
  ESCMEMCPY((MEM_ADDR *)(pData), &pEsc[(Address) >> ESC_MEM_SHIFT], (Len))

#define HW_EscWriteMbxMem(pData, Address, Len)                                 \
  ESCMEMCPY(&pEsc[(Address) >> ESC_MEM_SHIFT], (MEM_ADDR *)(pData), (Len))
/////////////////////////////////////////////////////////////////////////////
#endif // end of _9252_PIC32HW_H_

#if _58100_HW_
#define PROTO
#else
#define PROTO extern
#endif

// PROTO ESC_MEM_ADDR ESCMEM *            pEsc;            /**< \brief Pointer
// to the ESC.<br>Shall be initialized in HW_Init().*/

///////////////////////////////////////////////////////////////////////////////
// Global variables extern

///////////////////////////////////////////////////////////////////////////////
// Global functions prototype

PROTO UINT8 HW_Init(void);
PROTO void HW_Release(void);

// PROTO UINT16 HW_GetALEventRegister(void);
// PROTO UINT16 HW_GetALEventRegister_Isr(void);

PROTO void HW_ResetALEventMask(UINT16 intMask);
PROTO void HW_SetALEventMask(UINT16 intMask);

// PROTO void HW_EscRead( MEM_ADDR * pData, UINT16 Address, UINT16 Len );
// PROTO void HW_EscReadIsr( MEM_ADDR *pData, UINT16 Address, UINT16 Len );

// PROTO void HW_EscWrite( MEM_ADDR *pData, UINT16 Address, UINT16 Len );
// PROTO void HW_EscWriteIsr( MEM_ADDR *pData, UINT16 Address, UINT16 Len );

PROTO void HW_DisableSyncManChannel(UINT8 channel);
PROTO void HW_EnableSyncManChannel(UINT8 channel);
PROTO TSYNCMAN ESCMEM *HW_GetSyncMan(UINT8 channel);
PROTO void HW_SetLed(UINT8 RunLed, UINT8 ErrLed);

void EcatIsr(void);
void Sync0Isr(void);
void Sync1Isr(void);
void TimerIsr(void);

extern void HW_StartInterrupts(void);
// void mem_copy_u16(volatile unsigned short *dst, volatile unsigned short *src,
// unsigned long size_of_u16);
#undef PROTO
