/*
 * FreeModbus Libary: BARE Port
 * Copyright (C) 2006 Christian Walter <wolti@sil.at>
 *
 * This library is free software; you can redistribute it and/or
 * modify it under the terms of the GNU Lesser General Public
 * License as published by the Free Software Foundation; either
 * version 2.1 of the License, or (at your option) any later version.
 *
 * This library is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
 * Lesser General Public License for more details.
 *
 * You should have received a copy of the GNU Lesser General Public
 * License along with this library; if not, write to the Free Software
 * Foundation, Inc., 51 Franklin St, Fifth Floor, Boston, MA  02110-1301  USA
 *
 * File: $Id$
 */

#ifndef _PORT_H
#define _PORT_H

#include <assert.h>
#include <stdint.h>
#include <stdbool.h>
#include "FreeRTOS.h"
#include "task.h"


#define	INLINE                      inline
#define PR_BEGIN_EXTERN_C           extern "C" {
#define	PR_END_EXTERN_C             }

#define ENTER_CRITICAL_SECTION( )   taskENTER_CRITICAL()
#define EXIT_CRITICAL_SECTION( )    taskEXIT_CRITICAL()

/* 使用Modbus_前缀避免冲突 */
typedef uint8_t     Modbus_BOOL;
typedef uint8_t     Modbus_UCHAR;
typedef int8_t      Modbus_CHAR;
typedef uint16_t    Modbus_USHORT;
typedef int16_t     Modbus_SHORT;
typedef uint32_t    Modbus_ULONG;
typedef int32_t     Modbus_LONG;
typedef uint8_t     Modbus_UBYTE;

/* 向后兼容的宏 */
#define BOOL        Modbus_BOOL
#define UCHAR       Modbus_UCHAR
#define CHAR        Modbus_CHAR
#define USHORT      Modbus_USHORT
#define SHORT       Modbus_SHORT
#define ULONG       Modbus_ULONG
#define LONG        Modbus_LONG
#define UBYTE       Modbus_UBYTE

#ifndef TRUE
#define TRUE        1
#endif

#ifndef FALSE
#define FALSE       0
#endif
// typedef uint8_t BOOL;

// typedef unsigned char UCHAR;
// typedef char CHAR;

// typedef uint16_t USHORT;
// typedef int16_t SHORT;

// typedef uint32_t ULONG;
// typedef int32_t LONG;

// #ifndef TRUE
// #define TRUE            1
// #endif

// #ifndef FALSE
// #define FALSE           0
// #endif

// /* 防止与 EtherCAT 类型定义冲突 */
// #ifndef BOOL
// typedef uint8_t BOOL;
// #endif

// #ifndef TRUE
// #define TRUE                    1
// #endif

// #ifndef FALSE
// #define FALSE                   0
// #endif

// #ifndef UCHAR
// typedef unsigned char UCHAR;
// #endif

// #ifndef CHAR
// typedef char CHAR;
// #endif

// #ifndef USHORT
// typedef uint16_t USHORT;
// #endif

// #ifndef SHORT
// typedef int16_t SHORT;
// #endif

// #ifndef ULONG
// typedef uint32_t ULONG;
// #endif

// #ifndef LONG
// typedef int32_t LONG;
// #endif

#endif
