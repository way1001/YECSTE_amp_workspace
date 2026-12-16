/*
 * eeprom.h
 *
 *  Created on: 2025年11月01日
 *      Author: fj-way
 */

#ifndef SRC_EEPROM_H_
#define SRC_EEPROM_H_

#define PAGE_SIZE   32

typedef u16 AddressType;

int Eeprom_Init(void);

int IicEepromExample();

int EepromWriteData(u8 *buffer, u16 byte_count);
/* Journal only: a verified cache already identified a changed page. */
int EepromWriteChanged(u8 *buffer, u16 byte_count);

int EepromReadData(u16 Address, u8 *BufferPtr, u16 ByteCount);


#endif /* SRC_EEPROM_H_ */
