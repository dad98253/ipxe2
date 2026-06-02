#ifndef _SMC_ULTRA_H
#define _SMC_ULTRA_H

// FILE_LICENCE ( BSD2 );

// =========================================================================
// SMC 83C795 Ethernet System Controller Configuration Include File
//
// Reference Document Used:
//   Complete Title: SMC 83C795 Ethernet System Controller Data Sheet
//   Author: Standard Microsystems Corporation (SMC / SMSC)
//   Date: circa September 1994
//   Download URL: https://pdf1.alldatasheet.com/datasheet-pdf/view/81729/SMSC/83C795.html
// =========================================================================

// =========================================================================
// 83C795 General Constants, Shifts and Masks
// =========================================================================
#define C795_PAGE_SHIFT             8    // Core memory transfer page shift (256-byte page boundaries)
#define C795_FCS_LEN                4    // Ethernet Frame Check Sequence (CRC) length in bytes
#define C795_BYTE_MASK              0xFF // Universal 8-bit mask

#define C795_GP2_ID_MASK            0xF0 // General Purpose Register 2 ID mask
#define C795_GP2_ID_ULTRA           0x20 // ID value representing SMC Ultra adapters
#define C795_GP2_ID_ETHEREZ         0x40 // ID value representing SMC EtherEZ adapters

#define C795_IRR_MASK               0x7F // IRR register base configuration mask
#define C795_IRR_ALT_BANK           0x80 // Select Alternate Bank MSB enable bit

#define C795_CHECKSUM_MASK          0xFF // LAN Address Register configuration checksum byte mask
#define C795_CHECKSUM_VALID         0xFF // Valid configuration checksum validation target

#define C795_BIO_ALT_FINE16         0x80 // Fine16 bus-width access mode configuration enable bit

#define C795_MCR_MEMSIZE_SHIFT      4    // Shift count to extract Alternate Memory size bits
#define C795_MCR_MEMSIZE_MASK       0x03 // Sizing table array select mask

#define C795_ICR13_IRQ_BIT6         0x40 // IRR Register mapping identification bit 6
#define C795_ICR13_IRQ_BIT6_SHIFT   4    // Shift count to decode IRR Register bit 6
#define C795_ICR13_IRQ_BITS23       0x0C // IRR Register mapping identification bits 2 & 3
#define C795_ICR13_IRQ_BITS23_SHIFT 2    // Shift count to decode IRR Register bits 2 & 3

#define C795_IJR_PIO_EN             0x10 // Programmed I/O transfer enable bit
#define C795_IJR_INT_EN             0x01 // Hardware Interrupt enable bit
#define C795_IJR_PIO_INT_EN         0x11 // Combined hardware PIO and Interrupt flags

#define C795_RSAR1_AWRAP            0x01 // Enable buffer memory read auto-wrap flag
#define C795_RX_START_PAGE          6    // Start page of receive ring buffer area

#define C795_MAR_VAL_ALL            0xFF // Multicast filter configuration mask to allow all multicast packets
#define C795_ISR_CLEAR_ALL          0xFF // Interrupt Status mask to acknowledge/clear all events

#define C795_LAAR_M16EN             0x80 // Enable 16-bit master/bus size operations on LAAR
#define C795_ALT_IRQ_MASK           0x4C // Alternate IRQ Register configuration mask
#define C795_ERWCNT_DISABLE         0xFF // High value to bypass Early Receive Warning interrupts

// =========================================================================
// 83C795 Register Offsets
// =========================================================================

// ASIC Control Registers (Offsets from the ASIC base address)
#define C795_ASIC_MSR               0x00 // Memory Select Register
#define C795_ASIC_ICR               0x01 // Interface Control Register
#define C795_ASIC_IOPD              0x02 // I/O Pipe Data Register (Alias: IAR - I/O Address Register)
#define C795_ASIC_BIO               0x03 // BIOS Select Register
#define C795_ASIC_IRR               0x04 // Interrupt Request Register
#define C795_ASIC_LAAR              0x05 // LA Address Register
#define C795_ASIC_IJR               0x06 // Initialize Jumper Register (Alias: Hardware Control Register)
#define C795_ASIC_IOPA              0x07 // I/O Pipe Address Register (Alias: GP2 - Gen. Purpose Register 2)
#define C795_ASIC_LAR0              0x08 // LAN Address Register 0

// Alternate Bank Register Configuration Offsets
#define C795_ASIC_ALT_ADDR_REG      0x0B // Alternate Address/Memory Sizing Register
#define C795_ASIC_BIO_ALT           0x0C // Alternate BIOS/Bus Width Register
#define C795_ASIC_ALT_IRQ_REG       0x0D // Alternate Interrupt Configuration Register

#define C795_NIC_OFFSET             16   // Offset from ASIC base to the 8390-compatible NIC core registers

// NIC Core Registers (Offsets relative to the NIC base address)
#define C795_NIC_CR                 0x00 // Command Register
#define C795_NIC_PSTART             0x01 // Page Start Register (Page 0, Write)
#define C795_NIC_PAR0               0x01 // Physical Address Register 0 (Page 1, Read/Write)
#define C795_NIC_PSTOP              0x02 // Page Stop Register (Page 0, Write)
#define C795_NIC_BNDRY              0x03 // Boundary Pointer Register (Page 0, Read/Write)
#define C795_NIC_TPSR               0x04 // Transmit Page Start Register (Page 0, Write)
#define C795_NIC_TBCR0              0x05 // Transmit Byte Count Register 0 (Page 0, Write)
#define C795_NIC_TBCR1              0x06 // Transmit Byte Count Register 1 (Page 0, Write)
#define C795_NIC_ISR                0x07 // Interrupt Status Register (Page 0, Read/Write)
#define C795_NIC_CURR               0x07 // Current Page Register (Page 1, Read/Write)
#define C795_NIC_RSAR0              0x08 // Remote Start Address Register 0 (Page 0, Write)
#define C795_NIC_MAR0               0x08 // Multicast Address Register 0 (Page 1, Read/Write)
#define C795_NIC_RSAR1              0x09 // Remote Start Address Register 1 (Page 0, Write)
#define C795_NIC_RBCR0              0x0a // Remote Byte Count Register 0 (Page 0, Write)
#define C795_NIC_RBCR1              0x0b // Remote Byte Count Register 1 (Page 0, Write)
#define C795_NIC_RSR                0x0c // Receive Status Register (Page 0, Read Only)
#define C795_NIC_RCR                0x0c // Receive Configuration Register (Page 0, Write Only)
#define C795_NIC_TSR                0x0d // Transmit Status Register (Page 0, Read Only)
#define C795_NIC_TCR                0x0d // Transmit Configuration Register (Page 0, Write Only)
#define C795_NIC_DCR                0x0e // Data Configuration Register (Page 0, Read/Write)
#define C795_NIC_IMR                0x0f // Interrupt Mask Register (Page 0, Read/Write)
#define C795_NIC_ERWCNT             0x08 // Early Receive Warning Count Register (Page 0, Write Only)

// Command Register (CR) Bit Fields
#define C795_CR_STP                 0x01 // Stop
#define C795_CR_STA                 0x02 // Start
#define C795_CR_TXP                 0x04 // Transmit Packet
#define C795_CR_RD0                 0x08 // Remote DMA Command bit 0
#define C795_CR_RD1                 0x10 // Remote DMA Command bit 1
#define C795_CR_RD2                 0x20 // Remote DMA Command bit 2 (Abort Remote DMA)
#define C795_CR_PAGE0               0x00 // Select Core Register Page 0
#define C795_CR_PAGE1               0x40 // Select Core Register Page 1
#define C795_CR_PAGE2               0x80 // Select Core Register Page 2

// Data Configuration Register (DCR) Bit Fields
#define C795_DCR_WTS                0x01 // Word Transfer Select
#define C795_DCR_BOS                0x02 // Byte Order Select
#define C795_DCR_LAS                0x04 // Long Address Select
#define C795_DCR_LS                 0x08 // Loopback Select
#define C795_DCR_ARM                0x10 // Auto-initialize Remote DMA
#define C795_DCR_FT0                0x20 // FIFO Threshold Select bit 0
#define C795_DCR_FT1                0x40 // FIFO Threshold Select bit 1

// Receive Configuration Register (RCR) Bit Fields
#define C795_RCR_SEP                0x01 // Save Erred Packets
#define C795_RCR_AR                 0x02 // Accept Runt Packets
#define C795_RCR_AB                 0x04 // Accept Broadcast Frame
#define C795_RCR_AM                 0x08 // Accept Multicast Frame
#define C795_RCR_PRO                0x10 // Promiscuous Physical
#define C795_RCR_MON                0x20 // Monitor Mode

// Transmit Configuration Register (TCR) Bit Fields
#define C795_TCR_LB0                0x02 // Loopback Control bit 0
#define C795_TCR_LB1                0x04 // Loopback Control bit 1

// Receive Status Register (RSR) Bit Fields
#define C795_RSR_PRX                0x01 // Packet Received with No Errors

// Driver Private Declarations
#define FLAG_PIO                    0x01
#define FLAG_16BIT                  0x02

struct c795_ringbuffer {
	unsigned char status;
	unsigned char next;
	unsigned short len;
};

#endif // _SMC_ULTRA_H