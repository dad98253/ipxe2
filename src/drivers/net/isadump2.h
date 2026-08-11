#ifdef MAIN
#include <stdio.h>
#include <stdlib.h>
#include <sys/io.h>
#endif	// MAIN

#ifdef JKDEBUG
#define JKPRINT printk
//#define JKMODE	KERN_DEBUG
#define JKMODE	""
#else	// JKDEBUG
#define JKPRINT printf
#define JKMODE	""
#endif	// JKDEBUG

/* Modify this to match your card's base configuration */
#define BASE_IO 0x240 

/* Register offset definitions */
#define SMC_HWR 0x04
#define NIC_CR  0x10

unsigned int baseio = 0;

void dump_smc_page(int swh) {
    unsigned char original_hwr = inb_p(( baseio + SMC_HWR ));
    int i;
    unsigned char val;
    
    /* Switch SMC LAN/ASIC page using HWR Bit 7 (0x80) */
    if (swh == 1) {
        outb_p(original_hwr | 0x80, ( baseio + SMC_HWR ));
    } else {
        outb_p(original_hwr & ~0x80, ( baseio + SMC_HWR ));
    }

    JKPRINT ( JKMODE "--- SMC 83C795 Registers (SWH = %d) ---\n", swh);
    for (i = 0; i < 15; i++) {
        val = inb_p(baseio + i);
        JKPRINT ( JKMODE "0x%02x ", val);
    }
    val = inb_p(baseio + 15);
    JKPRINT ( JKMODE "0x%02x\n", val);

    /* Restore original HWR state */
    outb_p(original_hwr, ( baseio + SMC_HWR ));
}

void dump_nic_page(int page) {
    unsigned char original_cr = inb_p(( baseio + NIC_CR ));
    unsigned char clean_cr = original_cr & 0x3F; 
    unsigned char target_cr;
    int i;
    unsigned char val;
    
    /* Set NS8390 page bits (Bit 7 and 6) */
    /* Page 0: 00xxxxxx, Page 1: 01xxxxxx, Page 2: 10xxxxxx */
    target_cr = clean_cr | (page << 6);
    outb_p(target_cr, ( baseio + NIC_CR ));

    JKPRINT ( JKMODE "--- NS8390 NIC Registers (Page %d) ---\n", page);
    for (i = 0; i < 15; i++) {
        val = inb_p(( baseio + NIC_CR ) + i);
        JKPRINT ( JKMODE "0x%02x ", val);
    }
    val = inb_p(( baseio + NIC_CR ) + 15);
    JKPRINT ( JKMODE "0x%02x\n", val);

    /* Restore original CR state */
    outb_p(original_cr, ( baseio + NIC_CR ));
}

#ifdef MAIN
int main() {
    char label[] = " ";
    baseio = BASE_IO;
    /* iopl(3) grants access to ALL I/O ports (including port 0x80 used by _p macros) */
    if (iopl(3) != 0) {
        perror("Error: iopl(3) failed. You must run this utility as ROOT");
        return 1;
    }
#else	// MAIN
int isadump ( unsigned short baseioin , char *label ) {
    baseio = baseioin;
#endif	// MAIN
    int i;

    if ( baseio < 0x10 ) return 1;
    baseio-=0x10;
    if ( baseio !=  BASE_IO ) return 0; // we only dump the card that we are debugging
    	
    JKPRINT ( JKMODE " SMC Ultra/EtherEZ Comprehensive Paged Dump %s\n", label);
    JKPRINT ( JKMODE " Base I/O Address: 0x%04x\n", baseio);
    for (i = 0; i < 15; i++) {
        JKPRINT ( JKMODE "0x%02x ", i);
    }
    JKPRINT ( JKMODE "0x%02x\n", 15);

    /* 1. Dump SMC ASIC Pages */
    dump_smc_page(0);
    dump_smc_page(1);

#ifndef MAIN
#ifndef JKDEBUG
	 mdelay ( 5000 );
#endif	// JKDEBUG
#endif	// MAIN

    /* 2. Dump NS8390 Core Pages */
    dump_nic_page(0);
    dump_nic_page(1);
    dump_nic_page(2);

#ifndef MAIN
#ifndef JKDEBUG
	 mdelay ( 5000 );
#endif	// JKDEBUG
#endif	// MAIN

#ifdef MAIN
    /* Drop full I/O permission level back to 0 before exit */
    iopl(0);
#endif	// MAIN    
    return 0;
}

