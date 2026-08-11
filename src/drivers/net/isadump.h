#ifdef MAIN
#include <stdio.h>
#include <stdlib.h>
#include <sys/io.h>
#endif	// MAIN

/* Modify this to match your card's base configuration */
#define BASE_IO 0x240 

/* Register offset definitions */
#define SMC_HWR 0x04
#define NIC_CR  0x10

unsigned int baseio = 0;

void print_binary(unsigned char value) {
    int b;
    for (b = 7; b >= 0; b--) {
        printf("%d", (value >> b) & 1);
    }
}

void dump_smc_page(int swh) {
    unsigned char original_hwr = inb_p(( baseio + SMC_HWR ));
    int i;
    
    /* Switch SMC LAN/ASIC page using HWR Bit 7 (0x80) */
    if (swh == 1) {
        outb_p(original_hwr | 0x80, ( baseio + SMC_HWR ));
    } else {
        outb_p(original_hwr & ~0x80, ( baseio + SMC_HWR ));
    }

    printf("\n--- SMC 83C795 Registers (SWH = %d) ---\n", swh);
    printf("Reg  | Hex  | Binary\n");
    printf("---------------------\n");
    for (i = 0; i < 16; i++) {
        unsigned char val = inb_p(baseio + i);
        printf("0x%02x | 0x%02x | ", i, val);
        print_binary(val);
        printf("\n");
    }

#ifndef MAIN
	 mdelay ( 5000 );
#endif	// MAIN	 

    /* Restore original HWR state */
    outb_p(original_hwr, ( baseio + SMC_HWR ));
}

void dump_nic_page(int page) {
    unsigned char original_cr = inb_p(( baseio + NIC_CR ));
    unsigned char clean_cr = original_cr & 0x3F; 
    unsigned char target_cr;
    int i;
    
    /* Set NS8390 page bits (Bit 7 and 6) */
    /* Page 0: 00xxxxxx, Page 1: 01xxxxxx, Page 2: 10xxxxxx */
    target_cr = clean_cr | (page << 6);
    outb_p(target_cr, ( baseio + NIC_CR ));

    printf("\n--- NS8390 NIC Registers (Page %d) ---\n", page);
    printf("Reg  | Hex  | Binary\n");
    printf("---------------------\n");
    for (i = 0; i < 16; i++) {
        unsigned char val = inb_p(( baseio + NIC_CR ) + i);
        printf("0x%02x | 0x%02x | ", i, val);
        print_binary(val);
        printf("\n");
    }

#ifndef MAIN
	 mdelay ( 5000 );
#endif	// MAIN

    /* Restore original CR state */
    outb_p(original_cr, ( baseio + NIC_CR ));
}

#ifdef MAIN
int main() {
	baseio = BASE_IO;
    /* iopl(3) grants access to ALL I/O ports (including port 0x80 used by _p macros) */
    if (iopl(3) != 0) {
        perror("Error: iopl(3) failed. You must run this utility as ROOT");
        return 1;
    }
#else	// MAIN
int isadump ( unsigned short baseioin ) {
	baseio = baseioin;
#endif	// MAIN

	if ( baseio == 0 ) return 1;
	
    printf("===========================================\n");
    printf(" SMC Ultra/EtherEZ Comprehensive Paged Dump\n");
    printf(" Base I/O Address: 0x%04x\n", baseio);
    printf("===========================================\n");

    /* 1. Dump SMC ASIC Pages */
    dump_smc_page(0);
    dump_smc_page(1);

    /* 2. Dump NS8390 Core Pages */
    dump_nic_page(0);
    dump_nic_page(1);
    dump_nic_page(2);

#ifdef MAIN
    /* Drop full I/O permission level back to 0 before exit */
    iopl(0);
#endif	// MAIN    
    return 0;
}

