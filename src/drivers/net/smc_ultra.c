#include "etherboot.h"
#include "nic.h"
#include <ipxe/ethernet.h>
#include <ipxe/isa.h>
#include <ipxe/io.h>
#include <errno.h>
#include "smc_ultra.h"

// FILE_LICENCE ( BSD2 );

static unsigned char eth_flags;
static unsigned short eth_nic_base;
static unsigned short eth_asic_base;
static unsigned char eth_memsize;
static unsigned char eth_rx_start;
static unsigned char eth_tx_start;

static struct nic_operations ultra_operations;
static void ultra_reset ( struct nic *nic, struct isa_device *isa );
static void enable_multicast ( unsigned short eth_nic_base );

// Default ISA Probing List for SMC Ultra and clones
static isa_probe_addr_t ultra_probe_addrs[] = {
	0x300, 0x280, 0x240, 0x340, 0x380, 0x220, 0x200
};

// =========================================================================
// Programmed I/O (PIO) Data Transport Functions
// =========================================================================

// Read data block via Programmed I/O (PIO) from the on-board buffer memory.
static void eth_pio_read ( unsigned int src, unsigned char *dst, unsigned int cnt ) {
	// Write LSB of target address
	outb ( src & C795_BYTE_MASK, eth_asic_base + C795_ASIC_IOPA );
	// Reg: IOPA, Name: I/O Pipe Address Register, Fields: IOPA_LSB.
	// Purpose: Write the lower 8 bits of the buffer address pointer to trigger target selection.

	// Write MSB of target address
	outb ( ( src >> C795_PAGE_SHIFT ) & C795_BYTE_MASK, eth_asic_base + C795_ASIC_IOPA );
	// Reg: IOPA, Name: I/O Pipe Address Register, Fields: IOPA_MSB.
	// Purpose: Write the upper 8 bits of the buffer address pointer to complete address selection.

	if ( eth_flags & FLAG_16BIT ) {
		insw ( eth_asic_base + C795_ASIC_IOPD, dst, ( cnt + 1 ) >> 1 );
		// Reg: IOPD, Name: I/O Pipe Data Register, Fields: IOPD_DATA.
		// Purpose: Perform high-speed 16-bit word block inputs from the buffer memory window.
	} else {
		insb ( eth_asic_base + C795_ASIC_IOPD, dst, cnt );
		// Reg: IOPD, Name: I/O Pipe Data Register, Fields: IOPD_DATA.
		// Purpose: Perform fallback 8-bit byte block inputs from the buffer memory window.
	}
}

// Write data block via Programmed I/O (PIO) to the on-board buffer memory.
static void eth_pio_write ( const unsigned char *src, unsigned int dst, unsigned int cnt ) {
	// Write LSB of target address
	outb ( dst & C795_BYTE_MASK, eth_asic_base + C795_ASIC_IOPA );
	// Reg: IOPA, Name: I/O Pipe Address Register, Fields: IOPA_LSB.
	// Purpose: Write the lower 8 bits of the write target address pointer into the target latch.

	// Write MSB of target address
	outb ( ( dst >> C795_PAGE_SHIFT ) & C795_BYTE_MASK, eth_asic_base + C795_ASIC_IOPA );
	// Reg: IOPA, Name: I/O Pipe Address Register, Fields: IOPA_MSB.
	// Purpose: Write the upper 8 bits of the write target address pointer into the target latch.

	if ( eth_flags & FLAG_16BIT ) {
		outsw ( eth_asic_base + C795_ASIC_IOPD, src, ( cnt + 1 ) >> 1 );
		// Reg: IOPD, Name: I/O Pipe Data Register, Fields: IOPD_DATA.
		// Purpose: Conduct high-speed 16-bit word block outputs into the buffer memory window.
	} else {
		outsb ( eth_asic_base + C795_ASIC_IOPD, src, cnt );
		// Reg: IOPD, Name: I/O Pipe Data Register, Fields: IOPD_DATA.
		// Purpose: Conduct fallback 8-bit byte block outputs into the buffer memory window.
	}
}

// =========================================================================
// ISA Probe Functions
// =========================================================================

// Probe1: Test to see if there is an adapter present at the specified I/O Port.
static int ultra_probe1 ( isa_probe_addr_t ioaddr ) {
	unsigned char idreg;
	int checksum = 0;
	int i;

	dbg_printf("in ultra_probe1, ioaddr=%04x\n",ioaddr);

	// Check for a valid smc ultra or EtherEZ I/O port range
	// While these cards normally use the 0x200-0x25f, 0x280-0x31f, 0x340-0x35f, 0x380-0x39f, or
	// 0x3c0-0x3df rabges, the EtherEZ card has a plug and play feature that can allow the
	// BIOS to assign any port within the range 0x000-0x3ff
	if (ioaddr > 0x3ff) return (0);
	
	// Read the GP2 register at offset 7 to inspect Chip ID
	idreg = inb ( ioaddr + C795_ASIC_IOPA );
	// Reg: GP2 / IOPA, Name: General Purpose Register 2, Fields: CHIP_ID (Bits 7-4).
	// Purpose: Verify whether the board contains an SMC Ultra (0x20) or SMC EtherEZ (0x40) ID nibble.
    	// Check the ID nibble:
	if ((idreg & C795_GP2_ID_MASK) == C795_GP2_ID_ULTRA) {				// SMC Ultra
		dbg_printf("SMC Ultra detected\n");
	} else if ((idreg & C795_GP2_ID_MASK) == C795_GP2_ID_ETHEREZ) { 		// SMC EtherEZ
		dbg_printf("SMC EtherEZ detected\n");
	} else {
		dbg_printf("NOT an SMC csrd!\n");
		return (0);
	}

	// Compute configuration checksum over the LAN Address Registers
	for ( i = 0; i < 8; i++ ) {
		checksum += inb ( ioaddr + C795_ASIC_LAR0 + i );
		// Reg: LAR0 - LAR7, Name: LAN Address Register, Fields: LAR_VAL.
		// Purpose: Accumulate station address configurations to validate the on-board checksum.
	}

	if ( ( checksum & C795_CHECKSUM_MASK ) != C795_CHECKSUM_VALID ) {
		dbg_printf("bad smc ultra checksum\n");
		return 0;
	}

	return 1; // Card detected successfully
}

// Probe: Complete adapter verification, read parameters, initialize, and test.
static int ultra_probe ( struct nic *nic, struct isa_device *isa ) {
	int i;
	unsigned char reg4;
	unsigned char piomode;
	unsigned char addr;
	unsigned char irqreg;
	unsigned char num_pages;
	int decoded_irq;
	
	// Setup internal variables
	nic->irqno = 0;
	nic->ioaddr = isa->ioaddr;
	eth_nic_base = isa->ioaddr + C795_NIC_OFFSET;
	eth_asic_base = isa->ioaddr;

	// check for valid io address
	if (isa->ioaddr == 0) return (0);

	// Read the Interrupt Request Register configuration state, safety-mask MSB
	reg4 = inb ( eth_asic_base + C795_ASIC_IRR ) & C795_IRR_MASK;
	// Reg: IRR, Name: Interrupt Request Register, Fields: IR_SEL / REG_SET_SEL.
	// Purpose: Extract configuration parameters of the Interrupt Request Register.

	// Switch board to access the station address register bank
	outb ( reg4, eth_asic_base + C795_ASIC_IRR );
	// Reg: IRR, Name: Interrupt Request Register, Fields: REG_SET_SEL.
	// Purpose: Clear MSB of IRR to activate selection of the station address configuration bank.

	// Select station address configuration bank
	reg4 = inb ( eth_asic_base + C795_ASIC_IRR ) & C795_IRR_MASK;
	// Reg: IRR, Name: Interrupt Request Register, Fields: IR_SEL.
	// Purpose: Read Interrupt Request Register state to preserve settings prior to bank switching.

	outb ( reg4, eth_asic_base + C795_ASIC_IRR );
	// Reg: IRR, Name: Interrupt Request Register, Fields: REG_SET_SEL.
	// Purpose: Clear MSB of IRR to activate access to the LAN Address Registers.

	// Read MAC address directly from LAN Address Registers
	for ( i = 0; i < ETH_ALEN; i++ ) {
		nic->node_addr[i] = inb ( eth_asic_base + C795_ASIC_LAR0 + i );
		// Reg: LAR0 - LAR5, Name: LAN Address Register, Fields: LAR_VAL.
		// Purpose: Read MAC address octets stored in physical non-volatile configuration memory.
	}

	// Switch to the Alternate Configuration Register set
	outb ( C795_IRR_ALT_BANK | reg4, eth_asic_base + C795_ASIC_IRR );
	// Reg: IRR, Name: Interrupt Request Register, Fields: REG_SET_SEL.
	// Purpose: Assert MSB of IRR to enable configuration mapping mode for alternate parameters.

	// Enabled FINE16 mode to prevent BIOS ROM width mismatches during warm boots
	outb ( C795_BIO_ALT_FINE16 | inb ( eth_asic_base + C795_ASIC_BIO_ALT ), eth_asic_base + C795_ASIC_BIO_ALT );
	// Reg: BIO_ALT, Name: Alternate BIOS/Bus Width Register, Fields: FINE16_EN.
	// Purpose: Set FINE16 mode in BIOS Select Register to ensure proper 16-bit memory transactions.

	// Query Programmed I/O mode configurations
	piomode = inb ( eth_asic_base + C795_ASIC_LAR0 );
	// Reg: LAR0 (Alternate Map), Name: Alternate Config Register 8, Fields: PIO_MODE.
	// Purpose: Inspect interface hardware config to see if programmed-I/O select is set.

	// Retrieve Memory size configuration byte
	addr = inb ( eth_asic_base + C795_ASIC_ALT_ADDR_REG );
	// Reg: Alternate Memory Configuration Register, Name: Alternate Config Register 11, Fields: MEM_SIZE.
	// Purpose: Retrieve memory sizing fields to determine total SRAM buffer pages on-board.

	// Read IRQ map configurations
	irqreg = inb ( eth_asic_base + C795_ASIC_ALT_IRQ_REG );
	// Reg: Alternate Interrupt Configuration Register, Name: Alternate Config Register 13, Fields: IRQ_CONFIG.
	// Purpose: Read physical EEPROM interrupt assignment details mapped to Alternate Config Register 13.

	// Restore standard station address bank selection
	outb ( reg4, eth_asic_base + C795_ASIC_IRR );
	// Reg: IRR, Name: Interrupt Request Register, Fields: REG_SET_SEL.
	// Purpose: Clear MSB of IRR to safely return the chip bank logic to normal runtime settings.

	// Map board IRQ lines
	unsigned char irqmap[] = { 0, 9, 3, 5, 7, 10, 11, 15 };
	decoded_irq = irqmap[ ( ( irqreg & C795_ICR13_IRQ_BIT6 ) >> C795_ICR13_IRQ_BIT6_SHIFT ) + 
	                      ( ( irqreg & C795_ICR13_IRQ_BITS23 ) >> C795_ICR13_IRQ_BITS23_SHIFT ) ];
	nic->irqno = decoded_irq;

	// Print diagnostics output displaying crucial EEPROM configurations
	DBG ( "smc_ultra: piomode=0x%02x, addr=0x%02x, irqreg=0x%02x, decoded_irq=%d\n",
	      piomode, addr, irqreg, decoded_irq );

	// Set up buffer geometry
	short num_pages_tbl[4] = { 0x20, 0x40, 0x80, 0xff };
	num_pages = num_pages_tbl[ ( addr >> C795_MCR_MEMSIZE_SHIFT ) & C795_MCR_MEMSIZE_MASK ];

	eth_tx_start = 0;
	eth_rx_start = C795_RX_START_PAGE; // pages reserved for TX Buffer
	eth_memsize  = num_pages;

	// =========================================================================
	// Combined Open & NS8390 Core Initialization
	// =========================================================================

	// Disable shared memory for safety in Programmed I/O mode
	outb ( 0x00, eth_asic_base + C795_ASIC_MSR );
	// Reg: MSR, Name: Memory Select Register, Fields: MEM_EN.
	// Purpose: Write 0x00 to disable shared memory, avoiding any potential conflicts with other ISA devices.

	// Configure LA Address Register to enable 16-bit operation on the bus
	outb ( C795_LAAR_M16EN, eth_asic_base + C795_ASIC_LAAR );
	// Reg: LAAR, Name: LA Address Register, Fields: M16EN.
	// Purpose: Write C795_LAAR_M16EN to enable 16-bit bus transactions, which increases throughput.

	// Select the Alternate Register set to configure the IRQ routing
	outb ( C795_IRR_ALT_BANK | reg4, eth_asic_base + C795_ASIC_IRR );
	// Reg: IRR, Name: Interrupt Request Register, Fields: REG_SET_SEL.
	// Purpose: Assert the bank selector bit in IRR to route register access to Alternate Configuration parameters.

	// Set the hardware IRQ line routing within the Alternate IRQ Configuration Register
	unsigned char irq2reg[] = {
		0x00, 0x00, 0x04, 0x08, 0x00, 0x0C, 0x00, 0x40,
		0x00, 0x04, 0x44, 0x48, 0x00, 0x00, 0x00, 0x4C
	};
	if ( decoded_irq < 16 ) {
		outb ( ( inb ( eth_asic_base + C795_ASIC_ALT_IRQ_REG ) & ~C795_ALT_IRQ_MASK ) | irq2reg[decoded_irq], eth_asic_base + C795_ASIC_ALT_IRQ_REG );
		// Reg: ALT_IRQ_REG, Name: Alternate Interrupt Configuration Register, Fields: IRQ_SEL.
		// Purpose: Mask and write IRQ routing settings matching the EEPROM configuration to connect standard lines.
	}

	// Restore standard LAN Address Register bank selection
	outb ( reg4, eth_asic_base + C795_ASIC_IRR );
	// Reg: IRR, Name: Interrupt Request Register, Fields: REG_SET_SEL.
	// Purpose: Clear IRR alternate bank selection bit to return register mapper logic to normal mode.

	// Configure board Control Logic to explicitly activate Programmed I/O (PIO) mode and allow interrupts
	outb ( C795_IJR_PIO_INT_EN, eth_asic_base + C795_ASIC_IJR );
	// Reg: IJR, Name: Initialize Jumper Register, Fields: PIO_EN / INT_EN.
	// Purpose: Write C795_IJR_PIO_INT_EN to Initialize Jumper Register (IJR) to enable both PIO access mode and interrupt lanes.

	// Enable buffer ring-read auto-wrap
	outb ( C795_RSAR1_AWRAP, eth_nic_base + C795_NIC_RSAR1 );
	// Reg: RSAR1, Name: Remote Start Address Register 1, Fields: AWRAP_EN (bit 0).
	// Purpose: Write C795_RSAR1_AWRAP to Remote Start Address Register 1 to allow hardware auto-wrapping.

	// Set the early receive warning count high enough to avoid unwanted warning interrupts
	outb ( C795_ERWCNT_DISABLE, eth_nic_base + C795_NIC_ERWCNT );
	// Reg: ERWCNT, Name: Early Receive Warning Count Register, Fields: ERW_VAL.
	// Purpose: Write C795_ERWCNT_DISABLE to the Early Receive Warning Count Register (ERWCNT) to bypass unnecessary early alerts.

	// Print physical identification parameters
	printf ( "smc_ultra: SMC Ultra/EtherEZ at %04x, MAC %s, IRQ %d (Programmed I/O mode).\n",
	         eth_nic_base - C795_NIC_OFFSET, eth_ntoa ( nic->node_addr ), decoded_irq );

	// Conduct 8-bit PIO transfer Verification
	static const unsigned char test_pattern[] = "SMC Ultra 83C795 loopback test pattern";
	unsigned char test_buffer[sizeof(test_pattern)];

	eth_flags = FLAG_PIO;
	memset ( test_buffer, 0, sizeof ( test_buffer ) );
	eth_pio_write ( test_pattern, 0x0000, sizeof ( test_pattern ) );
	eth_pio_read  ( 0x0000, test_buffer, sizeof ( test_pattern ) );
	if ( memcmp ( test_pattern, test_buffer, sizeof ( test_pattern ) ) != 0 ) {
		DBG ( "smc_ultra: 8-bit memory validation failed!\n" );
		return 0;
	}

	// Conduct 16-bit PIO transfer Verification
	eth_flags = FLAG_PIO | FLAG_16BIT;
	memset ( test_buffer, 0, sizeof ( test_buffer ) );
	eth_pio_write ( test_pattern, 0x0000, sizeof ( test_pattern ) );
	eth_pio_read  ( 0x0000, test_buffer, sizeof ( test_pattern ) );
	if ( memcmp ( test_pattern, test_buffer, sizeof ( test_pattern ) ) != 0 ) {
		DBG ( "smc_ultra: 16-bit memory validation failed!\n" );
		return 0;
	}

	// Complete interface associations
	ultra_reset ( nic, isa );
	nic->nic_op = &ultra_operations;
	return 1;
}

// Disable: Gracefully shutdown the adapter.
static void ultra_disable ( struct nic *nic, struct isa_device *isa ) {
	ultra_reset ( nic, isa );
}

// =========================================================================
// Adapter Hardware Management Functions
// =========================================================================

// enable_multicast: Enable reception of multicast/broadcast frames and configure filters.
static void enable_multicast ( unsigned short eth_nic_base ) {
	int i;

	// Select Page 1 of NIC Registers to set multicast address filters
	outb ( C795_CR_PAGE1 | C795_CR_RD2 | C795_CR_STP, eth_nic_base + C795_NIC_CR );
	// Short: CR, Verbose: Command Register, Fields: PAGE1, RD2, STP.
	// Comment: Write command flags to Command Register (CR) to switch register access to Page 1.

	// Load multicast address filter registers MAR0-MAR7 with broadcast/all-ones values
	for ( i = 0; i < 8; i++ ) {
		outb ( C795_MAR_VAL_ALL, eth_nic_base + C795_NIC_MAR0 + i );
		// Short: MAR, Verbose: Multicast Address Register, Fields: MAR_VAL.
		// Comment: Write multicast enable filter masks to the Multicast Address Register (MAR) to accept all multicast packets.
	}

	// Switch command register to Page 0
	outb ( C795_CR_PAGE0 | C795_CR_RD2 | C795_CR_STA, eth_nic_base + C795_NIC_CR );
	// Short: CR, Verbose: Command Register, Fields: PAGE0, RD2, STA.
	// Comment: Write command flags to Command Register (CR) to return access to Page 0 and start the controller.

	// Enable reception of multicast and broadcast frames
	outb ( C795_RCR_AB | C795_RCR_AM, eth_nic_base + C795_NIC_RCR );
	// Short: RCR, Verbose: Receive Configuration Register, Fields: AB, AM.
	// Comment: Write receive criteria masks to Receive Configuration Register (RCR) to allow incoming broadcast and multicast traffic.
}

// Reset: Re-initialize the chip state and align buffer indexes.
static void ultra_reset ( struct nic *nic, struct isa_device *isa __unused ) {
	int i;

	// Place NIC in stop state and disable remote DMA
	outb ( C795_CR_PAGE0 | C795_CR_RD2 | C795_CR_STP, eth_nic_base + C795_NIC_CR );
	// Short: CR, Verbose: Command Register, Fields: PAGE0, RD2, STP.
	// Purpose: Place the core into register page 0, disable remote DMA, and invoke physical stop state.

	// Select data bus geometry based on probed widths
	if ( eth_flags & FLAG_16BIT ) {
		outb ( C795_DCR_WTS | C795_DCR_FT1 | C795_DCR_LS, eth_nic_base + C795_NIC_DCR );
		// Reg: DCR, Name: Data Configuration Register, Fields: WTS, FT1, LS.
		// Purpose: Configure core for 16-bit transactions, FIFO burst sizing, and internal loopback isolation.
	} else {
		outb ( C795_DCR_FT1 | C795_DCR_LS, eth_nic_base + C795_NIC_DCR );
		// Reg: DCR, Name: Data Configuration Register, Fields: FT1, LS.
		// Purpose: Configure core for 8-bit transactions, FIFO burst sizing, and internal loopback isolation.
	}

	// Zero the remote byte count registers
	outb ( 0, eth_nic_base + C795_NIC_RBCR0 );
	// Reg: RBCR0, Name: Remote Byte Count Register 0, Fields: RBCR0_VAL.
	// Purpose: Reset lower byte of remote byte count registers.

	outb ( 0, eth_nic_base + C795_NIC_RBCR1 );
	// Reg: RBCR1, Name: Remote Byte Count Register 1, Fields: RBCR1_VAL.
	// Purpose: Reset upper byte of remote byte count registers.

	// Suppress input processing during initial setup using Monitor Mode
	outb ( C795_RCR_MON, eth_nic_base + C795_NIC_RCR );
	// Reg: RCR, Name: Receive Configuration Register, Fields: MON.
	// Purpose: Put the receiver into monitor mode to halt passive frame parsing.

	// Place the transmitter in loopback
	outb ( C795_TCR_LB0, eth_nic_base + C795_NIC_TCR );
	// Reg: TCR, Name: Transmit Configuration Register, Fields: LB0.
	// Purpose: Configure internal tx loopback to protect local media from initialization signals.

	// Apply buffer memory geometry configurations
	outb ( eth_tx_start, eth_nic_base + C795_NIC_TPSR );
	// Reg: TPSR, Name: Transmit Page Start Register, Fields: TPSR_VAL.
	// Purpose: Assign start page index for the transmit buffer space.

	outb ( eth_rx_start, eth_nic_base + C795_NIC_PSTART );
	// Reg: PSTART, Name: Page Start Register, Fields: PSTART_VAL.
	// Purpose: Set the starting page address for the active receive ring buffer.

	outb ( eth_memsize, eth_nic_base + C795_NIC_PSTOP );
	// Reg: PSTOP, Name: Page Stop Register, Fields: PSTOP_VAL.
	// Purpose: Set ending boundary page address for the on-board SRAM receive space.

	outb ( eth_memsize - 1, eth_nic_base + C795_NIC_BNDRY );
	// Reg: BNDRY, Name: Boundary Pointer Register, Fields: BNDRY_VAL.
	// Purpose: Set the initial read boundary pointer to the top boundary page.

	// Clear lingering interrupt events
	outb ( C795_ISR_CLEAR_ALL, eth_nic_base + C795_NIC_ISR );
	// Reg: ISR, Name: Interrupt Status Register, Fields: ISR_VAL.
	// Purpose: Clear all event flags currently recorded in the status registers.

	// Mask interrupts since the runtime driver relies solely on Polling
	outb ( 0, eth_nic_base + C795_NIC_IMR );
	// Reg: IMR, Name: Interrupt Mask Register, Fields: IMR_VAL.
	// Purpose: Ensure all interrupt generation from the controller is masked.

	// Transition core to Page 1 configuration registers
	outb ( C795_CR_PAGE1 | C795_CR_RD2 | C795_CR_STP, eth_nic_base + C795_NIC_CR );
	// Reg: CR, Name: Command Register, Fields: PAGE1, RD2, STP.
	// Purpose: Enter Page 1 to write MAC configurations and multicast boundaries while in stop state.

	// Load physical address registers
	for ( i = 0; i < ETH_ALEN; i++ ) {
		outb ( nic->node_addr[i], eth_nic_base + C795_NIC_PAR0 + i );
		// Reg: PAR0 - PAR5, Name: Physical Address Register, Fields: PAR_VAL.
		// Purpose: Program MAC Address octets into active physical address filter logic.
	}

	// Set CURR to point to the starting page of the receive buffer
	outb ( eth_rx_start, eth_nic_base + C795_NIC_CURR );
	// Reg: CURR, Name: Current Page Register, Fields: CURR_VAL.
	// Purpose: Write starting receive page to Current Page Register (CURR) to align with boundary pointer.

	// Transition back to Page 0 and start internal processing
	outb ( C795_CR_PAGE0 | C795_CR_RD2 | C795_CR_STA, eth_nic_base + C795_NIC_CR );
	// Reg: CR, Name: Command Register, Fields: PAGE0, RD2, STA.
	// Purpose: Shift command register to Page 0 and transition the core out of stop state into active mode.

	// Clear status events once more
	outb ( C795_ISR_CLEAR_ALL, eth_nic_base + C795_NIC_ISR );
	// Reg: ISR, Name: Interrupt Status Register, Fields: ISR_VAL.
	// Purpose: Ensure any final initialization state flags are fully acknowledged and cleared.

	// Turn off internal loopback and configure active transmit mode
	outb ( 0, eth_nic_base + C795_NIC_TCR );
	// Reg: TCR, Name: Transmit Configuration Register, Fields: LB_VAL.
	// Purpose: Put transceivers into normal operational transmit mode.

	// Delegate configuration of multicast address filters and receive modes to helper function
	enable_multicast ( eth_nic_base );
}

// Poll: Check for incoming frames on the adapter.
static int ultra_poll ( struct nic *nic, int retrieve ) {
	int ret = 0;
	unsigned char rstat, curr, next;
	unsigned short len, frag;
	unsigned short pktoff;
	unsigned char *p;
	struct c795_ringbuffer pkthdr = { 0 };

	// Query current packet reception status registers
	rstat = inb ( eth_nic_base + C795_NIC_RSR );
	// Reg: RSR, Name: Receive Status Register, Fields: PRX.
	// Purpose: Query packet reception status registers to verify if frames are currently latched.

	if ( ! ( rstat & C795_RSR_PRX ) ) {
		return 0;
	}

	// Read current boundary read pointer position
	next = inb ( eth_nic_base + C795_NIC_BNDRY ) + 1;
	// Reg: BNDRY, Name: Boundary Pointer Register, Fields: BNDRY_VAL.
	// Purpose: Read current boundary read pointer to obtain start indexes of active packets.

	if ( next >= eth_memsize ) {
		next = eth_rx_start;
	}

	// Switch core to Page 1 register set to check current write pointer
	outb ( C795_CR_PAGE1 | C795_CR_RD2 | C795_CR_STA, eth_nic_base + C795_NIC_CR );
	// Reg: CR, Name: Command Register, Fields: PAGE1, RD2, STA.
	// Purpose: Enter register Page 1 to inspect write pointer (CURR) register while active.

	curr = inb ( eth_nic_base + C795_NIC_CURR );
	// Reg: CURR, Name: Current Page Register, Fields: CURR_VAL.
	// Purpose: Read current page register to determine current active write pointer locations.

	// Restore standard operational Page 0 register views
	outb ( C795_CR_PAGE0 | C795_CR_RD2 | C795_CR_STA, eth_nic_base + C795_NIC_CR );
	// Reg: CR, Name: Command Register, Fields: PAGE0, RD2, STA.
	// Purpose: Switch back to register Page 0 view.

	if ( curr >= eth_memsize ) {
		curr = eth_rx_start;
	}

	if ( curr == next ) {
		return 0;
	}

	if ( ! retrieve ) {
		return 1;
	}

	// Calculate packet byte location offsets within SRAM
	pktoff = next << C795_PAGE_SHIFT;

	// Extract active packet ringbuffer header via Programmed I/O
	eth_pio_read ( pktoff, ( unsigned char * ) &pkthdr, sizeof ( pkthdr ) );

	pktoff += sizeof ( pkthdr );

	// Frame length calculation (subtract FCS)
	len = pkthdr.len - C795_FCS_LEN;

	if ( ( ( pkthdr.status & C795_RSR_PRX ) == 0 ) || ( len < ETH_ZLEN ) || ( len > ETH_FRAME_LEN ) ) {
		DBG ( "smc_ultra: Bogus packet headers detected, ignoring.\n" );
		return 0;
	} else {
		p = nic->packet;
		nic->packetlen = len;
		frag = ( eth_memsize << C795_PAGE_SHIFT ) - pktoff;

		if ( len > frag ) {
			// Parse first segment before memory boundary wraps
			eth_pio_read ( pktoff, p, frag );
			pktoff = eth_rx_start << C795_PAGE_SHIFT;
			p += frag;
			len -= frag;
		}

		// Parse remaining packet segment
		eth_pio_read ( pktoff, p, len );
		ret = 1;
	}

	// Update boundary read pointer
	next = pkthdr.next;
	if ( next == eth_rx_start ) {
		next = eth_memsize;
	}

	outb ( next - 1, eth_nic_base + C795_NIC_BNDRY );
	// Reg: BNDRY, Name: Boundary Pointer Register, Fields: BNDRY_VAL.
	// Purpose: Write the updated read pointer position back to boundary register to clear buffer space.

	return ret;
}

// Transmit: Submit an outgoing Ethernet packet onto the wire.
static void ultra_transmit ( struct nic *nic, const char *d, unsigned int t, unsigned int s, const char *p ) {
	unsigned short type;
	type = ( t >> 8 ) | ( t << 8 );

	// Push destination hardware address, source hardware address, type, and payload to on-board buffer
	eth_pio_write ( ( const unsigned char * ) d, eth_tx_start << C795_PAGE_SHIFT, ETH_ALEN );
	eth_pio_write ( nic->node_addr, ( eth_tx_start << C795_PAGE_SHIFT ) + ETH_ALEN, ETH_ALEN );
	eth_pio_write ( ( const unsigned char * ) &type, ( eth_tx_start << C795_PAGE_SHIFT ) + ( ETH_ALEN + ETH_ALEN ), 2 );
	eth_pio_write ( ( const unsigned char * ) p, ( eth_tx_start << C795_PAGE_SHIFT ) + ETH_HLEN, s );

	s += ETH_HLEN;
	if ( s < ETH_ZLEN ) {
		s = ETH_ZLEN;
	}

	// Ensure Page 0 is active and state is set to start
	outb ( C795_CR_PAGE0 | C795_CR_RD2 | C795_CR_STA, eth_nic_base + C795_NIC_CR );
	// Reg: CR, Name: Command Register, Fields: PAGE0, RD2, STA.
	// Purpose: Align interface Command registers to page 0 in active start state.

	// Load transmit buffer start page indexes
	outb ( eth_tx_start, eth_nic_base + C795_NIC_TPSR );
	// Reg: TPSR, Name: Transmit Page Start Register, Fields: TPSR_VAL.
	// Purpose: Program transmit page start addresses.

	// Load transaction size details
	outb ( s, eth_nic_base + C795_NIC_TBCR0 );
	// Reg: TBCR0, Name: Transmit Byte Count Register 0, Fields: TBCR0_VAL.
	// Purpose: Write lower 8 bits of packet length parameters.

	outb ( s >> C795_PAGE_SHIFT, eth_nic_base + C795_NIC_TBCR1 );
	// Reg: TBCR1, Name: Transmit Byte Count Register 1, Fields: TBCR1_VAL.
	// Purpose: Write upper 8 bits of packet length parameters.

	// Trigger frame output transmission
	outb ( C795_CR_PAGE0 | C795_CR_TXP | C795_CR_RD2 | C795_CR_STA, eth_nic_base + C795_NIC_CR );
	// Reg: CR, Name: Command Register, Fields: PAGE0, TXP, RD2, STA.
	// Purpose: Set the TXP bit inside core command registers to initiate instant output onto the medium.
}

// =========================================================================
// Driver Registration / Binding Declarations
// =========================================================================

static struct nic_operations ultra_operations = {
	.connect  = dummy_connect,
	.poll     = ultra_poll,
	.transmit = ultra_transmit,
	.irq      = dummy_irq,
};

// Register with iPXE's ISA framework
ISA_DRIVER ( ultra_driver, ultra_probe_addrs, ultra_probe1, GENERIC_ISAPNP_VENDOR, 0x0600 );

// Bind as a standard Network Interface Card driver
DRIVER ( "smc_ultra", nic_driver, isapnp_driver, ultra_driver, ultra_probe, ultra_disable, no_fake_bss );

ISA_ROM ( "smc_ultra", "SMC Ultra/EtherEZ" );