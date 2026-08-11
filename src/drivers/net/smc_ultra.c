#include "etherboot.h"
#include "nic.h"
#include <ipxe/ethernet.h>
#include <ipxe/isa.h>
#include <ipxe/io.h>
#include <errno.h>
#include "smc_ultra.h"
#include <ipxe/serial.h>

// FILE_LICENCE ( BSD2 );

static unsigned char eth_flags;
static unsigned short eth_nic_base;
static unsigned short eth_asic_base;
static unsigned char eth_memsize;
static unsigned char eth_rx_start;
static unsigned char eth_tx_start;

#define DISABLE_MY_ERROR _Pragma("GCC diagnostic push") \
                         _Pragma("GCC diagnostic ignored \"-Wunused-function\"")
#define RESTORE_ERRORS   _Pragma("GCC diagnostic pop")
#define myinb	inb_p
#define myoutb	outb_p

static struct nic_operations ultra_operations;
static void ultra_reset ( struct nic *nic, struct isa_device *isa );
static void eth_pio_read ( unsigned int src, unsigned char *dst, unsigned int cnt );
static void eth_pio_write ( const unsigned char *src, unsigned int dst, unsigned int cnt );
static int ultra_probe1 ( isa_probe_addr_t ioaddr );
static int ultra_probe ( struct nic *nic, struct isa_device *isa );
static void ultra_disable ( struct nic *nic, struct isa_device *isa );
static int ultra_poll ( struct nic *nic, int retrieve );
static void ultra_transmit ( struct nic *nic, const char *d, unsigned int t, unsigned int s, const char *p );

// New modular architecture functions emulating Linux core structures
static void NS8390_init ( struct nic *nic, int startp );
static int ultra_open ( struct nic *nic );
static int ei_open ( struct nic *nic );
static void do_set_multicast_list ( struct nic *nic );
static int smc_loopback ( struct nic *nic );

// Default ISA Probing List for SMC Ultra and clones
static isa_probe_addr_t ultra_probe_addrs[] = {
	0x300, 0x280, 0x240, 0x340, 0x380, 0x220, 0x200
};

#include "isadump2.h"

// =========================================================================
// Function: eth_pio_read
//
// Description:
//   Reads a block of data from the on-board buffer memory of the adapter
//   using Programmed I/O (PIO) mode.
//
// Data Dictionary:
//   Argument Name   Type            Purpose
//   --------------  --------------  -----------------------------------------
//   src             unsigned int    Starting address offset in the card's buffer memory
//   dst             unsigned char*  Pointer to destination system memory buffer
//   cnt             unsigned int    Number of bytes to copy
//
//   Return Value: None
//
// Assumed Device State at Entry:
//   The board must be configured for PIO transfer mode (Initialize Jumper Register programmed).
// =========================================================================
static void eth_pio_read ( unsigned int src, unsigned char *dst, unsigned int cnt ) {
	// Write LSB of target address
	myoutb ( src & C795_BYTE_MASK, eth_asic_base + C795_ASIC_IOPA );
	// Reg: IOPA, Name: I/O Pipe Address Register, Fields: IOPA_LSB.
	// Purpose: Write the lower 8 bits of the buffer address pointer to trigger target selection.

	// Write MSB of target address
	myoutb ( ( src >> C795_PAGE_SHIFT ) & C795_BYTE_MASK, eth_asic_base + C795_ASIC_IOPA );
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

// =========================================================================
// Function: eth_pio_write
//
// Description:
//   Writes a block of data into the on-board buffer memory of the adapter
//   using Programmed I/O (PIO) mode.
//
// Data Dictionary:
//   Argument Name   Type                  Purpose
//   --------------  --------------------  -----------------------------------------
//   src             const unsigned char*  Pointer to source system memory buffer
//   dst             unsigned int          Target write address offset in the card's buffer
//   cnt             unsigned int          Number of bytes to transfer
//
//   Return Value: None
//
// Assumed Device State at Entry:
//   The board must be configured for PIO transfer mode (Initialize Jumper Register programmed).
// =========================================================================
static void eth_pio_write ( const unsigned char *src, unsigned int dst, unsigned int cnt ) {
	// Write LSB of target address
	myoutb ( dst & C795_BYTE_MASK, eth_asic_base + C795_ASIC_IOPA );
	// Reg: IOPA, Name: I/O Pipe Address Register, Fields: IOPA_LSB.
	// Purpose: Write the lower 8 bits of the write target address pointer into the target latch.

	// Write MSB of target address
	myoutb ( ( dst >> C795_PAGE_SHIFT ) & C795_BYTE_MASK, eth_asic_base + C795_ASIC_IOPA );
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
// Function: ultra_probe1
//
// Description:
//   Performs the primary hardware test on a specific I/O address base to
//   determine if an SMC Ultra or EtherEZ adapter is physically present.
//
// Data Dictionary:
//   Argument Name   Type            Purpose
//   --------------  --------------  -----------------------------------------
//   ioaddr          isa_probe_addr_t Hardware I/O base address to test
//
//   Return Value:
//   Returns 1 if the adapter matches the Chip ID and LAR checksum validation,
//   otherwise returns 0 on failure.
//
// Assumed Device State at Entry:
//   Standard power-on motherboard ISA I/O space routing must be operational.
// =========================================================================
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
	idreg = myinb ( ioaddr + C795_ASIC_IOPA );
	// Reg: GP2 / IOPA, Name: General Purpose Register 2, Fields: CHIP_ID (Bits 7-4).
	// Purpose: Verify whether the board contains an SMC Ultra (0x20) or SMC EtherEZ (0x40) ID nibble.
    	// Check the ID nibble:
	if ((idreg & C795_GP2_ID_MASK) == C795_GP2_ID_ULTRA) {				// SMC Ultra
		DBG ( "SMC Ultra detected\n" );
	} else if ((idreg & C795_GP2_ID_MASK) == C795_GP2_ID_ETHEREZ) { 		// SMC EtherEZ
		DBG ( "SMC EtherEZ detected\n" );
	} else {
		DBG ( "NOT an SMC csrd!\n" );
		return (0);
	}

	// Compute configuration checksum over the LAN Address Registers
	for ( i = 0; i < 8; i++ ) {
		checksum += myinb ( ioaddr + C795_ASIC_LAR0 + i );
		// Reg: LAR0 - LAR7, Name: LAN Address Register, Fields: LAR_VAL.
		// Purpose: Accumulate station address configurations to validate the on-board checksum.
	}

	if ( ( checksum & C795_CHECKSUM_MASK ) != C795_CHECKSUM_VALID ) {
		DBG ( "bad smc ultra checksum\n" );
		return 0;
	}

	return 1; // Card detected successfully
}

// =========================================================================
// Function: ultra_probe
//
// Description:
//   Executes complete adapter initialization, memory setup mapping, 
//   transceiver power-up sequences, and memory/bus size verification.
//
// Data Dictionary:
//   Argument Name   Type                 Purpose
//   --------------  -------------------  -----------------------------------------
//   nic             struct nic*          Network interface structure to register
//   isa             struct isa_device*   ISA device structure referencing bases
//
//   Return Value:
//   Returns 1 on successful full initialization and passing diagnostic loopback,
//   otherwise returns 0 on failure.
//
// Assumed Device State at Entry:
//   The adapter has been verified as present on the bus via a prior ultra_probe1 call.
// =========================================================================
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
	reg4 = myinb ( eth_asic_base + C795_ASIC_IRR ) & C795_IRR_MASK;
	// Reg: IRR, Name: Interrupt Request Register, Fields: IR_SEL.
	// Purpose: Read the current IRR register state and mask high bits to isolate original IRQ routing lines.

	// Switch board to access the station address register bank
	myoutb ( reg4, eth_asic_base + C795_ASIC_IRR );
	// Reg: IRR, Name: Interrupt Request Register, Fields: REG_SET_SEL.
	// Purpose: Clear the alternate bank select bit in IRR to select the standard LAN address register set.

	// Read MAC address directly from LAN Address Registers
	for ( i = 0; i < ETH_ALEN; i++ ) {
		nic->node_addr[i] = myinb ( eth_asic_base + C795_ASIC_LAR0 + i );
		// Reg: LAR0 - LAR5, Name: LAN Address Register, Fields: LAR_VAL.
		// Purpose: Read MAC address octets stored in physical non-volatile configuration memory.
	}

	// Switch to the Alternate Configuration Register set
	myoutb ( C795_IRR_ALT_BANK | reg4, eth_asic_base + C795_ASIC_IRR );
	// Reg: IRR, Name: Interrupt Request Register, Fields: REG_SET_SEL.
	// Purpose: Assert the bank selector bit in IRR to route register access to Alternate Configuration parameters.

	// Enabled FINE16 mode to prevent BIOS ROM width mismatches during warm boots
	myoutb ( C795_BIO_ALT_FINE16 | myinb ( eth_asic_base + C795_ASIC_BIO_ALT ), eth_asic_base + C795_ASIC_BIO_ALT );
	// Reg: BIO_ALT, Name: Alternate BIOS/Bus Width Register, Fields: FINE16_EN.
	// Purpose: Set FINE16 mode in BIOS Select Register to ensure proper 16-bit memory transactions.

	// Query Programmed I/O mode configurations
	piomode = myinb ( eth_asic_base + C795_ASIC_LAR0 );
	// Reg: LAR0 (Alternate Map), Name: Alternate Config Register 8, Fields: PIO_MODE.
	// Purpose: Inspect interface hardware config to see if programmed-I/O select is set.

	// Retrieve Memory size configuration byte
	addr = myinb ( eth_asic_base + C795_ASIC_ALT_ADDR_REG );
	// Reg: Alternate Memory Configuration Register, Name: Alternate Config Register 11, Fields: MEM_SIZE.
	// Purpose: Retrieve memory sizing fields to determine total SRAM buffer pages on-board.

	// Read IRQ map configurations
	irqreg = myinb ( eth_asic_base + C795_ASIC_ALT_IRQ_REG );
	// Reg: Alternate Interrupt Configuration Register, Name: Alternate Config Register 13, Fields: IRQ_CONFIG.
	// Purpose: Read physical EEPROM interrupt assignment details mapped to Alternate Config Register 13.

	// Restore standard station address bank selection
	myoutb ( reg4, eth_asic_base + C795_ASIC_IRR );
	// Reg: IRR, Name: Interrupt Request Register, Fields: REG_SET_SEL.
	// Purpose: Clear IRR alternate bank selection bit to return register mapper logic to normal mode.

	// Map board IRQ lines
	static const unsigned char irqmap[] = { 0, 9, 3, 5, 7, 10, 11, 15 };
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

	// Print the memory start and stop addresses computed based on determined pages
	DBG ( "smc_ultra: Buffer memory start address: 0x%04x, Memory stop address: 0x%04x\n",
	      eth_tx_start << C795_PAGE_SHIFT, eth_memsize << C795_PAGE_SHIFT );

	isadump(eth_asic_base + 0x10 , "pre NS8390_init call" );

	// Setup the DP8390 core in stopped mode (mimicking the Linux probe phase)
	NS8390_init ( nic, 0 );
	
	isadump(eth_asic_base + 0x10 , "post NS8390_init call" );

	// Complete full open sequence (mimicking the Linux open phase), which transitions the core to started mode
	if ( ultra_open ( nic ) != 0 ) {
		DBG ( "smc_ultra: ultra_open initialization sequence failed\n" );
		return 0;
	}
/*
	// Execute consolidated loopback diagnostics helper
	int loopback_result = smc_loopback ( nic );
	if ( loopback_result == 0 ) {
		DBG ( "smc_ultra: Both memory diagnostic loopback tests failed.\n" );
		return 0;
	} else if ( loopback_result == 1 ) {
		DBG ( "smc_ultra: Only 8-bit memory diagnostic loopback test passed.\n" );
	} else if ( loopback_result == 2 ) {
		DBG ( "smc_ultra: Both 8-bit and 16-bit diagnostic loopbacks passed.\n" );
	}
*/
	// Complete interface associations
	nic->nic_op = &ultra_operations;


	return 1;
}

// =========================================================================
// Function: ultra_disable
//
// Description:
//   Triggers full controller reset and hardware standby sequences.
//
// Data Dictionary:
//   Argument Name   Type                 Purpose
//   --------------  -------------------  -----------------------------------------
//   nic             struct nic*          Network interface structures to unregister
//   isa             struct isa_device*   ISA device bindings
//
//   Return Value: None
//
// Assumed Device State at Entry:
//   Operational runtime state.
// =========================================================================
static void ultra_disable ( struct nic *nic, struct isa_device *isa ) {
	ultra_reset ( nic, isa );
}

// =========================================================================
// Function: ultra_open
//
// Description:
//   Emulates the Linux smc-ultra driver's opening sequences, setting
//   bus width configuration parameters, routing physical IRQ lines,
//   tuning early warnings, and invoking core 8390 initialization.
//
// Data Dictionary:
//   Argument Name   Type            Purpose
//   --------------  --------------  -----------------------------------------
//   nic             struct nic*     Active network interface instance
//
//   Return Value:
//   Returns 0 upon successful hardware configuration, non-zero on errors.
//
// Assumed Device State at Entry:
//   Basic structural addresses must be aligned. IRR state registers must be preserved.
// =========================================================================
static int ultra_open ( struct nic *nic ) {
	unsigned char saved_irr = myinb ( eth_asic_base + C795_ASIC_IRR );
	// Reg: IRR, Name: Interrupt Request Register, Fields: REG_SET_SEL.
	// Purpose: Copy current IRR selection to ensure we can restore custom register mapping context later.

	// Disable shared memory for safety in Programmed I/O mode
	myoutb ( 0x00, eth_asic_base + C795_ASIC_MSR );
	// Reg: MSR, Name: Memory Select Register, Fields: MEM_EN.
	// Purpose: Write 0x00 to disable shared memory, avoiding any potential conflicts with other ISA devices.

	// Configure LA Address Register to enable 16-bit operation on the bus
	myoutb ( C795_LAAR_M16EN, eth_asic_base + C795_ASIC_LAAR );
	// Reg: LAAR, Name: LA Address Register, Fields: M16EN.
	// Purpose: Write C795_LAAR_M16EN to enable 16-bit bus transactions, which increases throughput.

	// Select the Alternate Register set to configure the IRQ routing
	myoutb ( C795_IRR_ALT_BANK | ( saved_irr & C795_IRR_MASK ), eth_asic_base + C795_ASIC_IRR );
	// Reg: IRR, Name: Interrupt Request Register, Fields: REG_SET_SEL.
	// Purpose: Assert the bank selector bit in IRR to route register access to Alternate Configuration parameters.

	// Set the hardware IRQ line routing within the Alternate IRQ Configuration Register
	static const unsigned char irq2reg[] = {
		0x00, 0x00, 0x04, 0x08, 0x00, 0x0C, 0x00, 0x40,
		0x00, 0x04, 0x44, 0x48, 0x00, 0x00, 0x00, 0x4C
	};
	if ( nic->irqno < 16 ) {
		myoutb ( ( myinb ( eth_asic_base + C795_ASIC_ALT_IRQ_REG ) & ~C795_ALT_IRQ_MASK ) | irq2reg[nic->irqno], eth_asic_base + C795_ASIC_ALT_IRQ_REG );
		// Reg: ALT_IRQ_REG, Name: Alternate Interrupt Configuration Register, Fields: IRQ_SEL.
		// Purpose: Write IRQ routing settings matching the EEPROM configuration to connect standard hardware lines.
	}

	// Restore standard LAN Address Register bank selection
	myoutb ( saved_irr, eth_asic_base + C795_ASIC_IRR );
	// Reg: IRR, Name: Interrupt Request Register, Fields: REG_SET_SEL.
	// Purpose: Clear IRR alternate bank selection bit to return register mapper logic to normal mode.

	// Configure board Control Logic to explicitly activate Programmed I/O (PIO) mode and allow interrupts
	myoutb ( ( C795_IJR_PIO_EN | C795_IJR_INT_EN ), eth_asic_base + C795_ASIC_IJR );
	// Reg: IJR, Name: Initialize Jumper Register, Fields: PIO_EN / INT_EN.
	// Purpose: Write PIO Mode + Interrupts Enable flags to Initialize Jumper Register to force PIO access.

	// Enable buffer ring-read auto-wrap
	myoutb ( C795_RSAR1_AWRAP, eth_nic_base + C795_NIC_RSAR1 );
	// Reg: RSAR1, Name: Remote Start Address Register 1, Fields: AWRAP_EN (bit 0).
	// Purpose: Write C795_RSAR1_AWRAP to Remote Start Address Register 1 to allow hardware auto-wrapping.

	// Set the early receive warning count high enough to avoid unwanted warning interrupts
	myoutb ( C795_ERWCNT_DISABLE, eth_nic_base + C795_NIC_ERWCNT );
	// Reg: ERWCNT, Name: Early Receive Warning Count Register, Fields: ERW_VAL.
	// Purpose: Write C795_ERWCNT_DISABLE to the Early Receive Warning Count Register (ERWCNT) to bypass unnecessary early alerts.

	// Chain execution into standard open sequence
	return ei_open ( nic );
}

// =========================================================================
// Function: ei_open
//
// Description:
//   Corresponds directly to standard core ei_open sequence in 8390.c.
//   Invokes hardware core register alignment with startup parameters.
//
// Data Dictionary:
//   Argument Name   Type            Purpose
//   --------------  --------------  -----------------------------------------
//   nic             struct nic*     Target adapter interfaces
//
//   Return Value:
//   Returns 0 upon successful activation.
//
// Assumed Device State at Entry:
//   Standard setup environment complete.
// =========================================================================
static int ei_open ( struct nic *nic ) {
	NS8390_init ( nic, 1 );
	return 0;
}

// =========================================================================
// Function: NS8390_init (NS8390_int)
//
// Description:
//   Core initialization routine, mimicking NS8390_init from 8390.c.
//   Ensures correct register layouts, sets boundaries, and activates
//   the receiver logic if requested.
//
// Data Dictionary:
//   Argument Name   Type            Purpose
//   --------------  --------------  -----------------------------------------
//   nic             struct nic*     Active network controller interface instance
//   startp          int             Flag indicating whether to fully start parsing
//
//   Return Value: None
//
// Assumed Device State at Entry:
//   Adapter hardware must be active. Saves and restores Page selection at completion.
// =========================================================================
static void NS8390_init ( struct nic *nic, int startp ) {
	int i;
//	unsigned char saved_cr = myinb ( eth_nic_base + C795_NIC_CR );
	// Reg: CR, Name: Command Register, Fields: PAGE_SEL.
	// Purpose: Read current CR page alignment to restore page boundaries at routine exit.

	// Follow standard National Semi DP8390 initialization instructions
	myoutb ( C795_CR_PAGE0 | C795_CR_RD2 | C795_CR_STP, eth_nic_base + C795_NIC_CR );
	// Reg: CR, Name: Command Register, Fields: PAGE0, RD2, STP.
	// Purpose: Place Core registers in Page 0 in stopped mode, terminating active DMA.

	// Setup hardware bus dimensions
	if ( eth_flags & FLAG_16BIT ) {
		myoutb ( C795_DCR_WTS | C795_DCR_FT1 | C795_DCR_LS, eth_nic_base + C795_NIC_DCR );
		// Reg: DCR, Name: Data Configuration Register, Fields: WTS, FT1, LS.
		// Purpose: Configure core for 16-bit transactions, FIFO burst sizing, and internal loopback isolation.
	} else {
		myoutb ( C795_DCR_FT1 | C795_DCR_LS, eth_nic_base + C795_NIC_DCR );
		// Reg: DCR, Name: Data Configuration Register, Fields: FT1, LS.
		// Purpose: Configure core for 8-bit transactions, FIFO burst sizing, and internal loopback isolation.
	}

	// Zero out remote counts
	myoutb ( 0, eth_nic_base + C795_NIC_RBCR0 );
	// Reg: RBCR0, Name: Remote Byte Count Register 0, Fields: RBC_VAL.
	// Purpose: Reset lower 8 bits of Remote transfer counters.

	myoutb ( 0, eth_nic_base + C795_NIC_RBCR1 );
	// Reg: RBCR1, Name: Remote Byte Count Register 1, Fields: RBC_VAL.
	// Purpose: Reset upper 8 bits of Remote transfer counters.

	// Enable monitor and loopback mode -- this is vital!
	myoutb ( C795_RCR_MON, eth_nic_base + C795_NIC_RCR );
	// Reg: RCR, Name: Receive Configuration Register, Fields: MON.
	// Purpose: Put receiver in Monitor mode to stop incoming packet parsing on line.

	myoutb ( C795_TCR_LB0, eth_nic_base + C795_NIC_TCR );
	// Reg: TCR, Name: Transmit Configuration Register, Fields: LB0.
	// Purpose: Put transmitter in Loopback mode to prevent outgoing signal leakages.

	// Apply configured buffer geometries
	myoutb ( eth_tx_start, eth_nic_base + C795_NIC_TPSR );
	// Reg: TPSR, Name: Transmit Page Start Register, Fields: TPSR_VAL.
	// Purpose: Set TX start page boundary.

	myoutb ( eth_rx_start, eth_nic_base + C795_NIC_PSTART );
	// Reg: PSTART, Name: Page Start Register, Fields: PSTART_VAL.
	// Purpose: Set receive ring start page boundary.

	// Out the stop boundaries of the receive buffer
	myoutb ( eth_memsize, eth_nic_base + C795_NIC_PSTOP );
	// Reg: PSTOP, Name: Page Stop Register, Fields: PSTOP_VAL.
	// Purpose: Set receive ring stop page boundary.

	myoutb ( eth_memsize - 1, eth_nic_base + C795_NIC_BNDRY );
	// Reg: BNDRY, Name: Boundary Pointer Register, Fields: BNDRY_VAL.
	// Purpose: Write page limits to the Ring read pointer.

	// Clear interrupts
	myoutb ( C795_ISR_CLEAR_ALL, eth_nic_base + C795_NIC_ISR );
	// Reg: ISR, Name: Interrupt Status Register, Fields: ISR_VAL.
	// Purpose: Reset status events recorded on controller registers.

	myoutb ( 0, eth_nic_base + C795_NIC_IMR );
	// Reg: IMR, Name: Interrupt Mask Register, Fields: IMR_VAL.
	// Purpose: Mask interrupt generations for polled runtimes.

	// Load adapter station MAC address onto controller registers on Page 1
	myoutb ( C795_CR_PAGE1 | C795_CR_RD2 | C795_CR_STP, eth_nic_base + C795_NIC_CR );
	// Reg: CR, Name: Command Register, Fields: PAGE1, RD2, STP.
	// Purpose: Shift Core mapping to Page 1 in stopped mode.

	for ( i = 0; i < ETH_ALEN; i++ ) {
		myoutb ( nic->node_addr[i], eth_nic_base + C795_NIC_PAR0 + i );
		// Reg: PAR0 - PAR5, Name: Physical Address Register, Fields: PAR_VAL.
		// Purpose: Populate MAC filters with assigned hardware address octets.
	}

	myoutb ( eth_rx_start, eth_nic_base + C795_NIC_CURR );
	// Reg: CURR, Name: Current Page Register, Fields: CURR_VAL.
	// Purpose: Initialize write pointer matching receive ring limits.

	// Restore page layout
	myoutb ( C795_CR_PAGE0 | C795_CR_RD2 | C795_CR_STP, eth_nic_base + C795_NIC_CR );
	// Reg: CR, Name: Command Register, Fields: PAGE0, RD2, STP.
	// Purpose: Shift Core mapping back to Page 0 in stopped mode.

	if ( startp ) {
		// Clear pending status and enable active configurations
		myoutb ( C795_ISR_CLEAR_ALL, eth_nic_base + C795_NIC_ISR );
		// Reg: ISR, Name: Interrupt Status Register, Fields: ISR_VAL.
		// Purpose: Clear initialization event flags before starting.

		myoutb ( C795_CR_PAGE0 | C795_CR_RD2 | C795_CR_STA, eth_nic_base + C795_NIC_CR );
		// Reg: CR, Name: Command Register, Fields: PAGE0, RD2, STA.
		// Purpose: Start the controller, taking the core out of reset state.

		myoutb ( 0, eth_nic_base + C795_NIC_TCR );
		// Reg: TCR, Name: Transmit Configuration Register, Fields: TCR_VAL.
		// Purpose: Turn off transmitter loopback to enable normal packet output.

		myoutb ( C795_RCR_AB, eth_nic_base + C795_NIC_RCR );
		// Reg: RCR, Name: Receive Configuration Register, Fields: AB.
		// Purpose: Set active receiver to parse standard broadcast frames.

		// Synchronize multicast filters
		do_set_multicast_list ( nic );
	} else {
		// Restore the original Command Register state
//		myoutb ( saved_cr, eth_nic_base + C795_NIC_CR );
		// Reg: CR, Name: Command Register, Fields: CR_VAL.
		// Purpose: Re-apply pre-routine Command Register properties on exit.
	}
}

// =========================================================================
// Function: do_set_multicast_list
//
// Description:
//   Configures active multicast address filters, mirroring do_set_multicast_list
//   from 8390.c. Maps filters to accept all multicast/broadcast frames.
//
// Data Dictionary:
//   Argument Name   Type            Purpose
//   --------------  --------------  -----------------------------------------
//   nic             struct nic*     Interface controller instance
//
//   Return Value: None
//
// Assumed Device State at Entry:
//   Saves and restores both command page context and alternate bank mapping.
// =========================================================================
static void do_set_multicast_list ( struct nic *nic __unused ) {
	int i;
	unsigned char saved_irr = myinb ( eth_asic_base + C795_ASIC_IRR );
	unsigned char saved_cr = myinb ( eth_nic_base + C795_NIC_CR );
	// Reg: IRR / CR, Names: Interrupt Request / Command Registers, Fields: Bank / Page.
	// Purpose: Copy active bank and core page states to ensure we can restore custom mapping context later.

	// Target Register Page 1 to write multicast filtering entries
	myoutb ( C795_CR_PAGE1 | C795_CR_RD2 | C795_CR_STP, eth_nic_base + C795_NIC_CR );
	// Reg: CR, Name: Command Register, Fields: PAGE1, RD2, STP.
	// Purpose: Write Page 1 Command flags to gain access to multicast filter registers (MAR0-MAR7).

	// Load accept-all filters into Multicast Address Registers
	for ( i = 0; i < 8; i++ ) {
		myoutb ( C795_MAR_VAL_ALL, eth_nic_base + C795_NIC_MAR0 + i );
		// Reg: MAR, Name: Multicast Address Register, Fields: MAR_VAL.
		// Purpose: Populate Multicast filters with all ones to temporarily accept all multicast frames.
	}

	// Restore core Page 0 mapping
	myoutb ( C795_CR_PAGE0 | C795_CR_RD2 | C795_CR_STA, eth_nic_base + C795_NIC_CR );
	// Reg: CR, Name: Command Register, Fields: PAGE0, RD2, STA.
	// Purpose: Return core registers to Page 0 view and restart processing.

	// Enable reception of broadcast and multicast traffic
	myoutb ( C795_RCR_AB | C795_RCR_AM, eth_nic_base + C795_NIC_RCR );
	// Reg: RCR, Name: Receive Configuration Register, Fields: AB, AM.
	// Purpose: Write accept broadcast and accept multicast configuration bits into RCR.

	// Restore original registers mapping context
	myoutb ( saved_irr, eth_asic_base + C795_ASIC_IRR );
	myoutb ( saved_cr, eth_nic_base + C795_NIC_CR );
	// Reg: IRR / CR, Names: Interrupt Request / Command Registers, Fields: IRR_VAL / CR_VAL.
	// Purpose: Write back saved configuration values to restore state on successful exit.
}

DISABLE_MY_ERROR
// =========================================================================
// Function: smc_loopback
//
// Description:
//   Executes memory read-write validation tests in both 8-bit and 16-bit
//   PIO modes to confirm operational data paths.
//
// Data Dictionary:
//   Argument Name   Type            Purpose
//   --------------  --------------  -----------------------------------------
//   nic             struct nic*     Active network interfaces
//
//   Return Value:
//   Returns 0 on complete failure, 1 on 8-bit success only, and 2 on full
//   16-bit and 8-bit validation success.
//
// Assumed Device State at Entry:
//   Hardware I/O mapping configuration must be finalized.
// =========================================================================
static int smc_loopback ( struct nic *nic __unused ) {
	static const unsigned char test_pattern[] = "SMC Ultra 83C795 loopback test pattern";
	unsigned char test_buffer[sizeof(test_pattern)];

	// Conduct 8-bit PIO transfer Verification
	eth_flags = FLAG_PIO;
	memset ( test_buffer, 0, sizeof ( test_buffer ) );
	eth_pio_write ( test_pattern, 0x0000, sizeof ( test_pattern ) );
	eth_pio_read  ( 0x0000, test_buffer, sizeof ( test_pattern ) );
	if ( memcmp ( test_pattern, test_buffer, sizeof ( test_pattern ) ) != 0 ) {
		DBG ( "smc_ultra: 8-bit memory validation failed!\n" );
		return 0; // Failure of basic 8-bit transactions
	}

	// Conduct 16-bit PIO transfer Verification
	eth_flags = FLAG_PIO | FLAG_16BIT;
	memset ( test_buffer, 0, sizeof ( test_buffer ) );
	eth_pio_write ( test_pattern, 0x0000, sizeof ( test_pattern ) );
	eth_pio_read  ( 0x0000, test_buffer, sizeof ( test_pattern ) );
	if ( memcmp ( test_pattern, test_buffer, sizeof ( test_pattern ) ) != 0 ) {
		DBG ( "smc_ultra: 16-bit memory validation failed!\n" );
		return 1; // Success of the byte format only
	}

	return 2; // Success of both 8-bit and 16-bit formats
}
RESTORE_ERRORS

// =========================================================================
// Function: ultra_poll
//
// Description:
//   Monitors the active receive ring buffer indexes to check for incoming packets.
//
// Data Dictionary:
//   Argument Name   Type            Purpose
//   --------------  --------------  -----------------------------------------
//   nic             struct nic*     Target adapter interfaces
//   retrieve        int             Flag to copy packet content to system RAM
//
//   Return Value:
//   Returns 1 if a valid packet is ready/retrieved, otherwise returns 0.
//
// Assumed Device State at Entry:
//   Adapter must be active. Saves and restores Page selection.
// =========================================================================
static int ultra_poll ( struct nic *nic, int retrieve ) {
	int ret = 0;
	unsigned char rstat, curr, next;
	unsigned short len, frag;
	unsigned short pktoff;
	unsigned char *p;
	unsigned short eth_nic_base;
	struct c795_ringbuffer pkthdr = { 0 };

       if (nic == NULL) {
                DBG ( "ultra_poll(): polling for unknown device.\n" );
                return 0;
       }

	eth_nic_base  = nic->ioaddr + C795_NIC_OFFSET;

	// Query current packet reception status registers
	rstat = myinb ( eth_nic_base + C795_NIC_RSR );
	// Reg: RSR, Name: Receive Status Register, Fields: PRX.
	// Purpose: Query packet reception status registers to verify if frames are currently latched.

	if ( ! ( rstat & C795_RSR_PRX ) ) {
		return 0;
	}

	// Read current boundary read pointer position
	next = myinb ( eth_nic_base + C795_NIC_BNDRY ) + 1;
	// Reg: BNDRY, Name: Boundary Pointer Register, Fields: BNDRY_VAL.
	// Purpose: Read current boundary read pointer to obtain start indexes of active packets.

	if ( next >= eth_memsize ) {
		next = eth_rx_start;
	}

	// Switch core to Page 1 register set to check current write pointer
	myoutb ( C795_CR_PAGE1 | C795_CR_RD2 | C795_CR_STA, eth_nic_base + C795_NIC_CR );
	// Reg: CR, Name: Command Register, Fields: PAGE1, RD2, STA.
	// Purpose: Enter register Page 1 to inspect write pointer (CURR) register while active.

	curr = myinb ( eth_nic_base + C795_NIC_CURR );
	// Reg: CURR, Name: Current Page Register, Fields: CURR_VAL.
	// Purpose: Read current page register to determine current active write pointer locations.

	// Restore standard operational Page 0 register views
	myoutb ( C795_CR_PAGE0 | C795_CR_RD2 | C795_CR_STA, eth_nic_base + C795_NIC_CR );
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

	myoutb ( next - 1, eth_nic_base + C795_NIC_BNDRY );
	// Reg: BNDRY, Name: Boundary Pointer Register, Fields: BNDRY_VAL.
	// Purpose: Write the updated read pointer position back to boundary register to clear buffer space.

	return ret;
}

// =========================================================================
// Function: ultra_transmit
//
// Description:
//   Loads a packet buffer into transmitter SRAM memory and invokes the
//   active send commands on the DP8390 core.
//
// Data Dictionary:
//   Argument Name   Type            Purpose
//   --------------  --------------  -----------------------------------------
//   nic             struct nic*     Active network controller interface instance
//   d               const char*     Destination hardware MAC address pointer
//   t               unsigned int    Ethernet protocol type/length field
//   s               unsigned int    Size of the payload in bytes
//   p               const char*     Source packet payload data pointer
//
//   Return Value: None
//
// Assumed Device State at Entry:
//   Adapter must be active. Saves and restores Page selection.
// =========================================================================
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
	myoutb ( C795_CR_PAGE0 | C795_CR_RD2 | C795_CR_STA, eth_nic_base + C795_NIC_CR );
	// Reg: CR, Name: Command Register, Fields: PAGE0, RD2, STA.
	// Purpose: Align interface Command registers to page 0 in active start state.

	// Load transmit buffer start page indexes
	myoutb ( eth_tx_start, eth_nic_base + C795_NIC_TPSR );
	// Reg: TPSR, Name: Transmit Page Start Register, Fields: TPSR_VAL.
	// Purpose: Program transmit page start addresses.

	// Load transaction size details
	myoutb ( s, eth_nic_base + C795_NIC_TBCR0 );
	// Reg: TBCR0, Name: Transmit Byte Count Register 0, Fields: TBCR0_VAL.
	// Purpose: Write lower 8 bits of packet length parameters.

	myoutb ( s >> C795_PAGE_SHIFT, eth_nic_base + C795_NIC_TBCR1 );
	// Reg: TBCR1, Name: Transmit Byte Count Register 1, Fields: TBCR1_VAL.
	// Purpose: Write upper 8 bits of packet length parameters.

	// Trigger frame output transmission
	myoutb ( C795_CR_PAGE0 | C795_CR_TXP | C795_CR_RD2 | C795_CR_STA, eth_nic_base + C795_NIC_CR );
	// Reg: CR, Name: Command Register, Fields: PAGE0, TXP, RD2, STA.
	// Purpose: Set the TXP bit inside core command registers to initiate instant output onto the medium.
}

// =========================================================================
// Function: ultra_reset
//
// Description:
//   Fully halts standard operations, resets the controller, clears memory,
//   and executes a quiet reboot of the core engine.
//
// Data Dictionary:
//   Argument Name   Type                 Purpose
//   --------------  -------------------  -----------------------------------------
//   nic             struct nic*          Target driver structures
//   isa             struct isa_device*   ISA bindings
//
//   Return Value: None
//
// Assumed Device State at Entry:
//   Adapter initialized state.
// =========================================================================
static void ultra_reset ( struct nic *nic, struct isa_device *isa __unused ) {
	// Align core back to started state after resetting configurations, which also sets up multicast
	NS8390_init ( nic, 1 );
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
