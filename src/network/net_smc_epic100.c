/*
 * 86Box    A hypervisor and target IBM PC system emulator that enables
 *          the recreation and use of old computer hardware and software.
 *
 *          Emulation of the SMC EPIC/100 (83C170) Fast Ethernet PCI NIC.
 *          Found on the SMC EtherPower II 9432 card.
 *
 *          The page numbers below are those of the data sheet of the
 *          LAN83C171, SMSC, rev. 08/26/97.
 *
 *          Known gaps:
 *            - Receive lookahead (pp. 20-22): the HEADER bit of descriptors,
 *              NEXTFRAME, and the header copied interrupt and status. Such a
 *              descriptor is taken as a plain one. A frame that does not fit
 *              in its buffer waits for more descriptors, and all others wait
 *              behind it. ONECOPY in GENCTL, which leaves NEXTFRAME to the
 *              chip, is taken as on. None of the drivers tried uses this.
 *            - Early receive and transmit, with their thresholds and
 *              interrupts. SMC's driver for Windows for Workgroups 3.11 does
 *              turn early receive on (RXCON bit 7). A frame is always
 *              received as a whole here, as with that bit off.
 *            - Power-down, which the chip is in after a hard reset (p. 36),
 *              the ACPI registers, and Magic Packets. The chip always runs.
 *            - Transmission takes no time, and so never has an underrun. At
 *              most 256 frames are sent for each TXQUEUED. Frames of more
 *              than 1518 bytes are dropped, and have the status of one sent,
 *              as have those sent without a link.
 *            - The bits of INTSTAT for a copy in progress, that for a valid
 *              PRSTAT (23), and the reserved ones always read 0 (pp. 45-46), as
 *              each copy is over at once.
 *            - PRCDAR has the first descriptor that is in use. On the chip, it
 *              is the next one that the DMA will read (pp. 19 and 56).
 *            - PRFDAR, PTFDAR, PREEMPR and FPRSTR read 0. The unused bits of
 *              most other registers read back as written.
 *            - Monitor mode leaves no status in PRSTAT.
 *            - Frames from the network wait in 86Box's queue rather than in
 *              the chip, as up to 16 come at once. So they make no overflow,
 *              are not missed for lack of memory, and do not clear RBE.
 *              None has an error either. Only a frame that is looped back can
 *              have a wrong CRC, if the host made it (NOCRC), and none counts
 *              in ALICNT. Such a frame goes to the network as any other.
 *            - The network always runs at 100 Mbit/s, even if the PHY is set
 *              to 10. A negotiation is over at once, so the link does not go
 *              down for it. The bits of the PHY's registers 17 and 31 do
 *              nothing, but for the one that isolates it. The ThunderLAN mode
 *              of its interrupt, which SMC's drivers set, is no different from
 *              the usual one.
 *              MIICFG cannot drive the management lines by hand.
 *            - PCI bus errors, as of descriptors with a bad address, big
 *              endian mode, the boot ROM, and the registers for tests.
 *            - The CIS pointer in the PCI registers (28h) reads 0. It is
 *              70000100h in the data sheet (p. 66), and 107h in a dump of a
 *              card with revision 09h.
 *            - The EEPROM cannot be written, and EECTL's bit that connects its
 *              clock and data lines (p. 50) is ignored.
 *
 *          Assumptions:
 *            - The 83C170 is the same as the LAN83C171 in all that is here.
 *              No data sheet of it was at hand, but the drivers of NetBSD,
 *              FreeBSD and Linux for it agree with that of the LAN83C171.
 *            - Nothing is received from the network in the loopback modes.
 *            - The order of the bits in the multicast table is from the
 *              drivers of NetBSD and FreeBSD.
 *            - A frame that is shorter than the slot time in TXCON is a runt
 *              (p. 29). One with a wrong CRC has no error bit (p. 54), and here
 *              it does not count in CRCCNT or have an interrupt either.
 *            - A frame that does not fit in all buffers of a ring waits for
 *              others. The chip may write over the first ones.
 *            - Without the serial management interface in MIICFG, or while the
 *              PHY is in reset, MMCTL finds no PHY.
 *            - Padding, which can be anything on the chip (p. 15), is 0.
 *            - The loopback modes, and that of the PHY, work without a link,
 *              and the PHY's does not change its link bit.
 *            - The chip only gets frames back from a PHY that loops them back
 *              in full duplex mode, or if it asked for it by TXCON. A QS6612
 *              does so all of the time at 10 Mbit/s in half duplex [2, p. 27],
 *              and stations do not receive what they send there.
 *            - Without the bus, the queues keep what they have, and there are
 *              no interrupts for them. The data sheet only says that the chip
 *              does not ask for the bus then (p. 65).
 *            - The error counters can be written.
 *            - START_RX reads 0 in COMMAND, as it is over at once. One dump,
 *              and logs of Linux right after it was written, have it on.
 *            - A hard reset keeps the PCI base addresses, which the data sheet
 *              has as unknown then (p. 65), and the interrupt line.
 *            - The card does not answer its own bus cycles, so its registers
 *              ignore what it reads or writes there itself.
 *            - The PHY's interrupt pin is at GPIO2, as SMC's drivers need it.
 *              INTSTAT bit 15 stays on for as long as GPIO2 is low, even if
 *              it is acknowledged, and pins that nothing drives are high.
 *            - The PHY has an interrupt for what came before it was enabled,
 *              if its register 29 was not read since.
 *            - BMCR goes back to 100 Mbit/s once a link of 10 is lost. All
 *              dumps without a link have that, but none is of this case.
 *
 *          The card is an SMC9432TX, after two real ones [1] that agree in
 *          all of the EEPROM but the station address and the checksum. Their
 *          PHY is a QS6612, whose tables below are those of its data sheet [2].
 *          Where the cards differ from the data sheets, this follows them:
 *            - The checksum in the EEPROM makes 00h with the station address
 *              and the board ID, and register 4Ch has both in the order of
 *              the EEPROM. In the data sheet, the sum is FFh, and the order
 *              in 4Ch the other one (p. 53).
 *            - MIICFG bit 3 is 0. The data sheet has it tell of a PHY (p. 52),
 *              but FreeBSD takes it for the 10BASE-2 PHY of the SMC9432BTX.
 *            - TXCON has 3C00h on top of what was written.
 *            - Bit 15 of the subsystem ID is on. The data sheet has it as 0
 *              (p. 66).
 *            - There is no heartbeat (p. 55) in the status of frames sent.
 *            - BMCR is 3000h after a reset, not 1000h (table 21), and shows the
 *              speed that was negotiated, or 100 Mbit/s without a link, but
 *              not the duplex mode.
 *            - Bit 10 of the PHY's register 31 is on (table 20), and register
 *              28 (table 9) is not there.
 *          One has revision 06h, as in the data sheet and here, the other 08h.
 *          TXSTAT is 2003h on both after a frame, and 2003h, 4003h or 0003h on
 *          others. It is 0003h here, as the data sheet has bits 13 to 31 as
 *          unused (p. 55).
 *
 *          [1] Dumps by users of epic-diag, November 1998. More of the same PHY
 *              are from September 1998 to November 2001, and the PCI status
 *              from November 1999: https://beowulf.org/pipermail/epic/
 *          [2] Quality Semiconductor, QS6612 preliminary data sheet,
 *              MDSN-00002-01, July 31, 1998.
 *
 * Authors: Plamen Dossev
 *
 *          Copyright 2025 Plamen Dossev.
 */

#include <stdbool.h>
#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define HAVE_STDARG_H
#include <86box/86box.h>
#include <86box/timer.h>
#include <86box/device.h>
#include <86box/io.h>
#include <86box/mem.h>
#include <86box/dma.h>
#include <86box/pci.h>
#include <86box/random.h>
#include <86box/thread.h>
#include <86box/network.h>
#include <86box/plat_unused.h>

/* PCI IDs */
#define EPIC_VENDOR_ID   0x10B8
#define EPIC_DEVICE_ID   0x0005  /* 83C170 EPIC/100 */

/* Register offsets */
#define REG_COMMAND      0x00
#define REG_INTSTAT      0x04
#define REG_INTMASK      0x08
#define REG_GENCTL       0x0C
#define REG_NVCTL        0x10
#define REG_EECTL        0x14
#define REG_PCIBRSTCNT   0x18
#define REG_TEST1        0x1C
#define REG_CRCCNT       0x20
#define REG_ALICNT       0x24
#define REG_MPCNT        0x28
#define REG_MIICTRL      0x30
#define REG_MIIDATA      0x34
#define REG_MIICFG       0x38
#define REG_IPG          0x3C
#define REG_LAN0         0x40
#define REG_LAN1         0x44
#define REG_LAN2         0x48
#define REG_IDCHK        0x4C
#define REG_MC0          0x50
#define REG_MC1          0x54
#define REG_MC2          0x58
#define REG_MC3          0x5C
#define REG_RXCON        0x60
#define REG_TXCON        0x70
#define REG_TXSTAT       0x74
#define REG_TXTEST       0x7C
#define REG_PRCDAR       0x84
#define REG_RXSTAT       0xA4
#define REG_EARLYRX      0xB0
#define REG_PTCDAR       0xC4
#define REG_TXTHRESH     0xDC

/* Command register bits */
#define CMD_STOP_RX      0x01
#define CMD_START_RX     0x02
#define CMD_TXQUEUED     0x04
#define CMD_RXQUEUED     0x08
#define CMD_STOP_TDMA    0x20
#define CMD_STOP_RDMA    0x40
#define CMD_TXUGO        0x80

/* Interrupt status bits */
#define INT_RX_DONE      0x0001
#define INT_RX_HEADER    0x0002
#define INT_RX_FULL      0x0004 /* receive queue empty */
#define INT_RX_OVERFLOW  0x0008
#define INT_RX_ERROR     0x0010
#define INT_TX_DONE      0x0020
#define INT_TX_CHAIN     0x0040 /* transmit chain complete */
#define INT_TX_EMPTY     0x0080
#define INT_TX_UNDERRUN  0x0100
#define INT_CNT_FULL     0x0200
#define INT_RX_EARLY     0x0400
#define INT_RX_STARTED   0x0800
#define INT_PCI_ERR      0x1000
#define INT_PHY_EVENT    0x8000 /* GPIO2 is low */
#define INT_SUMMARY      0x010000
#define INT_RX_IDLE      0x020000
#define INT_TX_IDLE      0x040000
#define INT_RX_NONE      0x200000 /* no frame waits in the chip */
#define INT_SOURCES      0x00FFFF /* the others only tell the state */

/* GENCTL bits */
#define GENCTL_SOFT_RESET       0x0001
#define GENCTL_INT_ENABLE       0x0002
#define GENCTL_SOFT_INT         0x0004
#define GENCTL_POWER_DOWN       0x0008
#define GENCTL_ONECOPY          0x0010
#define GENCTL_BIG_ENDIAN       0x0020
#define GENCTL_RX_DMA_PRI       0x0040
#define GENCTL_TX_DMA_PRI       0x0080
#define GENCTL_RX_FIFO_THRESH   0x0300
#define GENCTL_MEM_READ_MULT    0x0400
#define GENCTL_MEM_READ_LINE    0x0800
#define GENCTL_SOFT             0x3000 /* for the driver's use */
#define GENCTL_RESET_PHY        0x4000
#define GENCTL_RESET            0x0100 /* receive FIFO threshold of 64 bytes */

/* NVCTL bits */
#define NVCTL_EEPROM_ONLY       0x0003 /* memory map, and clock run supported */
#define NVCTL_GPIO1_OUT         0x0004 /* the card drives the pin */
#define NVCTL_GPIO2_OUT         0x0008
#define NVCTL_GPIO1             0x0010 /* its level */
#define NVCTL_GPIO2             0x0020

/* RXCON bits */
#define RXCON_SAVE_ERRORED     0x01
#define RXCON_SAVE_RUNT        0x02
#define RXCON_ACCEPT_BROADCAST 0x04
#define RXCON_ACCEPT_MULTICAST 0x08
#define RXCON_INVERSE_ADDR     0x10
#define RXCON_PROMISCUOUS      0x20
#define RXCON_MONITOR          0x40
#define RXCON_EARLY_RX         0x80

/* TXCON bits */
#define TXCON_SLOT_TIME        0xF8 /* in units of 32 bit times, less one */
#define TXCON_MODE             0x06
#define TXCON_LOOP_INTERNAL    0x02
#define TXCON_LOOP_EXTERNAL    0x04
#define TXCON_FULL_DUPLEX      0x06
#define TXCON_RESET            0x78 /* slot time of 512 bit times */
#define TXCON_UNKNOWN          0x3C00 /* always on on real cards */

/* MIICFG and IPG after a reset */
#define MIICFG_SERIAL_MGMT     0x0010 /* serial management interface on */
#define MIICFG_RESET           MIICFG_SERIAL_MGMT
#define MIICFG_PHY_PRESENT     0x0008 /* read-only, and off on real cards */
#define MIICFG_694_LINK        0x0004 /* read-only, and on there */
#define IPG_RESET              0x3C60 /* 60 and 96 bit times */

/* EARLYRX after a reset */
#define EARLYRX_RESET          0x03FC

/* EECTL bits */
#define EE_ENABLE       0x01
#define EE_CS           0x02
#define EE_CLK          0x04
#define EE_DATA_WRITE   0x08
#define EE_DATA_READ    0x10
#define EE_READY        0x20
#define EE_SIZE_64      0x40 /* 16 or 64 words, so 6 address bits */

/* MII operations */
#define MII_READOP    1
#define MII_WRITEOP   2
#define MII_RESPONDER 8 /* a PHY answered the read */

/* Descriptor status */
#define DESC_OWN          0x8000 /* the card's */

/* Descriptor control */
#define DESC_FRAGLIST     0x00010000 /* the buffer is a list of fragments */
#define DESC_LFFORM       0x00020000 /* with their lengths first */
#define DESC_TX_IAF       0x00040000 /* interrupt after the frame */
#define DESC_TX_NOCRC     0x00080000 /* the frame has its own CRC */
#define DESC_TX_LAST      0x00100000 /* last of the frame */

/* Receive descriptor status */
#define RXST_FRAGLIST_ERR 0x2000
#define RXST_VALID        0x1000
#define RXST_BROADCAST    0x0020
#define RXST_MULTICAST    0x0010
#define RXST_CRC_ERR      0x0004
#define RXST_INTACT       0x0001

/* Transmit descriptor status */
#define TXST_NONDEFERRED  0x0002
#define TXST_SENT         0x0001

/* Descriptors and fragments to follow at most, in case they make a loop */
#define EPIC_MAX_DESCS    0x10000 /* a frame can have as many bytes */
#define EPIC_MAX_FRAGS    63
#define EPIC_MAX_FRAMES   256

/* The least there is on a wire, without the CRC */
#define EPIC_MIN_FRAME    60

/* The CRC, and the shortest frame that can have it and an address */
#define EPIC_CRC_SIZE     4
#define EPIC_CRC_GOOD     0x2144DF1C /* of a frame with its CRC (p. 29: C704DD7Bh) */
#define EPIC_MIN_RUNT     10

/* The longest frame that the network takes, and its CRC */
#define EPIC_WIRE_FRAME   (NET_MAX_FRAME + EPIC_CRC_SIZE)

/* How long the EEPROM is not ready after a write of EECTL, in microseconds:
   1.28 to 2.56 on the chip */
#define EPIC_EE_DELAY     2

/* The chip's receive memory */
#define EPIC_RX_MEMORY    4608

/* The error counters stop at one, and have an interrupt at the other. */
#define EPIC_COUNT_MAX    255
#define EPIC_COUNT_FULL   192

/* The bit of the PCI command register that lets the card use the bus */
#define EPIC_PCI_MASTER   0x04

/* MII PHY registers */
#define MII_BMCR     0x00
#define MII_BMSR     0x01
#define MII_PHYSID1  0x02
#define MII_PHYSID2  0x03
#define MII_ANAR     0x04
#define MII_ANLPAR   0x05
#define MII_ANER     0x06

/* The QS6612's own. All that are in neither list read as FFFFh. */
#define QS_16        0x10 /* not in the data sheet */
#define QS_MODE      0x11
#define QS_FACTORY   0x1B /* factory test */
#define QS_INTSRC    0x1D
#define QS_INTMASK   0x1E
#define QS_PHYCTL    0x1F

/* MII BMCR bits */
#define BMCR_FULLDUPLEX   0x0100
#define BMCR_ANRESTART    0x0200
#define BMCR_ISOLATE      0x0400
#define BMCR_POWERDOWN    0x0800
#define BMCR_ANENABLE     0x1000
#define BMCR_SPEED100     0x2000
#define BMCR_LOOPBACK     0x4000
#define BMCR_RESET        0x8000

/* MII BMSR bits */
#define BMSR_EXTENDED     0x0001 /* has more than the first two registers */
#define BMSR_LSTATUS      0x0004
#define BMSR_ANEGCAPABLE  0x0008
#define BMSR_ANEGCOMPLETE 0x0020
#define BMSR_10HALF       0x0800
#define BMSR_10FULL       0x1000
#define BMSR_100HALF      0x2000
#define BMSR_100FULL      0x4000

/* MII ANAR and ANLPAR bits */
#define ANAR_8023         0x0001
#define ANAR_10HALF       0x0020
#define ANAR_10FULL       0x0040
#define ANAR_100HALF      0x0080
#define ANAR_100FULL      0x0100
#define ANAR_ACK          0x4000
#define ANAR_ALL          (ANAR_10HALF | ANAR_10FULL | ANAR_100HALF | ANAR_100FULL)

/* MII ANER bits */
#define ANER_PARTNER      0x0001 /* the partner negotiates too */
#define ANER_PAGE         0x0002 /* got its page, until this is read */

/* QS6612 interrupt sources */
#define QS_INT_PAGE       0x0002 /* ANER_PAGE */
#define QS_INT_ACK        0x0008 /* the partner's ANAR_ACK */
#define QS_INT_LINK_DOWN  0x0010 /* not BMSR_LSTATUS */
#define QS_INT_ANEG       0x0040 /* BMSR_ANEGCOMPLETE */
#define QS_INT_ALL        0x007F

/* QS6612 PHY control bits */
#define QS_PHYCTL_RESET   0x0DC0
#define QS_PHYCTL_ISOLATE 0x0020
#define QS_PHYCTL_MODE    0x001C
#define QS_PHYCTL_ANEG    0x1000 /* BMSR_ANEGCOMPLETE */

/* The modes there are, or 0 for none */
#define QS_MODE_10HALF    0x0004
#define QS_MODE_100HALF   0x0008
#define QS_MODE_10FULL    0x0014
#define QS_MODE_100FULL   0x0018
#define QS_MODE_ISOLATED  0x001C

#define EPIC_IO_SIZE  256
#define EPIC_MEM_SIZE 4096 /* of which only the first 256 bytes are used */

typedef struct epic100_t {
    /* PCI */
    uint8_t  pci_conf[256];
    uint8_t  pci_slot;
    uint8_t  irq_state;
    bar_t    pci_bar[2];    /* BAR0=I/O, BAR1=MMIO */
    uint32_t io_base;
    uint32_t mmio_base;
    mem_mapping_t mmio_mapping;

    /* Registers */
    uint32_t intstat;
    uint32_t intmask;
    uint32_t genctl;
    uint32_t nvctl;
    uint32_t eectl;
    uint32_t pci_burst_cnt;
    uint32_t crccnt;
    uint32_t alicnt;
    uint32_t mpcnt;
    uint32_t miictrl;
    uint32_t miidata;
    uint32_t miicfg;
    uint32_t rxcon;
    uint32_t txcon;
    uint32_t txstat;
    uint32_t rxstat;
    uint32_t prcdar;
    uint32_t ptcdar;
    uint32_t txthresh;
    uint32_t earlyrx;
    uint32_t ipg;
    uint32_t txtest;

    /* MAC address and multicast */
    uint16_t lan[3];
    uint16_t idchk;
    uint32_t mc[4];

    /* State */
    int  rx_active;
    int  rx_queued;
    bool tx_queued; /* only stays set without the bus */
    bool in_dma; /* the card is on the bus itself */

    /* The first descriptor of a frame that waits for its other ones */
    uint32_t tx_first;

    /* Frames looped back that wait for descriptors, one after the other. The
       length of each is before it, and takes the place of its CRC. */
    uint32_t held; /* bytes used */
    uint32_t held_frames;
    uint32_t held_status[EPIC_RX_MEMORY / EPIC_MIN_RUNT];
    uint8_t  held_buf[EPIC_RX_MEMORY];

    /* MII PHY */
    uint16_t mii_regs[32];
    uint8_t  mii_sources; /* of interrupts, when last looked at */
    uint8_t  mii_events;  /* those that came since QS_INTSRC was read */
    bool     mii_link;
    bool     net_link_up;

    /* EEPROM (simple 93C46: 64 x 16-bit words) */
    uint16_t ee_words[64];
    uint8_t  ee_cs_prev;
    uint8_t  ee_clk_prev;
    uint8_t  ee_do;       /* current DO output */
    uint8_t  ee_state;    /* 0=idle, 1=cmd, 2=data out */
    uint32_t ee_cmd;      /* accumulated command bits */
    uint16_t ee_data;     /* shift register for data output */
    int      ee_bits;     /* bits received/remaining */
    uint64_t ee_written;  /* when EECTL was */

    /* Network */
    netcard_t *nic;
} epic100_t;

/* What the EEPROM of the SMC9432TX has after the station address and the
   checksum [1]. */
static const uint16_t epic100_eeprom[64] = {
    [0x04] = 0x001D, /* NVCTL */
    [0x05] = 0x1C08, /* PCI maximum latency and minimum grant */
    [0x06] = EPIC_VENDOR_ID,
    [0x07] = 0xA011, /* subsystem ID */

    /* The name, "SMC9432TX   " */
    [0x2C] = 0x4D53,
    [0x2D] = 0x3943,
    [0x2E] = 0x3334,
    [0x2F] = 0x5432,
    [0x30] = 0x2058,
    [0x31] = 0x2020,

    /* SMC's drivers read this one and the next, but for what is unknown. */
    [0x34] = 0x0280,

    /* Unknown, and only copied */
    [0x20] = 0x0010,
    [0x22] = 0x1980,
    [0x23] = 0x2100,
    [0x26] = 0x0003,
    [0x28] = 0x0701
};

static void epic100_update_irq(epic100_t *dev);
static void epic100_tx_process(epic100_t *dev);
static void epic100_loopback(epic100_t *dev, const uint8_t *buf, uint32_t len);

/* --- Simple 93C46 EEPROM (DO=0 when idle) --- */

static void
epic100_eeprom_write(epic100_t *dev, uint8_t val)
{
    int cs  = (val & EE_CS) ? 1 : 0;
    int clk = (val & EE_CLK) ? 1 : 0;
    int di  = (val & EE_DATA_WRITE) ? 1 : 0;

    /* CS rising edge: reset to idle */
    if (cs && !dev->ee_cs_prev) {
        dev->ee_state = 0;
        dev->ee_bits  = 0;
        dev->ee_cmd   = 0;
        dev->ee_do    = 0;
    }
    dev->ee_cs_prev = cs;

    if (!cs) {
        dev->ee_do = 0;
        dev->ee_clk_prev = clk;
        return;
    }

    /* CLK rising edge */
    if (clk && !dev->ee_clk_prev) {
        switch (dev->ee_state) {
            case 0: /* Wait for start bit (DI=1) */
                if (di) {
                    dev->ee_state = 1;
                    dev->ee_cmd   = 0;
                    dev->ee_bits  = 0;
                }
                break;

            case 1: /* Receiving command + address (93C46: 2-bit cmd + 6-bit addr) */
                dev->ee_cmd = (dev->ee_cmd << 1) | di;
                dev->ee_bits++;
                if (dev->ee_bits >= 8) {
                    int cmd  = (dev->ee_cmd >> 6) & 0x3;
                    int addr = dev->ee_cmd & 0x3F;
                    if (cmd == 2) { /* READ command */
                        dev->ee_data = dev->ee_words[addr];
                        dev->ee_bits = 16;
                        dev->ee_state = 2;
                        dev->ee_do = 0; /* leading zero before data */
                    } else {
                        dev->ee_state = 0;
                    }
                }
                break;

            case 2: /* Shifting out data bits */
                if (dev->ee_bits > 0) {
                    dev->ee_do = (dev->ee_data >> 15) & 1;
                    dev->ee_data <<= 1;
                    dev->ee_bits--;
                } else {
                    dev->ee_do = 0;
                    dev->ee_state = 0;
                }
                break;
        }
    }
    dev->ee_clk_prev = clk;
}

/* --- Interrupt handling --- */

/* GPIO2 has the PHY's interrupt, unless the card drives it itself. That is so
   after a hard reset, and it drives it low. */
static bool
epic100_gpio2_low(const epic100_t *dev)
{
    if (dev->nvctl & NVCTL_GPIO2_OUT)
        return !(dev->nvctl & NVCTL_GPIO2);
    return !!(dev->mii_events & dev->mii_regs[QS_INTMASK] & QS_INT_ALL);
}

static void
epic100_update_irq(epic100_t *dev)
{
    bool active;

    if (epic100_gpio2_low(dev))
        dev->intstat |= INT_PHY_EVENT;

    /* INTMASK: bit=1 means interrupt ENABLED (not masked) */
    active = dev->intstat & dev->intmask & INT_SOURCES;

    if ((active && (dev->genctl & GENCTL_INT_ENABLE)) || (dev->genctl & GENCTL_SOFT_INT)) {
        if (!dev->irq_state)
            pci_set_irq(dev->pci_slot, PCI_INTA, &dev->irq_state);
    } else {
        if (dev->irq_state)
            pci_clear_irq(dev->pci_slot, PCI_INTA, &dev->irq_state);
    }
}

static uint32_t
epic100_intstat(const epic100_t *dev)
{
    uint32_t ret = dev->intstat;

    /* Frames are sent at once, and only those looped back wait in the chip. */
    if (!dev->tx_first && !dev->tx_queued)
        ret |= INT_TX_IDLE;
    if (!dev->held)
        ret |= INT_RX_NONE;
    if (dev->intstat & dev->intmask & INT_SOURCES)
        ret |= INT_SUMMARY;
    if (!dev->rx_active && !dev->rx_queued)
        ret |= INT_RX_IDLE;

    return ret;
}

/* --- MII PHY --- */

/* The mode the PHY runs in, for its register 31. The network can do all. */
static uint16_t
epic100_mii_mode(const epic100_t *dev)
{
    uint16_t bmcr = dev->mii_regs[MII_BMCR];
    uint16_t anar = dev->mii_regs[MII_ANAR];

    if (dev->genctl & GENCTL_RESET_PHY)
        return 0;
    if ((bmcr & BMCR_ISOLATE) || (dev->mii_regs[QS_PHYCTL] & QS_PHYCTL_ISOLATE))
        return (bmcr & BMCR_ANENABLE) ? 0 : QS_MODE_ISOLATED;
    if (!dev->net_link_up || (bmcr & BMCR_POWERDOWN))
        return 0;

    if (bmcr & BMCR_ANENABLE) {
        if (anar & ANAR_100FULL)
            return QS_MODE_100FULL;
        if (anar & ANAR_100HALF)
            return QS_MODE_100HALF;
        if (anar & ANAR_10FULL)
            return QS_MODE_10FULL;
        return (anar & ANAR_10HALF) ? QS_MODE_10HALF : 0;
    }
    if (bmcr & BMCR_SPEED100)
        return (bmcr & BMCR_FULLDUPLEX) ? QS_MODE_100FULL : QS_MODE_100HALF;
    return (bmcr & BMCR_FULLDUPLEX) ? QS_MODE_10FULL : QS_MODE_10HALF;
}

/* The sources are copies of bits in other registers. Each makes an interrupt
   when it comes on. The others there are for faults, and never do. */
static uint16_t
epic100_mii_sources(epic100_t *dev)
{
    uint16_t ret = 0;

    if (dev->mii_regs[MII_BMSR] & BMSR_ANEGCOMPLETE)
        ret |= QS_INT_ANEG;
    if (!(dev->mii_regs[MII_BMSR] & BMSR_LSTATUS))
        ret |= QS_INT_LINK_DOWN;
    if (dev->mii_regs[MII_ANLPAR] & ANAR_ACK)
        ret |= QS_INT_ACK;
    if (dev->mii_regs[MII_ANER] & ANER_PAGE)
        ret |= QS_INT_PAGE;

    dev->mii_events |= ret & ~dev->mii_sources;
    dev->mii_sources = ret;

    return ret;
}

/* Follow the network's link and what is set. A link that was lost shows as
   down until BMSR is read, even if it is up again by then. The partner tells
   what it can do even if that leaves no mode in common. */
static void
epic100_mii_update(epic100_t *dev)
{
    uint16_t *regs = dev->mii_regs;
    uint16_t  mode = epic100_mii_mode(dev);
    bool      aneg = !!(regs[MII_BMCR] & BMCR_ANENABLE);
    bool      off  = (regs[MII_BMCR] & (BMCR_POWERDOWN | BMCR_ISOLATE)) ||
                     (regs[QS_PHYCTL] & QS_PHYCTL_ISOLATE);

    dev->mii_link = mode && (mode != QS_MODE_ISOLATED);
    regs[QS_PHYCTL] = (regs[QS_PHYCTL] & ~(QS_PHYCTL_MODE | QS_PHYCTL_ANEG)) | mode;

    if (!dev->mii_link)
        regs[MII_BMSR] &= ~BMSR_LSTATUS;
    if (aneg && dev->net_link_up && !off) {
        if (!(regs[MII_ANER] & ANER_PARTNER))
            regs[MII_ANER] = ANER_PARTNER | ANER_PAGE;
        regs[MII_ANLPAR] = ANAR_ACK | ANAR_ALL | ANAR_8023;
    } else {
        regs[MII_ANLPAR] = ANAR_8023;
        regs[MII_ANER]   = 0;
    }
    if (aneg && dev->mii_link) {
        regs[MII_BMSR] |= BMSR_ANEGCOMPLETE;
        regs[QS_PHYCTL] |= QS_PHYCTL_ANEG;
    } else
        regs[MII_BMSR] &= ~BMSR_ANEGCOMPLETE;
    if (aneg) {
        if ((mode == QS_MODE_10FULL) || (mode == QS_MODE_10HALF))
            regs[MII_BMCR] &= ~BMCR_SPEED100;
        else
            regs[MII_BMCR] |= BMCR_SPEED100;
    }
    epic100_mii_sources(dev);
}

static void
epic100_mii_reset(epic100_t *dev)
{
    memset(dev->mii_regs, 0xFF, sizeof(dev->mii_regs));
    dev->mii_regs[MII_BMCR]    = BMCR_ANENABLE | BMCR_SPEED100;
    dev->mii_regs[MII_BMSR]    = BMSR_EXTENDED | BMSR_LSTATUS | BMSR_ANEGCAPABLE |
                                  BMSR_10HALF | BMSR_10FULL |
                                  BMSR_100HALF | BMSR_100FULL;
    dev->mii_regs[MII_PHYSID1] = 0x0181; /* QS6612, revision 1 */
    dev->mii_regs[MII_PHYSID2] = 0x4401;
    dev->mii_regs[MII_ANAR]    = ANAR_ALL | ANAR_8023;
    dev->mii_regs[MII_ANER]    = 0;
    dev->mii_regs[QS_16]       = 0x0040;
    dev->mii_regs[QS_MODE]     = 0x0018; /* bits 3 to 7 have the PHY's address */
    dev->mii_regs[QS_FACTORY]  = 0x003E;
    dev->mii_regs[QS_INTMASK]  = 0x0000;
    dev->mii_regs[QS_PHYCTL]   = QS_PHYCTL_RESET;
    dev->mii_sources = 0;
    dev->mii_events  = 0;
    epic100_mii_update(dev);
}

static uint16_t
epic100_mii_read(epic100_t *dev, int reg)
{
    uint16_t ret = dev->mii_regs[reg];

    if (reg == QS_INTSRC) {
        ret = epic100_mii_sources(dev);
        dev->mii_events = 0;
    } else if ((reg == MII_BMSR) && dev->mii_link)
        dev->mii_regs[MII_BMSR] |= BMSR_LSTATUS;
    else if (reg == MII_ANER)
        dev->mii_regs[MII_ANER] &= ~ANER_PAGE;
    epic100_mii_sources(dev);

    return ret;
}

static void
epic100_mii_write(epic100_t *dev, int reg, uint16_t val)
{
    uint16_t mask; /* the bits that can be written */

    switch (reg) {
        case MII_BMCR:
            /* A reset and a negotiation are over at once. */
            if (val & BMCR_RESET) {
                epic100_mii_reset(dev);
                return;
            }
            if (val & BMCR_ANRESTART) {
                dev->mii_regs[MII_ANER] = 0;
                dev->mii_sources &= QS_INT_LINK_DOWN;
            }
            mask = 0x7DFF;
            break;
        case MII_PHYSID1:
        case MII_PHYSID2:
        case QS_FACTORY: /* SMC's DOS drivers write 003Ch */
            mask = 0xFFFF;
            break;
        case MII_ANAR:
            mask = 0x21FF;
            break;
        case QS_MODE:
            mask = 0x1907;
            break;
        case QS_INTMASK:
            mask = 0x807F;
            break;
        case QS_PHYCTL:
            mask = 0xAF63;
            break;
        default:
            return;
    }
    dev->mii_regs[reg] = (dev->mii_regs[reg] & ~mask) | (val & mask);
    if ((reg == MII_BMCR) || (reg == QS_PHYCTL))
        epic100_mii_update(dev);
}

static int
epic100_set_link_state(void *priv, uint32_t link_state)
{
    epic100_t *dev = (epic100_t *) priv;

    dev->net_link_up = !(link_state & NET_LINK_DOWN);
    epic100_mii_update(dev);
    epic100_update_irq(dev);

    return 0;
}

static void
epic100_mii_access(epic100_t *dev)
{
    int phy_id = (dev->miictrl >> 9) & 0x1F;
    int reg    = (dev->miictrl >> 4) & 0x1F;
    int op     = dev->miictrl & (MII_READOP | MII_WRITEOP);

    dev->miictrl &= ~(MII_READOP | MII_WRITEOP | MII_RESPONDER);

    /* Only PHY ID 3 is connected (common for EPIC/100), and not while it is
       in reset or without the serial management interface. With no answer, a
       read finds the data line pulled up. */
    bool there = (phy_id == 3) && !(dev->genctl & GENCTL_RESET_PHY) && (dev->miicfg & MIICFG_SERIAL_MGMT);

    if (op & MII_READOP) {
        dev->miidata = there ? epic100_mii_read(dev, reg) : 0xFFFF;
        if (there)
            dev->miictrl |= MII_RESPONDER;
    } else if ((op & MII_WRITEOP) && there)
        epic100_mii_write(dev, reg, dev->miidata);
    epic100_update_irq(dev);
}

/* --- Multicast hash --- */

/* The top 6 bits of the CRC, most significant bit first. */
static uint32_t
epic100_mcast_hash(const uint8_t *addr)
{
    uint32_t crc = 0xFFFFFFFF;

    for (int i = 0; i < 6; i++) {
        for (int bit = 0; bit < 8; bit++) {
            uint32_t carry = (crc >> 31) ^ ((addr[i] >> bit) & 1);

            crc <<= 1;
            if (carry)
                crc ^= 0x04C11DB7;
        }
    }
    return crc >> 26;
}

/* --- CRC --- */

/* That of a whole frame, least significant bit first */
static uint32_t
epic100_crc(const uint8_t *buf, uint32_t len)
{
    /* for 4 bits at a time */
    static const uint32_t table[16] = {
        0x00000000, 0x1DB71064, 0x3B6E20C8, 0x26D930AC, 0x76DC4190, 0x6B6B51F4, 0x4DB26158, 0x5005713C,
        0xEDB88320, 0xF00F9344, 0xD6D6A3E8, 0xCB61B38C, 0x9B64C2B0, 0x86D3D2D4, 0xA00AE278, 0xBDBDF21C
    };
    uint32_t crc = 0xFFFFFFFF;

    for (uint32_t i = 0; i < len; i++) {
        crc ^= buf[i];
        crc = (crc >> 4) ^ table[crc & 0x0F];
        crc = (crc >> 4) ^ table[crc & 0x0F];
    }
    return ~crc;
}

/* Pad a frame that is shorter than any on a wire, and add its CRC. Returns
   the length with both. */
static uint32_t
epic100_add_crc(uint8_t *buf, uint32_t len)
{
    uint32_t crc;

    if (len < EPIC_MIN_FRAME) {
        memset(buf + len, 0, EPIC_MIN_FRAME - len);
        len = EPIC_MIN_FRAME;
    }
    crc = epic100_crc(buf, len);
    for (int i = 0; i < EPIC_CRC_SIZE; i++)
        buf[len + i] = (crc >> (i * 8)) & 0xFF;
    return len + EPIC_CRC_SIZE;
}

/* --- DMA --- */

/* Without this, the chip does not ask for the bus, and all DMA waits. */
static bool
epic100_bus_master(const epic100_t *dev)
{
    return !!(dev->pci_conf[0x04] & EPIC_PCI_MASTER);
}

/* The memory that a descriptor points to can be the card's own registers.
   A card does not answer itself on the bus, so these ignore it then, and a
   copy cannot start another or reset the card. */
static void
epic100_dma_read(epic100_t *dev, uint32_t addr, void *buf, uint32_t len)
{
    dev->in_dma = true;
    dma_bm_read(addr, (uint8_t *) buf, len, 4);
    dev->in_dma = false;
}

static void
epic100_dma_write(epic100_t *dev, uint32_t addr, const void *buf, uint32_t len)
{
    dev->in_dma = true;
    dma_bm_write(addr, (const uint8_t *) buf, len, 4);
    dev->in_dma = false;
}

/* --- TX processing --- */

/* Read a part of a frame. What no network here can take is left out. */
static void
epic100_tx_read(epic100_t *dev, uint32_t addr, uint8_t *buf, uint32_t offset, uint32_t len)
{
    if (offset >= EPIC_WIRE_FRAME)
        return;
    if (len > (EPIC_WIRE_FRAME - offset))
        len = EPIC_WIRE_FRAME - offset;
    if (len)
        epic100_dma_read(dev, addr, buf + offset, len);
}

/* Read a frame from a list of fragments, and return how much there was. */
static uint32_t
epic100_tx_fraglist(epic100_t *dev, uint32_t list, uint32_t control, uint8_t *buf, uint32_t len)
{
    uint32_t offset = 0;
    uint32_t frags;

    epic100_dma_read(dev, list, &frags, 4);
    if (frags > EPIC_MAX_FRAGS)
        frags = EPIC_MAX_FRAGS;

    for (uint32_t i = 0; (i < frags) && (offset < len); i++) {
        uint32_t frag[2];
        uint32_t chunk;

        epic100_dma_read(dev, list + 4 + (i * 8), frag, 8);
        chunk = (control & DESC_LFFORM) ? frag[0] : frag[1];
        if (chunk > (len - offset))
            chunk = len - offset;
        epic100_tx_read(dev, (control & DESC_LFFORM) ? frag[1] : frag[0], buf, offset, chunk);
        offset += chunk;
    }

    return offset;
}

/* Read a transmit descriptor, and tell if it is the card's. */
static bool
epic100_tx_fetch(epic100_t *dev, uint32_t addr, uint32_t *desc)
{
    if (addr == 0)
        return false;

    epic100_dma_read(dev, addr, desc, 16);
    return !!(desc[0] & DESC_OWN);
}

static bool
epic100_loops_back(const epic100_t *dev)
{
    uint32_t mode = dev->txcon & TXCON_MODE;

    return (mode == TXCON_LOOP_INTERNAL) || (mode == TXCON_LOOP_EXTERNAL);
}

/* The PHY can send everything back as well. The chip only receives while it
   sends in full duplex mode. */
static bool
epic100_mii_loops_back(const epic100_t *dev)
{
    return ((dev->mii_regs[MII_BMCR] & (BMCR_LOOPBACK | BMCR_POWERDOWN | BMCR_ISOLATE)) == BMCR_LOOPBACK) &&
           !(dev->mii_regs[QS_PHYCTL] & QS_PHYCTL_ISOLATE);
}

static void
epic100_tx_process(epic100_t *dev)
{
    uint8_t buf[EPIC_WIRE_FRAME];

    if (!dev->tx_queued || !epic100_bus_master(dev))
        return;
    dev->tx_queued = false;

    /* Start again with a frame that had not all of its descriptors. */
    if (dev->tx_first != 0)
        dev->ptcdar = dev->tx_first;

    /* Send all frames there are. Each is in one list of fragments, or in
       the buffers of one or more descriptors. */
    for (int i = 0; i < EPIC_MAX_FRAMES; i++) {
        uint32_t first  = dev->ptcdar;
        uint32_t copied = 0;
        uint32_t len;
        uint32_t desc[4];
        uint32_t status;
        int      descs = 0;

        dev->tx_first = 0;
        if (!epic100_tx_fetch(dev, first, desc))
            break;
        status = desc[0] & 0xFFFF0000;
        len    = status >> 16;

        while (1) {
            descs++;
            dev->ptcdar = desc[3] & ~3;

            if (desc[2] & DESC_FRAGLIST) {
                copied = epic100_tx_fraglist(dev, desc[1] & ~3, desc[2], buf, len);
                break;
            } else {
                uint32_t chunk = desc[2] & 0xFFFF;

                if (chunk > (len - copied))
                    chunk = len - copied;
                epic100_tx_read(dev, desc[1], buf, copied, chunk);
                copied += chunk;
            }
            if ((copied >= len) || (desc[2] & DESC_TX_LAST))
                break;

            /* The next one can still be the host's. Wait for TXQUEUED then,
               and also in an endless chain without data. */
            if ((descs >= EPIC_MAX_DESCS) || !epic100_tx_fetch(dev, dev->ptcdar, desc)) {
                dev->tx_first = first;
                dev->intstat |= INT_TX_EMPTY;
                return;
            }
        }

        /* The chip sends the length asked for, whatever there was. */
        if ((copied < len) && (copied < sizeof(buf)))
            memset(buf + copied, 0, sizeof(buf) - copied);

        /* The chip pads a short frame and adds the CRC, or takes both as the
           host made them. */
        if (!(desc[2] & DESC_TX_NOCRC))
            len = ((len > 0) && (len <= NET_MAX_FRAME)) ? epic100_add_crc(buf, len) : 0;

        /* It can send up to 64 KB, but the network takes no such frames. It
           has no CRCs either. */
        if ((len > EPIC_CRC_SIZE) && (len <= sizeof(buf))) {
            if (epic100_loops_back(dev))
                epic100_loopback(dev, buf, len);
            else if (epic100_mii_loops_back(dev)) {
                if ((dev->txcon & TXCON_MODE) == TXCON_FULL_DUPLEX)
                    epic100_loopback(dev, buf, len);
            } else if (dev->mii_link)
                network_tx(dev->nic, buf, len - EPIC_CRC_SIZE);
        }

        dev->txstat = TXST_SENT | TXST_NONDEFERRED;
        status |= dev->txstat;
        epic100_dma_write(dev, first, &status, 4);

        if (desc[2] & DESC_TX_IAF)
            dev->intstat |= INT_TX_DONE;
    }

    dev->intstat |= INT_TX_CHAIN | INT_TX_EMPTY;
}

/* --- RX callback --- */

static bool
epic100_rx_filter(const epic100_t *dev, const uint8_t *buf)
{
    static const uint8_t broadcast[6] = { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };

    if (!(buf[0] & 0x01)) {
        bool ours = true;

        if (dev->rxcon & RXCON_PROMISCUOUS)
            return true;

        for (int i = 0; i < 6; i++)
            ours &= buf[i] == ((dev->lan[i >> 1] >> ((i & 1) * 8)) & 0xFF);
        return ours || (dev->rxcon & RXCON_INVERSE_ADDR);
    }

    if (!memcmp(buf, broadcast, 6) && (dev->rxcon & RXCON_ACCEPT_BROADCAST))
        return true;

    if (dev->rxcon & RXCON_ACCEPT_MULTICAST) {
        /* 16 bits of the table in each register */
        uint32_t hash = epic100_mcast_hash(buf);

        return (dev->mc[hash >> 4] >> (hash & 0x0F)) & 1;
    }

    return false;
}

/* Read the current receive descriptor. If it is the host's, the queue is
   empty, and stays so until the host sets RXQUEUED. */
static bool
epic100_rx_fetch(epic100_t *dev, uint32_t addr, uint32_t *desc)
{
    if (addr != 0) {
        epic100_dma_read(dev, addr, desc, 16);
        if (desc[0] & DESC_OWN)
            return true;
    }

    dev->rx_queued = 0;
    dev->intstat |= INT_RX_FULL;
    return false;
}

/* Copy a frame to a list of fragments, and return how much of it fit. */
static uint32_t
epic100_rx_fraglist(epic100_t *dev, uint32_t list, uint32_t control, const uint8_t *buf, uint32_t len)
{
    uint32_t offset = 0;
    uint32_t start  = control & 0xFFFF; /* where in the frame to start */
    uint32_t frags;

    if (start > len)
        start = len;
    buf += start;
    len -= start;

    epic100_dma_read(dev, list, &frags, 4);
    if (frags > EPIC_MAX_FRAGS)
        frags = EPIC_MAX_FRAGS;

    for (uint32_t i = 0; (i < frags) && (offset < len); i++) {
        uint32_t frag[2];
        uint32_t chunk;

        epic100_dma_read(dev, list + 4 + (i * 8), frag, 8);
        chunk = (control & DESC_LFFORM) ? frag[0] : frag[1];
        if (chunk > (len - offset))
            chunk = len - offset;
        if (chunk)
            epic100_dma_write(dev, (control & DESC_LFFORM) ? frag[1] : frag[0], buf + offset, chunk);
        offset += chunk;
    }

    return start + offset;
}

/* A frame that is shorter than the slot time is only received if RXCON has
   the bit for it. */
static bool
epic100_rx_runt(const epic100_t *dev, uint32_t len)
{
    return len < ((((dev->txcon & TXCON_SLOT_TIME) >> 3) + 1) * 4);
}

/* The status of a frame, without that of its CRC */
static uint32_t
epic100_rx_status(const epic100_t *dev, const uint8_t *buf, uint32_t len)
{
    static const uint8_t broadcast[6] = { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };
    uint32_t             ret          = RXST_VALID | (len << 16);

    if (buf[0] & 0x01)
        ret |= ((dev->rxcon & RXCON_ACCEPT_BROADCAST) && !memcmp(buf, broadcast, 6)) ? RXST_BROADCAST : RXST_MULTICAST;
    return ret;
}

/* Copy a frame to the host, with its CRC. The upper half of its status is the
   length. Returns 0 if there are not enough descriptors. */
static int
epic100_rx_copy(epic100_t *dev, const uint8_t *buf, uint32_t status)
{
    uint32_t first  = dev->prcdar;
    uint32_t next   = first;
    uint32_t copied = 0;
    uint32_t len    = status >> 16;
    uint32_t desc[4];

    if (!dev->rx_queued || !epic100_bus_master(dev))
        return 0;

    /* A frame goes to one list of fragments, or to the buffers of as many
       descriptors as it takes, with its status in the first. */
    for (int i = 0; copied < len; i++) {
        /* It waits if it does not fit in a whole ring, or in an endless chain
           without buffers. */
        if ((i >= EPIC_MAX_DESCS) || ((i > 0) && (next == first)))
            next = 0;
        if (!epic100_rx_fetch(dev, next, desc)) {
            epic100_update_irq(dev);
            return 0;
        }
        next = desc[3] & ~3;

        if (desc[2] & DESC_FRAGLIST) {
            copied = epic100_rx_fraglist(dev, desc[1] & ~3, desc[2], buf, len);
            if (copied < len)
                status |= RXST_FRAGLIST_ERR;
            break;
        } else {
            uint32_t chunk = desc[2] & 0xFFFF;

            if (chunk > (len - copied))
                chunk = len - copied;
            if (chunk)
                epic100_dma_write(dev, desc[1], buf + copied, chunk);
            copied += chunk;
        }
    }

    dev->rxstat = status;
    epic100_dma_write(dev, first, &dev->rxstat, 4);

    dev->prcdar = next;
    dev->intstat |= INT_RX_DONE;
    if (status & RXST_FRAGLIST_ERR)
        dev->rx_queued = 0;
    else
        epic100_rx_fetch(dev, next, desc);
    epic100_update_irq(dev);

    return 1;
}

/* Count a frame in one of the error counters. */
static void
epic100_count(epic100_t *dev, uint32_t *counter)
{
    if (*counter >= EPIC_COUNT_MAX)
        return;
    (*counter)++;
    if (*counter == EPIC_COUNT_FULL)
        dev->intstat |= INT_CNT_FULL;
}

/* Receive a frame that was sent in a loopback mode. The host can have made its
   CRC, which can be wrong then. */
static void
epic100_loopback(epic100_t *dev, const uint8_t *buf, uint32_t len)
{
    bool     runt = epic100_rx_runt(dev, len);
    uint32_t status;

    if ((len < EPIC_MIN_RUNT) || !dev->rx_active || !epic100_rx_filter(dev, buf))
        return;
    if (runt && !(dev->rxcon & RXCON_SAVE_RUNT))
        return;

    status = epic100_rx_status(dev, buf, len);
    if (epic100_crc(buf, len) == EPIC_CRC_GOOD)
        status |= RXST_INTACT;
    else {
        /* A runt does not have the bit for it (p. 54). */
        if (!runt) {
            status |= RXST_CRC_ERR;
            epic100_count(dev, &dev->crccnt);
            if (!(dev->rxcon & RXCON_MONITOR))
                dev->intstat |= INT_RX_ERROR;
        }
        if (!(dev->rxcon & RXCON_SAVE_ERRORED))
            return;
    }

    if (dev->rxcon & RXCON_MONITOR) {
        epic100_count(dev, &dev->mpcnt);
        return;
    }

    if (epic100_rx_copy(dev, buf, status))
        return;

    if (len <= (sizeof(dev->held_buf) - dev->held)) {
        memcpy(&dev->held_buf[dev->held], buf, len);
        dev->held_status[dev->held_frames++] = status;
        dev->held += len;
    } else {
        dev->intstat |= INT_RX_OVERFLOW;
        epic100_count(dev, &dev->mpcnt);
    }
}

/* Copy those that wait, until there are no more descriptors. */
static void
epic100_rx_held(epic100_t *dev)
{
    while (dev->held_frames) {
        uint32_t status = dev->held_status[0];

        if (!epic100_rx_copy(dev, dev->held_buf, status))
            break;
        dev->held -= status >> 16;
        dev->held_frames--;
        memmove(dev->held_buf, &dev->held_buf[status >> 16], dev->held);
        memmove(dev->held_status, &dev->held_status[1], dev->held_frames * sizeof(dev->held_status[0]));
    }
}

/* Read the first descriptor, and copy what waits. */
static void
epic100_rx_process(epic100_t *dev)
{
    uint32_t desc[4];

    if (!dev->rx_queued || !epic100_bus_master(dev))
        return;
    epic100_rx_fetch(dev, dev->prcdar, desc);
    epic100_rx_held(dev);
}

/* Returns 0 to be given the frame again later, and 1 when done with it. */
static int
epic100_receive(void *priv, uint8_t *buf, int size)
{
    epic100_t *dev = (epic100_t *) priv;
    uint8_t    wire[EPIC_WIRE_FRAME];
    uint32_t   len;

    if (!dev->rx_active || !epic100_rx_filter(dev, buf))
        return 1;

    if (epic100_rx_runt(dev, ((size < EPIC_MIN_FRAME) ? EPIC_MIN_FRAME : size) + EPIC_CRC_SIZE) &&
        !(dev->rxcon & RXCON_SAVE_RUNT))
        return 1;

    /* The receiver is not connected to the network then. */
    if (epic100_loops_back(dev) || epic100_mii_loops_back(dev) || !dev->mii_link)
        return 1;

    if (dev->rxcon & RXCON_MONITOR) {
        epic100_count(dev, &dev->mpcnt);
        epic100_update_irq(dev);
        return 1;
    }

    /* The chip has some memory for frames that find no descriptor. Leave
       them in the network queue instead. */
    if (!dev->rx_queued || !epic100_bus_master(dev))
        return 0;
    memcpy(wire, buf, size);
    len = epic100_add_crc(wire, size);
    return epic100_rx_copy(dev, wire, epic100_rx_status(dev, wire, len) | RXST_INTACT);
}

/* --- Register read --- */

static uint32_t
epic100_reg_read(epic100_t *dev, uint32_t addr)
{
    uint32_t ret = 0;

    if (dev->in_dma)
        return 0xFFFFFFFF;

    switch (addr) {
        case REG_COMMAND:
            /* The queues that still have work. All others are over at once. */
            if (dev->tx_queued)
                ret |= CMD_TXQUEUED;
            if (dev->rx_queued)
                ret |= CMD_RXQUEUED;
            break;
        case REG_INTSTAT:
            ret = epic100_intstat(dev);
            break;
        case REG_INTMASK:
            ret = dev->intmask;
            break;
        case REG_GENCTL:
            ret = dev->genctl;
            break;
        case REG_NVCTL:
            /* The GPIO bits have the levels of the pins. */
            ret = dev->nvctl;
            if (!(ret & NVCTL_GPIO1_OUT))
                ret |= NVCTL_GPIO1;
            if (epic100_gpio2_low(dev))
                ret &= ~NVCTL_GPIO2;
            else
                ret |= NVCTL_GPIO2;
            break;
        case REG_EECTL:
            ret = dev->eectl & (EE_ENABLE | EE_CS | EE_CLK | EE_DATA_WRITE);
            ret |= EE_SIZE_64;
            if ((tsc - dev->ee_written) >= ((EPIC_EE_DELAY * TIMER_USEC) >> 32))
                ret |= EE_READY;
            if (dev->ee_do)
                ret |= EE_DATA_READ;
            break;
        case REG_PCIBRSTCNT:
            ret = dev->pci_burst_cnt;
            break;
        /* A read of these clears them. The network here has no frames with
           the errors that the first two count. */
        case REG_CRCCNT:
            ret         = dev->crccnt;
            dev->crccnt = 0;
            break;
        case REG_ALICNT:
            ret         = dev->alicnt;
            dev->alicnt = 0;
            break;
        case REG_MPCNT:
            ret        = dev->mpcnt;
            dev->mpcnt = 0;
            break;
        case REG_MIICTRL:
            ret = dev->miictrl;
            dev->miictrl &= ~MII_RESPONDER;
            break;
        case REG_MIIDATA:
            ret = dev->miidata;
            break;
        case REG_MIICFG:
            ret = dev->miicfg;
            break;
        case REG_IPG:
            ret = dev->ipg;
            break;
        case REG_LAN0:
            ret = dev->lan[0];
            break;
        case REG_LAN1:
            ret = dev->lan[1];
            break;
        case REG_LAN2:
            ret = dev->lan[2];
            break;
        case REG_IDCHK:
            ret = dev->idchk;
            break;
        case REG_MC0:
            ret = dev->mc[0];
            break;
        case REG_MC1:
            ret = dev->mc[1];
            break;
        case REG_MC2:
            ret = dev->mc[2];
            break;
        case REG_MC3:
            ret = dev->mc[3];
            break;
        case REG_RXCON:
            ret = dev->rxcon;
            break;
        case REG_TXCON:
            ret = dev->txcon | TXCON_UNKNOWN;
            break;
        case REG_TXSTAT:
            ret = dev->txstat;
            break;
        case REG_TXTEST:
            ret = dev->txtest;
            break;
        case REG_PRCDAR:
            ret = dev->prcdar;
            break;
        case REG_RXSTAT:
            ret = dev->rxstat;
            break;
        case REG_EARLYRX:
            ret = dev->earlyrx;
            break;
        case REG_PTCDAR:
            ret = dev->ptcdar;
            break;
        case REG_TXTHRESH:
            ret = dev->txthresh;
            break;
        default:
            break;
    }

    return ret;
}

/* --- Register write --- */

/* What both resets do. This keeps the PCI registers, NVCTL, the station
   address, the board ID and checksum, and the multicast table, which is
   unknown after either. */
static void
epic100_reset_regs(epic100_t *dev)
{
    dev->intstat       = 0;
    dev->intmask       = 0; /* a bit that is set enables an interrupt */
    dev->genctl        = GENCTL_RESET;
    dev->rxcon         = 0;
    dev->txcon         = TXCON_RESET;
    dev->rx_active     = 0;
    dev->rx_queued     = 0;
    dev->tx_queued     = false;
    dev->tx_first      = 0;
    dev->held          = 0;
    dev->held_frames   = 0;
    dev->prcdar        = 0;
    dev->ptcdar        = 0;
    dev->txthresh      = 0;
    dev->miictrl       = 0;
    dev->miidata       = 0;
    dev->miicfg        = MIICFG_RESET | MIICFG_694_LINK;
    dev->ipg           = IPG_RESET;
    dev->txtest        = 0;
    dev->eectl         = 0;
    dev->crccnt        = 0;
    dev->alicnt        = 0;
    dev->mpcnt         = 0;
    dev->pci_burst_cnt = 0;
    dev->earlyrx       = EARLYRX_RESET;
    dev->txstat        = 0;
    dev->rxstat        = 0;

    epic100_eeprom_write(dev, 0);
    epic100_update_irq(dev);
}

static void
epic100_reg_write(epic100_t *dev, uint32_t addr, uint32_t val)
{
    uint32_t phy_reset;

    if (dev->in_dma)
        return;

    switch (addr) {
        case REG_COMMAND:
            if (val & CMD_STOP_RDMA)
                dev->rx_queued = 0;
            if (val & CMD_START_RX)
                dev->rx_active = 1;
            if (val & CMD_STOP_RX)
                dev->rx_active = 0;
            if (val & CMD_RXQUEUED) {
                dev->rx_queued = 1;
                dev->intstat &= ~INT_RX_FULL;
                epic100_rx_process(dev);
            }
            /* This only has something to stop without the bus, as transmission
               takes no time otherwise. A frame that was begun has to have its
               other descriptors first. For the same reason, there is no
               underrun for TXUGO to go on after. */
            if ((val & CMD_STOP_TDMA) && dev->tx_queued) {
                dev->tx_queued = false;
                if (!dev->tx_first)
                    dev->intstat |= INT_TX_CHAIN;
            }
            /* After the others, for a frame that is looped back. */
            if (val & CMD_TXQUEUED) {
                dev->tx_queued = true;
                dev->intstat &= ~INT_TX_EMPTY;
                epic100_tx_process(dev);
            }
            epic100_update_irq(dev);
            break;

        case REG_INTSTAT:
            /* Write 1 to clear bits */
            dev->intstat &= ~(val & INT_SOURCES);
            epic100_update_irq(dev);
            break;

        case REG_INTMASK:
            dev->intmask = val;
            epic100_update_irq(dev);
            break;

        case REG_GENCTL:
            /* The PHY is in reset for as long as its bit is on, and starts
               anew once it is off. A soft reset takes it off as well. */
            phy_reset   = (dev->genctl ^ val) & GENCTL_RESET_PHY;
            dev->genctl = val;
            if (phy_reset)
                epic100_mii_reset(dev);
            if (val & GENCTL_SOFT_RESET) {
                /* Whatever else is written is lost. */
                epic100_reset_regs(dev);
                if (val & GENCTL_RESET_PHY)
                    epic100_mii_reset(dev);
                return;
            }
            epic100_update_irq(dev);
            break;

        case REG_NVCTL:
            /* Only the EEPROM sets the lowest two bits. */
            dev->nvctl = (val & ~NVCTL_EEPROM_ONLY) | (dev->nvctl & NVCTL_EEPROM_ONLY);
            epic100_update_irq(dev);
            break;

        case REG_EECTL:
            dev->eectl      = val;
            dev->ee_written = tsc;
            epic100_eeprom_write(dev, val);
            break;

        case REG_PCIBRSTCNT:
            dev->pci_burst_cnt = val;
            break;

        case REG_CRCCNT:
            dev->crccnt = val & 0xFF;
            break;
        case REG_ALICNT:
            dev->alicnt = val & 0xFF;
            break;
        case REG_MPCNT:
            dev->mpcnt = val & 0xFF;
            break;

        case REG_MIICTRL:
            dev->miictrl = val;
            epic100_mii_access(dev);
            break;

        case REG_MIIDATA:
            dev->miidata = val & 0xFFFF;
            break;

        case REG_MIICFG:
            dev->miicfg = (val & ~MIICFG_PHY_PRESENT) | MIICFG_694_LINK;
            break;

        case REG_IPG:
            dev->ipg = val;
            break;

        case REG_LAN0:
            dev->lan[0] = val & 0xFFFF;
            break;
        case REG_LAN1:
            dev->lan[1] = val & 0xFFFF;
            break;
        case REG_LAN2:
            dev->lan[2] = val & 0xFFFF;
            break;

        case REG_IDCHK:
            dev->idchk = val & 0xFFFF;
            break;

        case REG_MC0:
            dev->mc[0] = val;
            break;
        case REG_MC1:
            dev->mc[1] = val;
            break;
        case REG_MC2:
            dev->mc[2] = val;
            break;
        case REG_MC3:
            dev->mc[3] = val;
            break;

        case REG_RXCON:
            dev->rxcon = val;
            break;

        case REG_TXCON:
            dev->txcon = val;
            break;

        case REG_TXSTAT:
            dev->txstat = val;
            break;

        case REG_TXTEST:
            dev->txtest = val;
            break;

        case REG_PRCDAR:
            dev->prcdar = val & ~3;
            break;

        case REG_RXSTAT:
            dev->rxstat = val;
            break;

        case REG_EARLYRX:
            dev->earlyrx = val;
            break;

        case REG_PTCDAR:
            dev->ptcdar   = val & ~3;
            dev->tx_first = 0;
            break;

        case REG_TXTHRESH:
            dev->txthresh = val;
            break;

        default:
            break;
    }
}

/* A write of part of a register keeps the rest of it. In these two, though,
   the bits that are written as 1 act, and the rest must not. */
static void
epic100_reg_write_part(epic100_t *dev, uint32_t reg, uint32_t mask, uint32_t val)
{
    if ((reg != REG_COMMAND) && (reg != REG_INTSTAT))
        val |= epic100_reg_read(dev, reg) & ~mask;
    epic100_reg_write(dev, reg, val);
}

/* --- I/O port handlers --- */

static uint8_t
epic100_io_readb(uint16_t addr, void *priv)
{
    epic100_t *dev = (epic100_t *) priv;
    uint32_t   off = addr - dev->io_base;
    uint32_t   reg = off & ~3;
    int        shift = (off & 3) * 8;
    return (epic100_reg_read(dev, reg) >> shift) & 0xFF;
}

static uint16_t
epic100_io_readw(uint16_t addr, void *priv)
{
    epic100_t *dev = (epic100_t *) priv;
    uint32_t   off = addr - dev->io_base;
    uint32_t   reg = off & ~3;
    int        shift = (off & 3) * 8;
    return (epic100_reg_read(dev, reg) >> shift) & 0xFFFF;
}

static uint32_t
epic100_io_readl(uint16_t addr, void *priv)
{
    epic100_t *dev = (epic100_t *) priv;
    uint32_t   off = addr - dev->io_base;
    return epic100_reg_read(dev, off);
}

static void
epic100_io_writeb(uint16_t addr, uint8_t val, void *priv)
{
    epic100_t *dev = (epic100_t *) priv;
    uint32_t   off = addr - dev->io_base;
    uint32_t   reg = off & ~3;
    int        shift = (off & 3) * 8;
    epic100_reg_write_part(dev, reg, (uint32_t) 0xFF << shift, (uint32_t) val << shift);
}

static void
epic100_io_writew(uint16_t addr, uint16_t val, void *priv)
{
    epic100_t *dev = (epic100_t *) priv;
    uint32_t   off = addr - dev->io_base;
    uint32_t   reg = off & ~3;
    int        shift = (off & 3) * 8;
    epic100_reg_write_part(dev, reg, (uint32_t) 0xFFFF << shift, (uint32_t) val << shift);
}

static void
epic100_io_writel(uint16_t addr, uint32_t val, void *priv)
{
    epic100_t *dev = (epic100_t *) priv;
    uint32_t   off = addr - dev->io_base;
    epic100_reg_write(dev, off, val);
}

/* --- MMIO handlers --- */

static uint8_t
epic100_mmio_readb(uint32_t addr, void *priv)
{
    epic100_t *dev = (epic100_t *) priv;
    uint32_t   off = addr - dev->mmio_base;
    if (off >= EPIC_IO_SIZE) return 0xFF;
    uint32_t reg = off & ~3;
    int shift = (off & 3) * 8;
    return (epic100_reg_read(dev, reg) >> shift) & 0xFF;
}

static uint16_t
epic100_mmio_readw(uint32_t addr, void *priv)
{
    epic100_t *dev = (epic100_t *) priv;
    uint32_t   off = addr - dev->mmio_base;
    if (off >= EPIC_IO_SIZE) return 0xFFFF;
    uint32_t reg = off & ~3;
    int shift = (off & 3) * 8;
    return (epic100_reg_read(dev, reg) >> shift) & 0xFFFF;
}

static uint32_t
epic100_mmio_readl(uint32_t addr, void *priv)
{
    epic100_t *dev = (epic100_t *) priv;
    uint32_t   off = addr - dev->mmio_base;
    if (off >= EPIC_IO_SIZE) return 0xFFFFFFFF;
    return epic100_reg_read(dev, off);
}

static void
epic100_mmio_writeb(uint32_t addr, uint8_t val, void *priv)
{
    epic100_t *dev = (epic100_t *) priv;
    uint32_t   off = addr - dev->mmio_base;
    if (off >= EPIC_IO_SIZE) return;
    uint32_t reg = off & ~3;
    int shift = (off & 3) * 8;
    epic100_reg_write_part(dev, reg, (uint32_t) 0xFF << shift, (uint32_t) val << shift);
}

static void
epic100_mmio_writew(uint32_t addr, uint16_t val, void *priv)
{
    epic100_t *dev = (epic100_t *) priv;
    uint32_t   off = addr - dev->mmio_base;
    if (off >= EPIC_IO_SIZE) return;
    uint32_t reg = off & ~3;
    int shift = (off & 3) * 8;
    epic100_reg_write_part(dev, reg, (uint32_t) 0xFFFF << shift, (uint32_t) val << shift);
}

static void
epic100_mmio_writel(uint32_t addr, uint32_t val, void *priv)
{
    epic100_t *dev = (epic100_t *) priv;
    uint32_t   off = addr - dev->mmio_base;
    if (off >= EPIC_IO_SIZE) return;
    epic100_reg_write(dev, off, val);
}

/* --- PCI config space --- */

static uint8_t
epic100_pci_read(UNUSED(int func), int addr, UNUSED(int len), void *priv)
{
    const epic100_t *dev = (const epic100_t *) priv;
    uint8_t ret = 0;

    switch (addr) {
        case 0x00: ret = EPIC_VENDOR_ID & 0xFF; break;
        case 0x01: ret = EPIC_VENDOR_ID >> 8; break;
        case 0x02: ret = EPIC_DEVICE_ID & 0xFF; break;
        case 0x03: ret = EPIC_DEVICE_ID >> 8; break;
        case 0x04: ret = dev->pci_conf[0x04]; break;
        case 0x05: ret = dev->pci_conf[0x05]; break;
        case 0x06: ret = 0x80; break; /* Status: fast back-to-back, fast DEVSEL */
        case 0x07: ret = 0x00; break;
        case 0x08: ret = 0x06; break; /* Revision ID */
        case 0x09: ret = 0x00; break; /* Prog IF */
        case 0x0A: ret = 0x00; break; /* Subclass: Ethernet */
        case 0x0B: ret = 0x02; break; /* Class: Network */
        case 0x0C: ret = 0x00; break; /* Cache line size */
        case 0x0D: ret = dev->pci_conf[0x0D]; break; /* Latency timer */
        case 0x0E: ret = 0x00; break; /* Header type */
        /* BAR0: I/O space (256 bytes) */
        case 0x10: ret = (dev->pci_bar[0].addr_regs[0] & 0x00) | 0x01; break;
        case 0x11: ret = dev->pci_bar[0].addr_regs[1]; break;
        case 0x12: ret = dev->pci_bar[0].addr_regs[2]; break;
        case 0x13: ret = dev->pci_bar[0].addr_regs[3]; break;
        /* BAR1: Memory space (4 KB) */
        case 0x14: ret = dev->pci_bar[1].addr_regs[0] & 0x00; break;
        case 0x15: ret = dev->pci_bar[1].addr_regs[1]; break;
        case 0x16: ret = dev->pci_bar[1].addr_regs[2]; break;
        case 0x17: ret = dev->pci_bar[1].addr_regs[3]; break;
        /* Subsystem vendor/device, from the EEPROM */
        case 0x2C: ret = dev->ee_words[6] & 0xFF; break;
        case 0x2D: ret = dev->ee_words[6] >> 8; break;
        case 0x2E: ret = dev->ee_words[7] & 0xFF; break;
        case 0x2F: ret = dev->ee_words[7] >> 8; break;
        case 0x3C: ret = dev->pci_conf[0x3C]; break;
        case 0x3D: ret = PCI_INTA; break;
        /* Min grant and max latency, from the EEPROM */
        case 0x3E: ret = dev->ee_words[5] & 0xFF; break;
        case 0x3F: ret = dev->ee_words[5] >> 8; break;
        default:
            if (addr < 256)
                ret = dev->pci_conf[addr];
            break;
    }

    return ret;
}

static void
epic100_pci_write(UNUSED(int func), int addr, UNUSED(int len), uint8_t val, void *priv)
{
    epic100_t *dev    = (epic100_t *) priv;
    bool       master = epic100_bus_master(dev);

    switch (addr) {
        case 0x04:
            dev->pci_conf[0x04] = val & 0x47; /* and the parity error response */
            /* Remap I/O */
            io_removehandler(dev->io_base, EPIC_IO_SIZE,
                             epic100_io_readb, epic100_io_readw, epic100_io_readl,
                             epic100_io_writeb, epic100_io_writew, epic100_io_writel,
                             dev);
            if ((dev->io_base != 0) && (val & PCI_COMMAND_IO))
                io_sethandler(dev->io_base, EPIC_IO_SIZE,
                              epic100_io_readb, epic100_io_readw, epic100_io_readl,
                              epic100_io_writeb, epic100_io_writew, epic100_io_writel,
                              dev);
            /* Remap MMIO */
            mem_mapping_disable(&dev->mmio_mapping);
            if ((dev->mmio_base != 0) && (val & PCI_COMMAND_MEM))
                mem_mapping_set_addr(&dev->mmio_mapping, dev->mmio_base, EPIC_MEM_SIZE);
            /* Go on with what waited for the bus. */
            if (!master && epic100_bus_master(dev)) {
                epic100_rx_process(dev);
                epic100_tx_process(dev);
                epic100_update_irq(dev);
            }
            break;

        case 0x05:
            dev->pci_conf[0x05] = val & 0x01;
            break;

        /* BAR0: I/O */
        case 0x10:
        case 0x11:
        case 0x12:
        case 0x13:
            io_removehandler(dev->io_base, EPIC_IO_SIZE,
                             epic100_io_readb, epic100_io_readw, epic100_io_readl,
                             epic100_io_writeb, epic100_io_writew, epic100_io_writel,
                             dev);
            dev->pci_bar[0].addr_regs[addr & 3] = val;
            dev->pci_bar[0].addr &= 0xFFFFFF00;
            dev->io_base = dev->pci_bar[0].addr & 0xFFFC;
            if ((dev->pci_conf[0x04] & PCI_COMMAND_IO) && (dev->io_base != 0))
                io_sethandler(dev->io_base, EPIC_IO_SIZE,
                              epic100_io_readb, epic100_io_readw, epic100_io_readl,
                              epic100_io_writeb, epic100_io_writew, epic100_io_writel,
                              dev);
            break;

        /* BAR1: MMIO */
        case 0x14:
        case 0x15:
        case 0x16:
        case 0x17:
            mem_mapping_disable(&dev->mmio_mapping);
            dev->pci_bar[1].addr_regs[addr & 3] = val;
            dev->pci_bar[1].addr &= ~(EPIC_MEM_SIZE - 1);
            dev->mmio_base = dev->pci_bar[1].addr;
            if ((dev->pci_conf[0x04] & PCI_COMMAND_MEM) && (dev->mmio_base != 0))
                mem_mapping_set_addr(&dev->mmio_mapping, dev->mmio_base, EPIC_MEM_SIZE);
            break;

        case 0x0D:
            dev->pci_conf[0x0D] = val & 0xF8;
            break;

        case 0x3C:
            dev->pci_conf[0x3C] = val;
            break;

        default:
            break;
    }
}

/* --- Device init/close/reset --- */

static void
epic100_reset(void *priv)
{
    epic100_t *dev = (epic100_t *) priv;

    epic100_reset_regs(dev);
    epic100_mii_reset(dev);

    /* Only this reset reads the EEPROM. */
    for (int i = 0; i < 3; i++)
        dev->lan[i] = dev->ee_words[i];
    dev->idchk = dev->ee_words[3];
    dev->nvctl = dev->ee_words[4];
    epic100_update_irq(dev);

    /* The card is off until the host turns it on. */
    epic100_pci_write(0, 0x04, 1, 0x00, dev);
    epic100_pci_write(0, 0x05, 1, 0x00, dev);
    dev->pci_conf[0x0D] = 0x00;

    if (dev->nic)
        dev->nic->byte_period = NET_PERIOD_100M;
}

static void *
epic100_init(const device_t *info)
{
    epic100_t *dev;
    uint32_t   mac;
    uint8_t    mac_bytes_raw[6];



    dev = calloc(1, sizeof(epic100_t));
    if (!dev)
        return NULL;

    /* Set up MAC address */
    mac = device_get_config_mac("mac", -1);

    /* SMC OUI: 00:E0:29 */
    mac_bytes_raw[0] = 0x00;
    mac_bytes_raw[1] = 0xE0;
    mac_bytes_raw[2] = 0x29;
    if (mac & 0xFF000000) {
        mac_bytes_raw[3] = random_generate();
        mac_bytes_raw[4] = random_generate();
        mac_bytes_raw[5] = random_generate();
        mac  = ((int) mac_bytes_raw[3]) << 16;
        mac |= ((int) mac_bytes_raw[4]) << 8;
        mac |= ((int) mac_bytes_raw[5]);
        device_set_config_mac("mac", mac);
    } else {
        mac_bytes_raw[3] = (mac >> 16) & 0xFF;
        mac_bytes_raw[4] = (mac >> 8) & 0xFF;
        mac_bytes_raw[5] = mac & 0xFF;
    }

    /* Initialize simple 93C46 EEPROM with full card data */
    memcpy(dev->ee_words, epic100_eeprom, sizeof(dev->ee_words));
    /* Words 0-2: MAC address */
    dev->ee_words[0] = mac_bytes_raw[0] | (mac_bytes_raw[1] << 8);
    dev->ee_words[1] = mac_bytes_raw[2] | (mac_bytes_raw[3] << 8);
    dev->ee_words[2] = mac_bytes_raw[4] | (mac_bytes_raw[5] << 8);
    /* Word 3: Board ID (low) + Checksum (high) */
    {
        uint8_t sum = 0;
        for (int i = 0; i < 6; i++) sum += mac_bytes_raw[i];
        dev->ee_words[3] = (uint16_t)(-(int8_t)sum) << 8; /* the ID is 00h */
    }

    /* Set up MMIO mapping */
    mem_mapping_add(&dev->mmio_mapping, 0, EPIC_MEM_SIZE,
                    epic100_mmio_readb, epic100_mmio_readw, epic100_mmio_readl,
                    epic100_mmio_writeb, epic100_mmio_writew, epic100_mmio_writel,
                    NULL, MEM_MAPPING_EXTERNAL, dev);
    mem_mapping_disable(&dev->mmio_mapping);

    /* BAR0: I/O, BAR1: MMIO */
    dev->pci_bar[0].addr_regs[0] = 0x01; /* I/O space */
    dev->pci_bar[1].addr_regs[0] = 0x00; /* Memory space */

    /* Register with network subsystem, which tells soon if there is no link. */
    dev->net_link_up = true;
    dev->nic = network_attach(dev, mac_bytes_raw, epic100_receive, epic100_set_link_state);

    /* Register PCI device */
    pci_add_card(PCI_ADD_NORMAL, epic100_pci_read, epic100_pci_write, dev, &dev->pci_slot);

    /* Reset hardware state */
    epic100_reset(dev);

    return dev;
}

static void
epic100_close(void *priv)
{
    epic100_t *dev = (epic100_t *) priv;

    netcard_close(dev->nic);
    free(dev);
}

/* --- Device config and definition --- */

// clang-format off
static const device_config_t epic100_config[] = {
    {
        .name           = "mac",
        .description    = "MAC Address",
        .type           = CONFIG_MAC,
        .default_string = NULL,
        .default_int    = -1,
        .file_filter    = NULL,
        .spinner        = { 0 },
        .selection      = { { 0 } },
        .bios           = { { 0 } }
    },
    { .name = "", .description = "", .type = CONFIG_END }
};
// clang-format on

const device_t smc_epic100_device = {
    .name          = "SMC 83C170 \"EPIC/100\"",
    .internal_name = "smc_epic100",
    .flags         = DEVICE_PCI,
    .local         = 0,
    .init          = epic100_init,
    .close         = epic100_close,
    .reset         = epic100_reset,
    .available     = NULL,
    .speed_changed = NULL,
    .force_redraw  = NULL,
    .alias         = "SMC EtherPower II 9432",
    .config        = epic100_config
};
