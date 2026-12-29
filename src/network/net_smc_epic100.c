/*
 * 86Box    A hypervisor and target IBM PC system emulator that enables
 *          the recreation and use of old computer hardware and software.
 *
 *          Emulation of the SMC EPIC/100 (83C170) Fast Ethernet PCI NIC.
 *          Found on the SMC EtherPower II 9432 card.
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
#define INT_PHY_EVENT    0x8000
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
#define GENCTL_MEM_READ_LINE    0x0100
#define GENCTL_MEM_READ_MULT    0x0200
#define GENCTL_MEM_WRITE_INV    0x0400
#define GENCTL_RX_FIFO_THRESH   0x3000
#define GENCTL_TX_FIFO_THRESH   0xC000
#define GENCTL_RESET            0x0100 /* receive FIFO threshold of 64 bytes */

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

/* MIICFG and IPG after a reset */
#define MIICFG_RESET           0x0010 /* serial management interface on */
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
#define MII_READOP   1
#define MII_WRITEOP  2

/* Descriptor status */
#define DESC_OWN          0x8000 /* the card's */

/* Descriptor control */
#define DESC_FRAGLIST     0x00010000 /* the buffer is a list of fragments */
#define DESC_LFFORM       0x00020000 /* with their lengths first */
#define DESC_TX_IAF       0x00040000 /* interrupt after the frame */
#define DESC_TX_NOCRC     0x00080000 /* the frame has its CRC */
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

/* MII BMSR bits */
#define BMSR_LSTATUS      0x0004
#define BMSR_ANEGCAPABLE  0x0008
#define BMSR_ANEGCOMPLETE 0x0020
#define BMSR_10HALF       0x0800
#define BMSR_10FULL       0x1000
#define BMSR_100HALF      0x2000
#define BMSR_100FULL      0x4000

#define EPIC_IO_SIZE  256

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
    uint32_t test1;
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

static void
epic100_update_irq(epic100_t *dev)
{
    /* INTMASK: bit=1 means interrupt ENABLED (not masked) */
    bool active = dev->intstat & dev->intmask & INT_SOURCES;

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

static void
epic100_mii_init(epic100_t *dev)
{
    memset(dev->mii_regs, 0, sizeof(dev->mii_regs));
    dev->mii_regs[MII_BMCR]    = 0x1000; /* auto-negotiate enable */
    dev->mii_regs[MII_BMSR]    = BMSR_LSTATUS | BMSR_ANEGCAPABLE |
                                  BMSR_ANEGCOMPLETE | BMSR_10HALF |
                                  BMSR_10FULL | BMSR_100HALF | BMSR_100FULL;
    dev->mii_regs[MII_PHYSID1] = 0x0022; /* QS6612 PHY */
    dev->mii_regs[MII_PHYSID2] = 0x5530;
    dev->mii_regs[MII_ANAR]    = 0x01E1; /* advertise all speeds */
    dev->mii_regs[MII_ANLPAR]  = 0x45E1; /* partner supports all */
    dev->mii_regs[MII_ANER]    = 0x0001;
}

static void
epic100_mii_access(epic100_t *dev)
{
    int phy_id = (dev->miictrl >> 9) & 0x1F;
    int reg    = (dev->miictrl >> 4) & 0x1F;
    int op     = dev->miictrl & 0x03;

    if (phy_id != 3) {
        /* Only PHY ID 3 is connected (common for EPIC/100) */
        dev->miictrl &= ~(MII_READOP | MII_WRITEOP);
        return;
    }

    if (op & MII_READOP) {
        dev->miidata = dev->mii_regs[reg];
        dev->miictrl &= ~MII_READOP;
    } else if (op & MII_WRITEOP) {
        if (reg != MII_BMSR) /* BMSR is read-only */
            dev->mii_regs[reg] = dev->miidata;
        dev->miictrl &= ~MII_WRITEOP;
    }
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
            dev->ptcdar = desc[3];

            if (desc[2] & DESC_FRAGLIST) {
                copied = epic100_tx_fraglist(dev, desc[1], desc[2], buf, len);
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
            else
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
        next = desc[3];

        if (desc[2] & DESC_FRAGLIST) {
            copied = epic100_rx_fraglist(dev, desc[1], desc[2], buf, len);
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
    if (epic100_loops_back(dev))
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
            ret = dev->nvctl;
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
        case REG_TEST1:
            ret = dev->test1;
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
            ret = dev->txcon;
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

/* What both resets do. This keeps the PCI registers, NVCTL and the station
   address, and the multicast table, which is unknown after either. */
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
    dev->test1         = 0;
    dev->miictrl       = 0;
    dev->miidata       = 0;
    dev->miicfg        = MIICFG_RESET;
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
            if (val & GENCTL_SOFT_RESET) {
                /* Whatever else is written is lost. */
                epic100_reset_regs(dev);
                return;
            }
            dev->genctl = val;
            epic100_update_irq(dev);
            break;

        case REG_NVCTL:
            dev->nvctl = val;
            break;

        case REG_EECTL:
            dev->eectl      = val;
            dev->ee_written = tsc;
            epic100_eeprom_write(dev, val);
            break;

        case REG_PCIBRSTCNT:
            dev->pci_burst_cnt = val;
            break;

        case REG_TEST1:
            dev->test1 = val;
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
            dev->miicfg = val;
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
            dev->prcdar = val;
            break;

        case REG_RXSTAT:
            dev->rxstat = val;
            break;

        case REG_EARLYRX:
            dev->earlyrx = val;
            break;

        case REG_PTCDAR:
            dev->ptcdar   = val;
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
        case 0x06: ret = 0x80; break; /* Status: DEVSEL medium */
        case 0x07: ret = 0x02; break;
        case 0x08: ret = 0x06; break; /* Revision ID */
        case 0x09: ret = 0x00; break; /* Prog IF */
        case 0x0A: ret = 0x00; break; /* Subclass: Ethernet */
        case 0x0B: ret = 0x02; break; /* Class: Network */
        case 0x0C: ret = 0x00; break; /* Cache line size */
        case 0x0D: ret = 0x20; break; /* Latency timer */
        case 0x0E: ret = 0x00; break; /* Header type */
        /* BAR0: I/O space (256 bytes) */
        case 0x10: ret = (dev->pci_bar[0].addr_regs[0] & 0x00) | 0x01; break;
        case 0x11: ret = dev->pci_bar[0].addr_regs[1]; break;
        case 0x12: ret = dev->pci_bar[0].addr_regs[2]; break;
        case 0x13: ret = dev->pci_bar[0].addr_regs[3]; break;
        /* BAR1: Memory space (256 bytes) */
        case 0x14: ret = dev->pci_bar[1].addr_regs[0] & 0x00; break;
        case 0x15: ret = dev->pci_bar[1].addr_regs[1]; break;
        case 0x16: ret = dev->pci_bar[1].addr_regs[2]; break;
        case 0x17: ret = dev->pci_bar[1].addr_regs[3]; break;
        /* Subsystem vendor/device */
        case 0x2C: ret = EPIC_VENDOR_ID & 0xFF; break;
        case 0x2D: ret = EPIC_VENDOR_ID >> 8; break;
        case 0x2E: ret = 0x11; break; /* Subsystem device: 0xA011 (SMC9432TX EtherPower II) */
        case 0x2F: ret = 0xA0; break;
        case 0x3C: ret = dev->pci_conf[0x3C]; break;
        case 0x3D: ret = PCI_INTA; break;
        case 0x3E: ret = 0x0A; break; /* Min grant */
        case 0x3F: ret = 0x0A; break; /* Max latency */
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
                mem_mapping_set_addr(&dev->mmio_mapping, dev->mmio_base, EPIC_IO_SIZE);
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
            dev->pci_bar[1].addr &= 0xFFFFFF00;
            dev->mmio_base = dev->pci_bar[1].addr;
            if ((dev->pci_conf[0x04] & PCI_COMMAND_MEM) && (dev->mmio_base != 0))
                mem_mapping_set_addr(&dev->mmio_mapping, dev->mmio_base, EPIC_IO_SIZE);
            break;

        case 0x0D:
            dev->pci_conf[0x0D] = val;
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
    dev->nvctl = 0;

    /* Only this reset reads the EEPROM. */
    for (int i = 0; i < 3; i++)
        dev->lan[i] = dev->ee_words[i];

    /* The card is off until the host turns it on. */
    epic100_pci_write(0, 0x04, 1, 0x00, dev);
    epic100_pci_write(0, 0x05, 1, 0x00, dev);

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
    memset(dev->ee_words, 0xFF, sizeof(dev->ee_words));
    /* Words 0-2: MAC address */
    dev->ee_words[0] = mac_bytes_raw[0] | (mac_bytes_raw[1] << 8);
    dev->ee_words[1] = mac_bytes_raw[2] | (mac_bytes_raw[3] << 8);
    dev->ee_words[2] = mac_bytes_raw[4] | (mac_bytes_raw[5] << 8);
    /* Word 3: Board ID (low) + Checksum (high) */
    {
        uint8_t sum = 0;
        for (int i = 0; i < 6; i++) sum += mac_bytes_raw[i];
        sum += 0x06; /* board revision */
        dev->ee_words[3] = 0x06 | ((uint16_t)(-(int8_t)sum) << 8);
    }
    /* Word 4: NVCTL config (memory map enabled) */
    dev->ee_words[4] = 0x0001;
    /* Word 5: PCI Min Grant (low) / Max Latency (high) */
    dev->ee_words[5] = 0x0A0A;
    /* Word 6: Subsystem Vendor ID */
    dev->ee_words[6] = EPIC_VENDOR_ID;
    /* Word 7: Subsystem Device ID (SMC9432TX) */
    dev->ee_words[7] = 0xA011;

    /* Initialize MII PHY */
    epic100_mii_init(dev);

    /* Set up MMIO mapping */
    mem_mapping_add(&dev->mmio_mapping, 0, EPIC_IO_SIZE,
                    epic100_mmio_readb, epic100_mmio_readw, epic100_mmio_readl,
                    epic100_mmio_writeb, epic100_mmio_writew, epic100_mmio_writel,
                    NULL, MEM_MAPPING_EXTERNAL, dev);
    mem_mapping_disable(&dev->mmio_mapping);

    /* BAR0: I/O, BAR1: MMIO */
    dev->pci_bar[0].addr_regs[0] = 0x01; /* I/O space */
    dev->pci_bar[1].addr_regs[0] = 0x00; /* Memory space */

    /* Register with network subsystem */
    dev->nic = network_attach(dev, mac_bytes_raw, epic100_receive, NULL);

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
