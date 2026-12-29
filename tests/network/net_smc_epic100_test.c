/* Tests for the SMC EPIC/100 emulation. The driver is included directly, with PCI, the
 * port and memory mappings and the network replaced by stubs. What is expected is from
 * the data sheet of the LAN83C171, and for the PHY from that of the QS6612, unless a
 * comment tells something else. [1] has the dumps of real cards that the driver names. */
#include <stdlib.h>

static void *freed;

static void
test_free(void *ptr)
{
    freed = ptr;
    free(ptr);
}

#define free(ptr) test_free(ptr)
#include "../../src/network/net_smc_epic100.c"
#undef free

/* The registers (pp. 43 and 45 to 61) and the bits of COMMAND (p. 45), by the data sheet.
   None of the driver's own names for its numbers is used here. */
#define R_COMMAND  0x00
#define R_INTSTAT  0x04
#define R_INTMASK  0x08
#define R_GENCTL   0x0C
#define R_NVCTL    0x10
#define R_EECTL    0x14
#define R_PBLCNT   0x18
#define R_TEST1    0x1C
#define R_CRCCNT   0x20
#define R_ALICNT   0x24
#define R_MPCNT    0x28
#define R_MIICTRL  0x30
#define R_MIIDATA  0x34
#define R_MIICFG   0x38
#define R_IPG      0x3C
#define R_LAN0     0x40
#define R_LAN1     0x44
#define R_LAN2     0x48
#define R_IDCHK    0x4C
#define R_MC0      0x50
#define R_MC1      0x54
#define R_MC2      0x58
#define R_MC3      0x5C
#define R_RXCON    0x60
#define R_TXCON    0x70
#define R_TXSTAT   0x74
#define R_TXTEST   0x7C
#define R_PRCDAR   0x84
#define R_PRSTAT   0xA4
#define R_RXTHR    0xB0
#define R_PTCDAR   0xC4
#define R_ETXTHR   0xDC

#define C_STOP_RX   0x01
#define C_START_RX  0x02
#define C_TXQUEUED  0x04
#define C_RXQUEUED  0x08
#define C_STOP_TDMA 0x20
#define C_STOP_RDMA 0x40

#define RAM_SIZE 0x40000
#define IO       0x6000
#define MMIO     0xE0000000
#define TX       0x1000 /* Descriptors, */
#define RX       0x2000
#define LIST     0x3000 /* a list of fragments, */
#define OUT      0x4000 /* what is sent, */
#define IN       0x10000 /* and what is received, 2 KB for each descriptor. */
#define FRAG     0x30000

static int        failures;
static uint8_t    mem[RAM_SIZE];
static int        irq;
static int        irq_changes;
static uint32_t   io_mapped; /* 0 if it is not */
static bool       mem_mapped;
static uint32_t   map_base;
static uint32_t   map_size;
static bool       no_memory; /* the card may use addresses that have none */
static uint32_t   dma_in; /* bytes that the card read and wrote */
static uint32_t   dma_out;
static int        config_mac = 0x123456;
static int        config_mac_set;
static uint8_t    next_random;
static uint8_t    own_mac[6] = { 0x00, 0xE0, 0x29, 0x12, 0x34, 0x56 };
static int        closed;
uint64_t          tsc        = 5;
uint64_t          TIMER_USEC = 66ULL << 32; /* cycles, in units of 1/2^32 */
static int        sent;
static int        last_len;
static uint8_t    last[NET_MAX_FRAME];
static netcard_t  card;
static NETSETLINKSTATE link_state;
static NETRXCB    net_rx;

/* What the card registered. */
static uint8_t (*cfg_read)(int func, int addr, int len, void *priv);
static void (*cfg_write)(int func, int addr, int len, uint8_t val, void *priv);
static uint8_t (*port_readb)(uint16_t port, void *priv);
static uint16_t (*port_readw)(uint16_t port, void *priv);
static uint32_t (*port_readl)(uint16_t port, void *priv);
static void (*port_writeb)(uint16_t port, uint8_t val, void *priv);
static void (*port_writew)(uint16_t port, uint16_t val, void *priv);
static void (*port_writel)(uint16_t port, uint32_t val, void *priv);
static uint8_t (*mem_readb)(uint32_t addr, void *priv);
static uint16_t (*mem_readw)(uint32_t addr, void *priv);
static uint32_t (*mem_readl)(uint32_t addr, void *priv);
static void (*mem_writeb)(uint32_t addr, uint8_t val, void *priv);
static void (*mem_writew)(uint32_t addr, uint16_t val, void *priv);
static void (*mem_writel)(uint32_t addr, uint32_t val, void *priv);

static epic100_t *dev;

#define CHECK(x)                                                          \
    do {                                                                  \
        if (!(x)) {                                                       \
            printf("%s:%d: check failed: %s\n", __func__, __LINE__, #x); \
            failures++;                                                   \
        }                                                                 \
    } while (0)

void
dma_bm_read(uint32_t addr, uint8_t *data, uint32_t size, int transfer)
{
    /* Not without the bus master enable bit (p. 65). */
    CHECK((transfer == 4) && (cfg_read(0, 0x04, 1, dev) & 0x04));
    dma_in += size;
    /* The card's own registers */
    if ((addr >= MMIO) && (addr < (MMIO + 0x100))) {
        for (uint32_t i = 0; i < size; i++)
            data[i] = mem_readb(addr + i, dev);
        return;
    }
    if (no_memory && (addr >= RAM_SIZE)) {
        memset(data, 0xFF, size);
        return;
    }
    CHECK((addr < RAM_SIZE) && (size <= (RAM_SIZE - addr)));
    memcpy(data, &mem[addr], size);
}

void
dma_bm_write(uint32_t addr, const uint8_t *data, uint32_t size, int transfer)
{
    CHECK((transfer == 4) && (cfg_read(0, 0x04, 1, dev) & 0x04));
    dma_out += size;
    if ((addr >= MMIO) && (addr < (MMIO + 0x100))) {
        for (uint32_t i = 0; i < size; i += 4) {
            uint32_t val = 0;

            memcpy(&val, &data[i], ((size - i) < 4) ? (size - i) : 4);
            mem_writel(addr + i, val, dev);
        }
        return;
    }
    if (no_memory && (addr >= RAM_SIZE))
        return;
    CHECK((addr < RAM_SIZE) && (size <= (RAM_SIZE - addr)));
    memcpy(&mem[addr], data, size);
}

void
pci_irq(uint8_t slot, uint8_t pci_int, UNUSED(int level), int set, uint8_t *irq_state)
{
    CHECK((slot == 1) && (pci_int == PCI_INTA));
    CHECK(irq != set);
    irq        = set;
    irq_changes++;
    *irq_state = set;
}

void
pci_add_card(uint8_t add_type, uint8_t (*read)(int func, int addr, int len, void *priv),
             void (*write)(int func, int addr, int len, uint8_t val, void *priv),
             UNUSED(void *priv), uint8_t *slot)
{
    CHECK(add_type == PCI_ADD_NORMAL);
    cfg_read  = read;
    cfg_write = write;
    *slot = 1;
}

void
io_sethandler(uint16_t base, uint16_t size,
              uint8_t (*inb)(uint16_t port, void *priv),
              uint16_t (*inw)(uint16_t port, void *priv),
              uint32_t (*inl)(uint16_t port, void *priv),
              void (*outb)(uint16_t port, uint8_t val, void *priv),
              void (*outw)(uint16_t port, uint16_t val, void *priv),
              void (*outl)(uint16_t port, uint32_t val, void *priv), UNUSED(void *priv))
{
    CHECK((io_mapped == 0) && (base != 0) && (size == 0x100));
    io_mapped   = base;
    port_readb  = inb;
    port_readw  = inw;
    port_readl  = inl;
    port_writeb = outb;
    port_writew = outw;
    port_writel = outl;
}

void
io_removehandler(uint16_t base, uint16_t size,
                 UNUSED(uint8_t (*inb)(uint16_t port, void *priv)),
                 UNUSED(uint16_t (*inw)(uint16_t port, void *priv)),
                 UNUSED(uint32_t (*inl)(uint16_t port, void *priv)),
                 UNUSED(void (*outb)(uint16_t port, uint8_t val, void *priv)),
                 UNUSED(void (*outw)(uint16_t port, uint16_t val, void *priv)),
                 UNUSED(void (*outl)(uint16_t port, uint32_t val, void *priv)), UNUSED(void *priv))
{
    CHECK(size == 0x100);
    if (base == io_mapped)
        io_mapped = 0;
}

void
mem_mapping_add(UNUSED(mem_mapping_t *map), UNUSED(uint32_t base), UNUSED(uint32_t size),
                uint8_t (*read_b)(uint32_t addr, void *priv),
                uint16_t (*read_w)(uint32_t addr, void *priv),
                uint32_t (*read_l)(uint32_t addr, void *priv),
                void (*write_b)(uint32_t addr, uint8_t val, void *priv),
                void (*write_w)(uint32_t addr, uint16_t val, void *priv),
                void (*write_l)(uint32_t addr, uint32_t val, void *priv),
                UNUSED(uint8_t *exec), UNUSED(uint32_t flags), UNUSED(void *priv))
{
    mem_mapped = true;
    mem_readb  = read_b;
    mem_readw  = read_w;
    mem_readl  = read_l;
    mem_writeb = write_b;
    mem_writew = write_w;
    mem_writel = write_l;
}

void
mem_mapping_disable(UNUSED(mem_mapping_t *map))
{
    mem_mapped = false;
}

void
mem_mapping_set_addr(UNUSED(mem_mapping_t *map), uint32_t base, uint32_t size)
{
    mem_mapped = true;
    map_base   = base;
    map_size   = size;
}

int
device_get_config_mac(const char *name, int def)
{
    CHECK(!strcmp(name, "mac") && (def == -1));
    return config_mac;
}

void
device_set_config_mac(const char *name, int val)
{
    CHECK(!strcmp(name, "mac"));
    config_mac_set = val;
}

uint8_t
random_generate(void)
{
    next_random += 0x35;
    return next_random;
}

netcard_t *
network_attach(void *drv, uint8_t *mac, NETRXCB rx, NETSETLINKSTATE link)
{
    card.card_drv = drv;
    link_state    = link;
    net_rx        = rx;
    CHECK(!memcmp(mac, own_mac, 6));
    return &card;
}

void
netcard_close(netcard_t *c)
{
    CHECK(c == &card);
    closed++;
}

void
network_tx(UNUSED(netcard_t *c), uint8_t *buf, int len)
{
    CHECK((len > 0) && (len <= NET_MAX_FRAME));
    sent++;
    last_len = len;
    memcpy(last, buf, len);
}

/* The host. */
static uint32_t
in(uint32_t reg)
{
    return port_readl(IO + reg, dev);
}

static void
out(uint32_t reg, uint32_t val)
{
    port_writel(IO + reg, val, dev);
    tsc += 1000; /* The EEPROM is ready again then. */
}

static uint32_t
peek(uint32_t addr)
{
    uint32_t val;

    memcpy(&val, &mem[addr], 4);
    return val;
}

static void
poke(uint32_t addr, uint32_t val)
{
    memcpy(&mem[addr], &val, 4);
}

static void
descriptor(uint32_t addr, uint32_t status, uint32_t buf, uint32_t control, uint32_t next)
{
    poke(addr, status);
    poke(addr + 4, buf);
    poke(addr + 8, control);
    poke(addr + 12, next);
}

/* As the BIOS does after a hard reset, which has turned the card off (pp. 37 and 64). */
static void
turn_on(void)
{
    CHECK((cfg_read(0, 0x04, 1, dev) == 0) && (cfg_read(0, 0x05, 1, dev) == 0));
    CHECK((io_mapped == 0) && !mem_mapped);
    cfg_write(0, 0x11, 1, IO >> 8, dev);
    cfg_write(0, 0x17, 1, MMIO >> 24, dev);
    CHECK((io_mapped == 0) && !mem_mapped);
    cfg_write(0, 0x04, 1, 7, dev);
    CHECK((io_mapped == IO) && mem_mapped);
}

static void
setup(void)
{
    io_mapped = 0;
    dev = smc_epic100_device.init(&smc_epic100_device);
    turn_on();
}

static void
hard_reset(void)
{
    smc_epic100_device.reset(dev);
    turn_on();
}

/* The n-th receive descriptor, of a ring of four. */
static uint32_t
rx_status(int n)
{
    return peek(RX + (n * 16));
}

static uint8_t *
rx_data(int n)
{
    return &mem[IN + (n * 0x800)];
}

static void
rx_buffer(int n, uint32_t size)
{
    descriptor(RX + (n * 16), 0x8000, IN + (n * 0x800), size, RX + (((n + 1) & 3) * 16));
}

static uint16_t
phy_read(int phy, int reg)
{
    out(R_MIICTRL, (phy << 9) | (reg << 4) | 1);
    return in(R_MIIDATA);
}

static void
phy_write(int phy, int reg, uint16_t val)
{
    out(R_MIIDATA, val);
    out(R_MIICTRL, (phy << 9) | (reg << 4) | 2);
}

/* A frame with other data for each number, to the card's own address. */
static uint8_t *
frame(int number)
{
    static uint8_t buf[0x3000];

    for (size_t i = 0; i < sizeof(buf); i++)
        buf[i] = (i * 7) + (i >> 8) + (number * 31);
    memcpy(buf, "\x00\xE0\x29\x12\x34\x56", 6);
    return buf;
}

static void
start(uint32_t txcon)
{
    memset(mem, 0, sizeof(mem));
    out(R_GENCTL, 0x01);
    out(R_GENCTL, 0x12);
    /* As SMC's drivers do, so that the card does not hold GPIO2 low. */
    out(R_NVCTL, 0x04);
    out(R_INTSTAT, 0xFFFF);
    out(R_INTMASK, 0);
    out(R_RXCON, 0x0C);
    out(R_TXCON, txcon);
    for (int i = 0; i < 4; i++) {
        out(R_MC0 + (i * 4), 0);
        rx_buffer(i, 0x600);
    }
    out(R_PRCDAR, RX);
    out(R_PTCDAR, TX);
    out(R_COMMAND, C_START_RX | C_RXQUEUED);
    sent = 0;
    memset(last, 0, sizeof(last));
}

/* The CRC of p. 29: x32 + x26 + x23 + x22 + x16 + x12 + x11 + x10 + x8 + x7 +
   x5 + x4 + x2 + x + 1, and what is left of it after a frame with its CRC. */
static uint32_t
crc_state(const uint8_t *buf, int len)
{
    uint32_t state = 0xFFFFFFFF;

    for (int i = 0; i < (len * 8); i++) {
        uint32_t bit = ((buf[i / 8] >> (i % 8)) & 1) ^ (state >> 31);

        state <<= 1;
        if (bit)
            state ^= (1 << 26) | (1 << 23) | (1 << 22) | (1 << 16) | (1 << 12) | (1 << 11) | (1 << 10) | (1 << 8) |
                     (1 << 7) | (1 << 5) | (1 << 4) | (1 << 2) | (1 << 1) | 1;
    }
    return state;
}

/* On a wire, the highest bit of it comes first, inverted. */
static void
add_crc(uint8_t *buf, int len)
{
    uint32_t state = ~crc_state(buf, len);

    memset(buf + len, 0, 4);
    for (int i = 0; i < 32; i++)
        buf[len + (i / 8)] |= ((state >> (31 - i)) & 1) << (i % 8);
}

/* A frame, padding, its CRC, and nothing after it. */
static bool
is_whole(const uint8_t *data, int number, int len)
{
    uint8_t want[1600] = { 0 };
    int     size       = (len < 60) ? 60 : len;

    memcpy(want, frame(number), len);
    add_crc(want, size);
    return (crc_state(want, size + 4) == 0xC704DD7B) && !memcmp(data, want, size + 5);
}

static int
arrive(int number, int len)
{
    return net_rx(dev, frame(number), len);
}

/* One frame, in one buffer. */
static void
transmit(int number, uint32_t len, uint32_t control)
{
    memcpy(&mem[OUT], frame(number), len);
    descriptor(TX, (len << 16) | 0x8000, OUT, 0x100000 | control | len, TX + 16);
    descriptor(TX + 16, 0, 0, 0, 0);
    out(R_PTCDAR, TX);
    out(R_COMMAND, C_TXQUEUED);
}

/* The same with a CRC that the host made, which is the last 4 bytes of it, and
   is wrong by the bits given. */
static void
transmit_own_crc(int number, uint32_t len, uint8_t wrong)
{
    memcpy(&mem[OUT], frame(number), len - 4);
    add_crc(&mem[OUT], len - 4);
    mem[OUT + len - 1] ^= wrong;
    descriptor(TX, (len << 16) | 0x8000, OUT, 0x180000 | len, TX + 16);
    descriptor(TX + 16, 0, 0, 0, 0);
    out(R_PTCDAR, TX);
    out(R_COMMAND, C_TXQUEUED);
}

static void
test_eeprom(void)
{
    /* Both SMC9432TX [1] have this, but for the address and its checksum. */
    static const uint16_t words[64] = {
        0xE000, 0x1229, 0x5634, 0x5B00, 0x001D, 0x1C08, 0x10B8, 0xA011,
        0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000,
        0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000,
        0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000,
        0x0010, 0x0000, 0x1980, 0x2100, 0x0000, 0x0000, 0x0003, 0x0000,
        0x0701, 0x0000, 0x0000, 0x0000, 0x4D53, 0x3943, 0x3334, 0x5432,
        0x2058, 0x2020, 0x0000, 0x0000, 0x0280, 0x0000, 0x0000, 0x0000,
        0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000
    };
    uint8_t sum = 0;

    /* 1 is for 16 or 64 words. */
    tsc += 1000;
    CHECK((in(R_EECTL) & 0x60) == 0x60);

    for (int addr = 0; addr < 64; addr++) {
        uint16_t val = 0;

        out(R_EECTL, 0x01);
        out(R_EECTL, 0x03);
        for (int bit = 8; bit >= 0; bit--) {
            uint32_t di = (((6 << 6) | addr) >> bit) & 1;

            out(R_EECTL, 0x03 | (di << 3));
            CHECK(in(R_EECTL) & 0x20);
            out(R_EECTL, 0x07 | (di << 3));
        }
        for (int bit = 0; bit < 16; bit++) {
            out(R_EECTL, 0x03);
            out(R_EECTL, 0x07);
            val = (val << 1) | ((in(R_EECTL) >> 4) & 1);
        }
        out(R_EECTL, 0);
        CHECK(val == words[addr]);
        if (addr < 3)
            CHECK(val == in(R_LAN0 + (addr * 4)));
        for (int i = 0; (addr < 4) && (i < 16); i += 8)
            sum += val >> i;
    }

    /* The address, the board's ID and the checksum make 00h, and the register
       has the last two in the same order, as on real cards [1]. The data sheet
       says FFh, and the other order. */
    CHECK(sum == 0);
    CHECK(in(R_IDCHK) == 0x5B00);
    CHECK(in(R_NVCTL) == 0x001D);
}

static void
test_receive(void)
{
    start(0x78);
    CHECK(arrive(1, 100) == 1);
    /* The length is with the CRC, as all drivers take it. */
    CHECK(rx_status(0) == ((104 << 16) | 0x1001));
    CHECK(!memcmp(rx_data(0), frame(1), 100));
    CHECK((in(R_INTSTAT) & 0x07) == 0x01);
    CHECK(in(R_PRCDAR) == (RX + 16));

    /* The least there is on a wire. */
    CHECK(arrive(2, 20) == 1);
    CHECK(rx_status(1) == ((64 << 16) | 0x1001));
    CHECK(!memcmp(rx_data(1), frame(2), 20));
    for (int i = 20; i < 60; i++)
        CHECK(rx_data(1)[i] == 0);

    CHECK(arrive(3, 1518) == 1);
    CHECK(!memcmp(rx_data(2), frame(3), 1518));

    /* Not when it is off, */
    out(R_COMMAND, C_STOP_RX);
    CHECK(arrive(4, 100) == 1);
    CHECK(rx_status(3) == 0x8000);
    /* or in monitor mode. */
    out(R_COMMAND, C_START_RX);
    out(R_RXCON, 0x4C);
    CHECK(arrive(4, 100) == 1);
    CHECK(rx_status(3) == 0x8000);
    out(R_RXCON, 0x0C);
    CHECK(arrive(4, 100) == 1);
    CHECK(rx_status(3) == ((104 << 16) | 0x1001));
}

static void
test_receive_buffers(void)
{
    /* A frame in three buffers has its status in the first. */
    start(0x78);
    rx_buffer(0, 40);
    rx_buffer(1, 50);
    CHECK(arrive(1, 100) == 1);
    CHECK(rx_status(0) == ((104 << 16) | 0x1001));
    CHECK(rx_status(1) == 0x8000);
    CHECK(!memcmp(rx_data(0), frame(1), 40) && (rx_data(0)[40] == 0));
    CHECK(!memcmp(rx_data(1), frame(1) + 40, 50) && (rx_data(1)[50] == 0));
    CHECK(!memcmp(rx_data(2), frame(1) + 90, 10) && (rx_data(2)[14] == 0));
    memcpy(rx_data(0) + 40, rx_data(1), 50);
    memcpy(rx_data(0) + 90, rx_data(2), 14);
    CHECK(is_whole(rx_data(0), 1, 100));
    CHECK(in(R_PRCDAR) == (RX + 48));

    /* The CRC is copied as well (p. 19: "the entire packet"), and so can need
       one more. */
    for (int size = 99; size <= 105; size++) {
        start(0x78);
        rx_buffer(0, size);
        CHECK((arrive(1, 100) == 1) && (rx_status(0) == ((104 << 16) | 0x1001)));
        CHECK(in(R_PRCDAR) == (uint32_t) ((size < 104) ? (RX + 32) : (RX + 16)));
        if (size < 104)
            memcpy(rx_data(0) + size, rx_data(1), 104 - size);
        CHECK(is_whole(rx_data(0), 1, 100));
        CHECK(rx_data(1)[(size < 104) ? (104 - size) : 0] == 0);
    }

    /* There are too few. It goes on when the host adds one. */
    start(0x78);
    rx_buffer(0, 40);
    rx_buffer(1, 1500);
    poke(RX + 16, 0);
    CHECK(arrive(1, 100) == 0);
    CHECK((in(R_INTSTAT) & 0x05) == 0x04);
    CHECK(rx_status(0) == 0x8000);
    CHECK(arrive(1, 100) == 0);
    poke(RX + 16, 0x8000);
    CHECK(arrive(1, 100) == 0);
    out(R_COMMAND, C_RXQUEUED);
    CHECK(!(in(R_INTSTAT) & 0x04));
    CHECK(arrive(1, 100) == 1);
    CHECK(rx_status(0) == ((104 << 16) | 0x1001));
    CHECK(!memcmp(rx_data(1), frame(1) + 40, 60));
}

static void
test_receive_queue(void)
{
    /* The last one of the card's. The next is read at once. */
    start(0x78);
    poke(RX + 32, 0);
    CHECK(arrive(1, 100) == 1);
    CHECK(!(in(R_INTSTAT) & 0x04));
    CHECK(arrive(2, 100) == 1);
    CHECK(in(R_INTSTAT) & 0x04);
    CHECK(in(R_PRCDAR) == (RX + 32));
    CHECK(arrive(3, 100) == 0);
    CHECK(rx_status(2) == 0);

    /* It does not look again by itself, and does not repeat the interrupt. */
    out(R_INTSTAT, 0x04);
    poke(RX + 32, 0x8000);
    CHECK(arrive(3, 100) == 0);
    CHECK(!(in(R_INTSTAT) & 0x04));
    out(R_COMMAND, C_RXQUEUED);
    CHECK(arrive(3, 100) == 1);
    CHECK(!memcmp(rx_data(2), frame(3), 100));

    /* The first is read when it is queued, and the interrupt is cleared then. */
    start(0x78);
    poke(RX, 0);
    out(R_COMMAND, C_RXQUEUED);
    CHECK(in(R_INTSTAT) & 0x04);
    poke(RX, 0x8000);
    out(R_COMMAND, C_RXQUEUED);
    CHECK(!(in(R_INTSTAT) & 0x04));
    out(R_COMMAND, C_STOP_RDMA);
    CHECK(arrive(1, 100) == 0);
    /* The end of a chain, whatever is there. */
    poke(0, 0x8000);
    out(R_PRCDAR, 0);
    out(R_COMMAND, C_RXQUEUED);
    CHECK(in(R_INTSTAT) & 0x04);
}

static void
rx_list(int n, uint32_t control)
{
    descriptor(RX + (n * 16), 0x8000, LIST, 0x10000 | control, RX + (((n + 1) & 3) * 16));
}

static void
test_receive_lists(void)
{
    for (int lengths_first = 0; lengths_first < 2; lengths_first++) {
        uint32_t form = lengths_first ? 0x20000 : 0;

        start(0x78);
        poke(LIST, 2);
        poke(LIST + (lengths_first ? 8 : 4), FRAG);
        poke(LIST + (lengths_first ? 4 : 8), 30);
        poke(LIST + (lengths_first ? 16 : 12), FRAG + 0x1000);
        poke(LIST + (lengths_first ? 12 : 16), 90);
        rx_list(0, form);
        CHECK(arrive(1, 100) == 1);
        CHECK(rx_status(0) == ((104 << 16) | 0x1001));
        CHECK(!memcmp(&mem[FRAG], frame(1), 30) && (mem[FRAG + 30] == 0));
        CHECK(!memcmp(&mem[FRAG + 0x1000], frame(1) + 30, 70) && (mem[FRAG + 0x1000 + 74] == 0));
        memcpy(&mem[FRAG + 30], &mem[FRAG + 0x1000], 74);
        CHECK(is_whole(&mem[FRAG], 1, 100));
        mem[FRAG + 30] = 0;

        /* Not from the start of the frame. */
        rx_list(1, form | 14);
        CHECK(arrive(2, 130) == 1);
        CHECK(rx_status(1) == ((134 << 16) | 0x1001));
        CHECK(!memcmp(&mem[FRAG], frame(2) + 14, 30));
        CHECK(!memcmp(&mem[FRAG + 0x1000], frame(2) + 44, 86));
        rx_list(2, form | 200);
        CHECK(arrive(3, 100) == 1);
        CHECK(rx_status(2) == ((104 << 16) | 0x1001));
        CHECK(!memcmp(&mem[FRAG], frame(2) + 14, 30));
        CHECK(in(R_PRCDAR) == (RX + 48));

        /* Too small: this clears RXQUEUED. */
        rx_buffer(0, 0x600);
        rx_list(3, form);
        CHECK(arrive(4, 121) == 1);
        CHECK((rx_status(3) & 0xF000) == 0x3000);
        CHECK(!memcmp(&mem[FRAG + 0x1000], frame(4) + 30, 90) && (mem[FRAG + 0x1000 + 90] == 0));
        CHECK((in(R_INTSTAT) & 0x05) == 0x01);
        CHECK(arrive(5, 100) == 0);
        CHECK(rx_status(0) == 0x8000);
        out(R_COMMAND, C_RXQUEUED);
        CHECK(arrive(5, 100) == 1);
        CHECK(!memcmp(rx_data(0), frame(5), 100));
    }

    /* A list of more than there can be. */
    start(0x78);
    poke(LIST, 0xFFFFFFFF);
    for (int i = 0; i < 100; i++) {
        poke(LIST + 4 + (i * 8), FRAG + i);
        poke(LIST + 8 + (i * 8), 1);
    }
    rx_list(0, 0);
    CHECK(arrive(1, 100) == 1);
    CHECK((rx_status(0) & 0xF000) == 0x3000);
    CHECK(!memcmp(&mem[FRAG], frame(1), 63) && (mem[FRAG + 63] == 0));
}

static int
passes(uint32_t rxcon, const char *dest)
{
    uint8_t buf[60] = { 0 };

    start(0x78);
    out(R_RXCON, rxcon);
    memcpy(buf, dest, 6);
    CHECK(net_rx(dev, buf, sizeof(buf)) == 1);
    return !(rx_status(0) & 0x8000);
}

static void
test_filter(void)
{
    static const char own[]       = "\x00\xE0\x29\x12\x34\x56";
    static const char other[]     = "\x00\xE0\x29\x12\x34\x57";
    static const char broadcast[] = "\xFF\xFF\xFF\xFF\xFF\xFF";
    /* The order of the bits is from the drivers of NetBSD and FreeBSD. */
    static const struct {
        const char *addr;
        int         bit;
    } groups[] = {
        { "\x01\x00\x5E\x00\x00\x01", 31 },
        { "\x01\x00\x5E\x7F\x12\x34", 49 },
        { "\x33\x33\x00\x00\x00\x01", 62 },
        { "\x01\x80\xC2\x00\x00\x00", 25 },
        { "\x09\x00\x07\xFF\xFF\xFF", 63 }
    };

    CHECK(passes(0x00, own));
    CHECK(!passes(0x0C, other));
    CHECK(passes(0x20, other));
    CHECK(passes(0x20, own));
    CHECK(passes(0x10, other));

    CHECK(passes(0x04, broadcast));
    CHECK((rx_status(0) & 0x30) == 0x20);
    CHECK(!passes(0x28, broadcast));

    CHECK(!passes(0x2C, groups[0].addr)); /* only what is in the table */
    for (size_t i = 0; i < (sizeof(groups) / sizeof(groups[0])); i++) {
        for (int bit = 0; bit < 64; bit++) {
            uint8_t buf[60] = { 0 };

            start(0x78);
            out(R_MC0 + ((bit >> 4) * 4), 1 << (bit & 15));
            memcpy(buf, groups[i].addr, 6);
            CHECK(net_rx(dev, buf, sizeof(buf)) == 1);
            CHECK(!(rx_status(0) & 0x8000) == (bit == groups[i].bit));
            if (bit != groups[i].bit)
                continue;
            CHECK((rx_status(0) & 0x30) == 0x10);
            /* Nor with the table off. */
            out(R_RXCON, 0x04);
            CHECK(net_rx(dev, buf, sizeof(buf)) == 1);
            CHECK(rx_status(1) == 0x8000);
        }
    }

    /* The table can have the broadcasts as well. */
    start(0x78);
    out(R_RXCON, 0x08);
    for (int i = 0; i < 4; i++)
        out(R_MC0 + (i * 4), 0xFFFF);
    CHECK(net_rx(dev, (uint8_t *) memset(frame(1), 0xFF, 6), 60) == 1);
    CHECK((rx_status(0) & 0x8030) == 0x10);

    /* One that does not pass is not in the way of the next. */
    start(0x78);
    CHECK(net_rx(dev, (uint8_t *) memcpy(frame(1), other, 6), 60) == 1);
    CHECK(arrive(2, 100) == 1);
    CHECK(!memcmp(rx_data(0), frame(2), 100));
}

static void
test_transmit(void)
{
    start(0x78);
    transmit(1, 100, 0);
    CHECK((sent == 1) && (last_len == 100) && !memcmp(last, frame(1), 100));
    /* The length is kept. */
    CHECK(peek(TX) == ((100 << 16) | 0x03));
    CHECK(in(R_TXSTAT) == 0x03);
    CHECK(in(R_PTCDAR) == (TX + 16));
    CHECK((in(R_INTSTAT) & 0xE0) == 0xC0);
    /* On demand. */
    transmit(2, 1514, 0x40000);
    CHECK((sent == 2) && (last_len == 1514) && !memcmp(last, frame(2), 1514));
    CHECK((in(R_INTSTAT) & 0xE0) == 0xE0);

    /* There is no heartbeat on real cards, in half duplex too [1]. */
    start(0x7E);
    transmit(1, 100, 0);
    CHECK((sent == 1) && (peek(TX) == ((100 << 16) | 0x03)));

    /* The chip pads short frames, */
    start(0x78);
    for (uint32_t len = 1; len <= 60; len++) {
        /* Nothing of a longer one before it is sent again. */
        memcpy(&mem[OUT + 0x800], frame(1), 100);
        descriptor(TX + 32, (100 << 16) | 0x8000, OUT + 0x800, 0x100064, TX);
        memcpy(&mem[OUT], frame(2), len);
        descriptor(TX, (len << 16) | 0x8000, OUT, 0x100000 | len, TX + 16);
        out(R_PTCDAR, TX + 32);
        out(R_COMMAND, C_TXQUEUED);
        CHECK((last_len == 60) && !memcmp(last, frame(2), len));
        for (uint32_t i = len; i < 60; i++)
            CHECK(last[i] == 0);
        CHECK(peek(TX) == ((len << 16) | 0x03));
    }
    transmit(1, 61, 0);
    CHECK(last_len == 61);
    sent = 0;
    transmit(1, 0, 0);
    CHECK(sent == 0);
    /* but not those with a CRC, which the network does not get. */
    transmit(1, 64, 0x80000);
    CHECK((last_len == 60) && !memcmp(last, frame(1), 60));
    transmit(1, 1518, 0x80000);
    CHECK((last_len == 1514) && !memcmp(last, frame(1), 1514));
    transmit(1, 1522, 0x80000);
    CHECK((last_len == 1518) && !memcmp(last, frame(1), 1518) && (sent == 3));
    transmit(1, 4, 0x80000);
    transmit(1, 1523, 0x80000);
    CHECK(sent == 3);
    transmit(1, 44, 0x80000);
    CHECK((sent == 4) && (last_len == 40));
    start(0x7A);
    transmit_own_crc(1, 104, 0);
    CHECK((rx_status(0) == ((104 << 16) | 0x1001)) && is_whole(rx_data(0), 1, 100));
    transmit(1, 13, 0);
    CHECK((rx_status(1) == ((64 << 16) | 0x1001)) && is_whole(rx_data(1), 1, 13));
    transmit_own_crc(1, 17, 0);
    CHECK(rx_status(2) == 0x8000);

    /* A chain of three, that the host then adds to. */
    start(0x78);
    for (int i = 0; i < 4; i++) {
        memcpy(&mem[OUT + (i * 0x800)], frame(i), 100);
        descriptor(TX + (i * 16), (100 << 16) | ((i < 3) ? 0x8000 : 0), OUT + (i * 0x800), 0x100064,
                   TX + (((i + 1) & 3) * 16));
    }
    out(R_COMMAND, C_TXQUEUED);
    CHECK((sent == 3) && !memcmp(last, frame(2), 100));
    CHECK(in(R_PTCDAR) == (TX + 48));
    poke(TX + 48, (100 << 16) | 0x8000);
    out(R_COMMAND, C_TXQUEUED);
    CHECK((sent == 4) && !memcmp(last, frame(3), 100));

    /* More is sent than there is, but nothing of the frame before. */
    start(0x78);
    memcpy(&mem[OUT], frame(1), 200);
    poke(0, (100 << 16) | 0x8000);
    descriptor(TX, (200 << 16) | 0x8000, OUT, 0x100000 | 200, TX + 16);
    descriptor(TX + 16, (100 << 16) | 0x8000, OUT, 0x100000 | 40, 0);
    out(R_COMMAND, C_TXQUEUED);
    CHECK((sent == 2) && (last_len == 100) && !memcmp(last, frame(1), 40) && (last[40] == 0) && (last[99] == 0));
}

static void
test_transmit_buffers(void)
{
    start(0x78);
    memcpy(&mem[OUT], frame(1), 100);
    descriptor(TX, (100 << 16) | 0x8000, OUT, 0x40000 | 40, TX + 16);
    descriptor(TX + 16, 0x8000, OUT + 40, 50, TX + 32);
    descriptor(TX + 32, 0x8000, OUT + 90, 0x100000 | 10, TX + 48);
    out(R_COMMAND, C_TXQUEUED);
    CHECK((sent == 1) && (last_len == 100) && !memcmp(last, frame(1), 100));
    CHECK(in(R_PTCDAR) == (TX + 48));
    CHECK(peek(TX) == ((100 << 16) | 0x03));
    /* Only the last one can ask for the interrupt. */
    CHECK((in(R_INTSTAT) & 0xE0) == 0xC0);

    /* The second is still the host's: wait for it. */
    for (int again = 0; again < 3; again++) {
        start(0x78);
        memcpy(&mem[OUT], frame(1), 100);
        descriptor(TX, (100 << 16) | 0x8000, OUT, 40, TX + 16);
        descriptor(TX + 16, 0, OUT + 40, 0x140000 | 60, TX + 32);
        out(R_COMMAND, C_TXQUEUED);
        CHECK(sent == 0);
        CHECK(peek(TX) == ((100 << 16) | 0x8000));
        CHECK(in(R_PTCDAR) == (TX + 16));
        CHECK((in(R_INTSTAT) & 0x400E0) == 0x80);
        out(R_COMMAND, C_TXQUEUED);
        CHECK(sent == 0);
        poke(TX + 16, 0x8000);
        if (again == 0) {
            out(R_COMMAND, C_TXQUEUED);
            CHECK((sent == 1) && (last_len == 100) && !memcmp(last, frame(1), 100));
            CHECK(peek(TX) == ((100 << 16) | 0x03));
            CHECK((in(R_INTSTAT) & 0x400E0) == 0x400E0);
        } else {
            /* Nothing is left of it with another address, or after a reset. */
            if (again == 2) {
                out(R_GENCTL, 0x01);
                CHECK(in(R_INTSTAT) & 0x40000);
            }
            memcpy(&mem[OUT + 0x800], frame(2), 60);
            descriptor(TX + 0x100, (60 << 16) | 0x8000, OUT + 0x800, 0x100000 | 60, 0);
            out(R_PTCDAR, TX + 0x100);
            out(R_COMMAND, C_TXQUEUED);
            CHECK((sent == 1) && (last_len == 60) && !memcmp(last, frame(2), 60));
        }
    }

    /* A frame without an end. */
    start(0x78);
    descriptor(TX, (100 << 16) | 0x8000, OUT, 0, TX + 16);
    descriptor(TX + 16, 0x8000, OUT, 0, TX + 16);
    out(R_COMMAND, C_TXQUEUED);
    CHECK(sent <= 1);
}

static void
test_transmit_lists(void)
{
    for (int lengths_first = 0; lengths_first < 2; lengths_first++) {
        uint32_t form = lengths_first ? 0x20000 : 0;

        start(0x78);
        memcpy(&mem[OUT], frame(1), 100);
        poke(LIST, 3);
        for (int i = 0; i < 3; i++) {
            static const uint32_t at[] = { 0, 14, 64, 120 };

            poke(LIST + 4 + (i * 8) + (lengths_first ? 4 : 0), OUT + at[i]);
            poke(LIST + 4 + (i * 8) + (lengths_first ? 0 : 4), at[i + 1] - at[i]);
        }
        /* The length in the descriptor is not used then. */
        descriptor(TX, (100 << 16) | 0x8000, LIST, 0x50000 | form | 5, TX + 16);
        out(R_COMMAND, C_TXQUEUED);
        CHECK((sent == 1) && (last_len == 100) && !memcmp(last, frame(1), 100));
        CHECK((in(R_INTSTAT) & 0xE0) == 0xE0);
        CHECK(in(R_PTCDAR) == (TX + 16));

        /* It has less than is to be sent. */
        memcpy(&mem[OUT + 0x800], frame(2), 200);
        descriptor(TX + 16, (200 << 16) | 0x8000, OUT + 0x800, 0x100000 | 200, TX + 32);
        descriptor(TX + 32, (130 << 16) | 0x8000, LIST, 0x10000 | form, 0);
        out(R_COMMAND, C_TXQUEUED);
        CHECK((sent == 3) && (last_len == 130) && (last[120] == 0) && (last[129] == 0));
    }

    /* A list of more than there can be. */
    start(0x78);
    memcpy(&mem[OUT], frame(1), 100);
    poke(LIST, 0xFFFFFFFF);
    for (int i = 0; i < 100; i++) {
        poke(LIST + 4 + (i * 8), OUT + i);
        poke(LIST + 8 + (i * 8), 1);
    }
    descriptor(TX, (100 << 16) | 0x8000, LIST, 0x10000, 0);
    out(R_COMMAND, C_TXQUEUED);
    CHECK((sent == 1) && (last_len == 100) && !memcmp(last, frame(1), 63) && (last[63] == 0));

    /* A length of 0 does not make a list. */
    start(0x78);
    poke(LIST, 1);
    poke(LIST + 4, OUT);
    poke(LIST + 8, 100);
    memset(&mem[OUT], 0x55, 100);
    descriptor(TX, (100 << 16) | 0x8000, LIST, 0x100000, 0);
    out(R_COMMAND, C_TXQUEUED);
    CHECK((last_len == 100) && (last[0] == 0));
}

static void
test_transmit_giants(void)
{
    static const int sizes[] = { 1518, 1519, 1600, 9000 };

    for (int list = 0; list < 2; list++) {
        for (int i = 0; i < 4; i++) {
            uint32_t more = (sizes[i] - 1500) / 2;

            /* Sent in pieces, and followed by one that fits. */
            start(0x78);
            memcpy(&mem[OUT], frame(1), sizes[i]);
            if (list) {
                poke(LIST, 3);
                poke(LIST + 4, OUT);
                poke(LIST + 8, 1500);
                poke(LIST + 12, OUT + 1500);
                poke(LIST + 16, more);
                poke(LIST + 20, OUT + 1500 + more);
                poke(LIST + 24, sizes[i] - 1500 - more);
                descriptor(TX, ((uint32_t) sizes[i] << 16) | 0x8000, LIST, 0x10000, TX + 48);
            } else {
                descriptor(TX, ((uint32_t) sizes[i] << 16) | 0x8000, OUT, 1500, TX + 16);
                descriptor(TX + 16, 0x8000, OUT + 1500, more, TX + 32);
                descriptor(TX + 32, 0x8000, OUT + 1500 + more, 0x100000 | (sizes[i] - 1500 - more), TX + 48);
            }
            descriptor(TX + 48, (60 << 16) | 0x8000, OUT, 0x100000 | 60, TX + 64);
            out(R_COMMAND, C_TXQUEUED);
            CHECK(sent == ((sizes[i] == 1518) ? 2 : 1));
            CHECK((last_len == 60) && !memcmp(last, frame(1), 60));
            CHECK(peek(TX) == (((uint32_t) sizes[i] << 16) | 0x03));
        }
    }
    start(0x78);
    transmit(1, 1518, 0);
    CHECK((sent == 1) && (last_len == 1518) && !memcmp(last, frame(1), 1518));

    start(0x7A);
    transmit(1, 1519, 0);
    CHECK((sent == 0) && (rx_status(0) == 0x8000));
}

static void
test_loopback(void)
{
    for (uint32_t mode = 0x7A; mode <= 0x7C; mode += 2) {
        start(mode);
        transmit(1, 1514, 0x40000);
        CHECK(sent == 0);
        CHECK(peek(TX) == ((1514 << 16) | 0x03));
        CHECK(rx_status(0) == ((1518u << 16) | 0x1001));
        CHECK(!memcmp(rx_data(0), frame(1), 1514));
        CHECK((in(R_INTSTAT) & 0xE1) == 0xE1);

        /* Nothing comes from the network meanwhile. The data sheet does not say
           so, only that the chip's receiver gets what it sends. */
        CHECK(arrive(2, 100) == 1);
        CHECK(rx_status(1) == 0x8000);
        out(R_TXCON, 0x78);
        CHECK(arrive(2, 100) == 1);
        CHECK(!memcmp(rx_data(1), frame(2), 100));
    }

    /* The filter is there as well, */
    start(0x7A);
    out(R_LAN2, 0);
    transmit(1, 100, 0);
    CHECK(rx_status(0) == 0x8000);
    out(R_LAN2, 0x5634);
    /* and the receiver can be off. */
    out(R_COMMAND, C_STOP_RX);
    transmit(1, 100, 0);
    CHECK((rx_status(0) == 0x8000) && (in(R_INTSTAT) & 0x200000));
    out(R_COMMAND, C_START_RX);
    out(R_RXCON, 0x4C);
    transmit(1, 100, 0);
    CHECK((rx_status(0) == 0x8000) && (in(R_INTSTAT) & 0x200000));
    out(R_RXCON, 0x0C);

    /* All started at once. */
    start(0x7A);
    out(R_COMMAND, C_STOP_RX | C_STOP_RDMA);
    memcpy(&mem[OUT], frame(1), 100);
    descriptor(TX, (100 << 16) | 0x8000, OUT, 0x100064, 0);
    out(R_COMMAND, C_START_RX | C_RXQUEUED | C_TXQUEUED);
    CHECK(!memcmp(rx_data(0), frame(1), 100));

    /* Frames wait in the chip for descriptors. Three of these fit in 4.5 KB. */
    start(0x7A);
    out(R_COMMAND, C_STOP_RDMA);
    for (int i = 0; i < 4; i++) {
        CHECK(!(in(R_INTSTAT) & 0x08));
        transmit(i, 1500 + i, 0);
        CHECK(peek(TX) == (((1500u + i) << 16) | 0x03));
        CHECK(!(in(R_INTSTAT) & 0x200001));
    }
    CHECK(in(R_INTSTAT) & 0x08);
    out(R_TXCON, 0x78);
    CHECK(arrive(7, 100) == 0);
    poke(RX + 32, 0);
    out(R_COMMAND, C_RXQUEUED);
    CHECK((in(R_INTSTAT) & 0x200005) == 0x05);
    for (int i = 0; i < 2; i++) {
        CHECK(rx_status(i) == (((1504u + i) << 16) | 0x1001));
        CHECK(!memcmp(rx_data(i), frame(i), 1500 + i));
    }
    CHECK(arrive(7, 100) == 0);
    poke(RX + 32, 0x8000);
    out(R_COMMAND, C_RXQUEUED);
    CHECK(in(R_INTSTAT) & 0x200000);
    CHECK((rx_status(2) == ((1506u << 16) | 0x1001)) && !memcmp(rx_data(2), frame(2), 1502));
    CHECK(rx_status(3) == 0x8000);
    CHECK(arrive(7, 100) == 1);
    CHECK(!memcmp(rx_data(3), frame(7), 100));

    /* It is for the bytes, and each has its CRC. Three full ones leave 54. */
    start(0x7A);
    out(R_COMMAND, C_STOP_RDMA);
    for (int i = 0; i < 3; i++)
        transmit(i, 1514, 0);
    out(R_RXCON, 0x0E); /* and runts */
    transmit_own_crc(3, 55, 0);
    CHECK(in(R_INTSTAT) & 0x08);
    out(R_INTSTAT, 0x08);
    transmit_own_crc(3, 54, 0);
    CHECK(!(in(R_INTSTAT) & 0x08));
    transmit_own_crc(3, 10, 0);
    CHECK(in(R_INTSTAT) & 0x08);
    out(R_COMMAND, C_RXQUEUED);
    for (int i = 0; i < 3; i++)
        CHECK((rx_status(i) == ((1518u << 16) | 0x1001)) && is_whole(rx_data(i), i, 1514));
    CHECK((rx_status(3) == ((54 << 16) | 0x1001)) && !memcmp(rx_data(3), frame(3), 50));
    CHECK((crc_state(rx_data(3), 54) == 0xC704DD7B) && (rx_data(3)[54] == 0));
    CHECK(in(R_INTSTAT) & 0x200000);

    /* So there is room for 72 of the shortest. */
    start(0x7A);
    out(R_COMMAND, C_STOP_RDMA);
    for (int i = 0; i < 73; i++) {
        CHECK(!(in(R_INTSTAT) & 0x08));
        transmit(i, 60, 0);
    }
    CHECK(in(R_INTSTAT) & 0x08);
    for (int i = 0; i < 72; i += 4) {
        CHECK(!(in(R_INTSTAT) & 0x200000));
        for (int j = 0; j < 4; j++)
            rx_buffer(j, 0x600);
        out(R_COMMAND, C_RXQUEUED);
        for (int j = 0; j < 4; j++)
            CHECK((rx_status(j) == ((64 << 16) | 0x1001)) && is_whole(rx_data(j), i + j, 60));
    }
    CHECK(in(R_INTSTAT) & 0x200000);

    /* None is left after a reset. */
    start(0x7A);
    out(R_COMMAND, C_STOP_RDMA);
    transmit(1, 100, 0);
    CHECK(!(in(R_INTSTAT) & 0x200000));
    start(0x7A);
    CHECK((in(R_INTSTAT) & 0x200001) == 0x200000);
    CHECK(rx_status(0) == 0x8000);

    /* Full duplex has both bits set, and is not a loopback. */
    start(0x7E);
    transmit(1, 100, 0);
    CHECK((sent == 1) && (rx_status(0) == 0x8000));
}

static void
test_interrupts(void)
{
    start(0x7A);
    transmit(1, 100, 0x40000);
    CHECK(in(R_INTSTAT) == 0x2400E1);
    CHECK(!irq);
    out(R_INTMASK, 0x02);
    CHECK(!irq && !(in(R_INTSTAT) & 0x10000));
    out(R_INTMASK, 0x20);
    CHECK(irq && (in(R_INTSTAT) & 0x10000));
    /* "Active" does not depend on the enable bit. */
    out(R_GENCTL, 0x10);
    CHECK(!irq && (in(R_INTSTAT) & 0x10000));
    out(R_GENCTL, 0x12);
    CHECK(irq);
    out(R_INTSTAT, 0x01);
    CHECK(irq && (in(R_INTSTAT) == 0x2500E0));
    out(R_INTSTAT, 0x20);
    CHECK(!irq && (in(R_INTSTAT) == 0x2400C0));
    /* The state is not acknowledged, and makes no interrupt. */
    out(R_INTMASK, 0xFFFF0000);
    out(R_INTSTAT, 0xFFFFFFFF);
    CHECK(!irq && (in(R_INTSTAT) == 0x240000));

    /* Idle with the receiver and its DMA stopped. */
    out(R_COMMAND, C_STOP_RX);
    CHECK(!(in(R_INTSTAT) & 0x20000));
    out(R_COMMAND, C_STOP_RDMA);
    CHECK(in(R_INTSTAT) == 0x260000);
    out(R_COMMAND, C_START_RX);
    CHECK(!(in(R_INTSTAT) & 0x20000));

    /* By software, whatever the enable bit and the mask are. */
    out(R_INTMASK, 0);
    out(R_GENCTL, 0x14);
    CHECK(irq && (in(R_GENCTL) & 0x04) && !(in(R_INTSTAT) & 0x10000));
    out(R_INTSTAT, 0xFFFF);
    CHECK(irq);
    out(R_GENCTL, 0x10);
    CHECK(!irq);
}

static void
test_interrupt_line(void)
{
    /* It follows a frame that arrives at once, with no access to a register. */
    start(0x78);
    out(R_INTMASK, 0x01);
    CHECK(!irq);
    CHECK(arrive(1, 100) == 1);
    CHECK(irq);
    out(R_INTSTAT, 0x01);
    CHECK(!irq);
    out(R_INTMASK, 0x04);
    poke(RX + 32, 0);
    CHECK(arrive(2, 100) == 1);
    CHECK(irq);
    out(R_COMMAND, C_RXQUEUED);
    CHECK(irq);
    out(R_INTSTAT, 0x04);
    CHECK(!irq);

    /* So does one for which there are too few descriptors. */
    start(0x78);
    rx_buffer(0, 40);
    poke(RX + 16, 0);
    out(R_INTMASK, 0x04);
    CHECK(!irq);
    CHECK(arrive(1, 100) == 0);
    CHECK(irq);
    poke(RX + 16, 0x8000);
    out(R_COMMAND, C_RXQUEUED);
    CHECK(!irq);

    /* And one that is sent, or that waits for the rest of it. */
    for (int bit = 0x20; bit <= 0x80; bit <<= 1) {
        start(0x78);
        out(R_INTMASK, bit);
        transmit(1, 100, 0x40000);
        CHECK(irq);
        out(R_INTSTAT, bit ^ 0xFF);
        CHECK(irq);
        out(R_INTSTAT, bit);
        CHECK(!irq);
    }
    start(0x78);
    out(R_INTMASK, 0x80);
    descriptor(TX, (100 << 16) | 0x8000, OUT, 40, TX + 16);
    descriptor(TX + 16, 0, OUT, 0x100000 | 60, 0);
    out(R_COMMAND, C_TXQUEUED);
    CHECK(irq);

    /* It is not set again while it is on. */
    start(0x78);
    out(R_INTMASK, 0x01);
    irq_changes = 0;
    CHECK(arrive(1, 100) == 1);
    CHECK(arrive(2, 100) == 1);
    CHECK(irq_changes == 1);
}

/* A list of three, with the card's register in the middle for 4 bytes. */
static void
register_list(uint32_t reg, uint32_t len)
{
    poke(LIST, 3);
    poke(LIST + 4, FRAG);
    poke(LIST + 8, 20);
    poke(LIST + 12, MMIO + reg);
    poke(LIST + 16, 4);
    poke(LIST + 20, FRAG + 0x100);
    poke(LIST + 24, len - 24);
}

static void
test_own_registers(void)
{
    static const uint32_t regs[][2] = {
        { R_COMMAND, C_TXQUEUED | C_RXQUEUED | C_STOP_RX },
        { R_GENCTL,  0x01                                      },
        { R_PRCDAR,  0x1234                                    },
        { R_PTCDAR,  0x1234                                    },
        { R_TXCON,   0x78                                      },
        { R_INTSTAT, 0xFFFF                                    }
    };
    uint8_t *buf;

    /* What the card writes to its own registers does nothing. */
    for (size_t i = 0; i < (sizeof(regs) / sizeof(regs[0])); i++) {
        for (int held = 0; held < 2; held++) {
            start(0x7A);
            if (held)
                out(R_COMMAND, C_STOP_RDMA);
            register_list(regs[i][0], 1500);
            rx_list(0, 0);
            buf = frame(1);
            memcpy(&buf[20], &regs[i][1], 4);
            memcpy(&mem[OUT], buf, 100);
            /* Two that would go round for ever. */
            descriptor(TX, (100 << 16) | 0x8000, OUT, 0x100064, TX + 16);
            descriptor(TX + 16, (100 << 16) | 0x8000, OUT, 0x100064, TX);
            out(R_COMMAND, C_TXQUEUED);
            CHECK(in(R_PTCDAR) == TX);
            if (held) {
                CHECK(!(in(R_INTSTAT) & 0x200001));
                out(R_COMMAND, C_RXQUEUED);
            }
            CHECK((in(R_INTSTAT) & 0x2000E1) == 0x2000C1);
            CHECK(in(R_GENCTL) == 0x12);
            CHECK(in(R_TXCON) == 0x3C7A);
            CHECK(in(R_PRCDAR) == (RX + 32));
            CHECK(rx_status(0) == ((104 << 16) | 0x1001));
            CHECK(rx_status(1) == ((104 << 16) | 0x1001));
            CHECK(!memcmp(&mem[FRAG], buf, 20) && !memcmp(&mem[FRAG + 0x100], buf + 24, 76));
            /* The host can write them again. */
            CHECK(arrive(2, 100) == 1);
            out(R_TXCON, 0x78);
            CHECK(arrive(2, 100) == 1);
            CHECK(!memcmp(rx_data(2), frame(2), 100));
        }
    }

    /* The same in a plain buffer, and for the status of either kind. */
    start(0x78);
    descriptor(RX, 0x8000, MMIO + R_COMMAND, 0x40, RX + 16);
    buf = frame(1);
    CHECK(arrive(1, 100) == 1);
    CHECK((rx_status(0) == ((104 << 16) | 0x1001)) && !memcmp(rx_data(1), frame(1) + 64, 36));
    CHECK(in(R_PRCDAR) == (RX + 32));
    CHECK((in(R_GENCTL) == 0x12) && (in(R_LAN0) == 0xE000));

    /* It gets nothing from them either, and reading does not change them. The
       descriptors are all ones then, and lead to an address without memory,
       so the test takes a list and a buffer. */
    start(0x78);
    memcpy(&mem[OUT], frame(1), 100);
    descriptor(TX, (100 << 16) | 0x8000, MMIO + R_LAN0, 4, TX + 16);
    descriptor(TX + 16, 0x8000, OUT + 4, 0x100000 | 96, 0);
    out(R_COMMAND, C_TXQUEUED);
    CHECK((sent == 1) && !memcmp(last, "\xFF\xFF\xFF\xFF", 4) && !memcmp(last + 4, frame(1) + 4, 96));

    /* The same for the number of fragments in a list. This register has 0. */
    no_memory = true;
    start(0x78);
    rx_list(0, 0);
    poke(RX + 4, MMIO + R_MC0);
    CHECK(arrive(1, 100) == 1);
    CHECK(rx_status(0) == ((104 << 16) | 0x1001));
    descriptor(TX, (100 << 16) | 0x8000, MMIO + R_MC0, 0x10000, 0);
    out(R_COMMAND, C_TXQUEUED);
    CHECK((sent == 1) && (last[0] == 0xFF) && (last[99] == 0xFF));

    /* The status of a descriptor that is there does nothing either. */
    for (uint32_t reg = 0; reg < 0x100; reg += 4) {
        static const uint32_t kept[] = {
            R_INTMASK, R_GENCTL, R_NVCTL, R_EECTL, R_PBLCNT, R_TEST1, R_CRCCNT, R_ALICNT,
            R_MPCNT, R_MIICTRL, R_MIIDATA, R_MIICFG, R_IPG, R_LAN0, R_LAN1, R_LAN2, R_IDCHK,
            R_MC0, R_MC1, R_MC2, R_MC3, R_RXCON, R_TXCON, R_TXTEST, R_RXTHR, R_ETXTHR
        };
        uint32_t before[sizeof(kept) / sizeof(kept[0])];

        for (int tx = 0; tx < 2; tx++) {
            start(0x78);
            for (size_t i = 0; i < (sizeof(kept) / sizeof(kept[0])); i++)
                before[i] = in(kept[i]);
            out(tx ? R_PTCDAR : R_PRCDAR, MMIO + reg);
            if (tx) {
                out(R_COMMAND, C_TXQUEUED);
                CHECK(in(R_TXSTAT) == 0x03);
                CHECK((in(R_INTSTAT) & 0xFFFF) == 0xE0);
            } else {
                CHECK(arrive(1, 100) == 1);
                CHECK(in(R_PRSTAT) == ((104 << 16) | 0x1001));
                CHECK((in(R_INTSTAT) & 0xFFFF) == 0x01);
            }
            for (size_t i = 0; i < (sizeof(kept) / sizeof(kept[0])); i++)
                CHECK(in(kept[i]) == before[i]);
        }
    }
    no_memory = false;
}

static void
test_windows(void)
{
    /* SMC's driver for Windows for Workgroups 3.11 sets the card up so. It
       turns early receive on, which makes no difference here, and has a list
       in each descriptor. */
    start(0x78);
    out(R_GENCTL, 0x112);
    out(R_RXCON, 0x8D);
    out(R_RXTHR, 0xFE0);
    out(R_INTMASK, 0x0F0083D9);
    for (int i = 0; i < 4; i++) {
        uint32_t list = LIST + (i * 0x100);

        poke(list, 2);
        poke(list + 4, IN + (i * 0x800));
        poke(list + 8, 256);
        poke(list + 12, FRAG + (i * 0x800));
        poke(list + 16, 1280);
        descriptor(RX + (i * 16), 0x8000, list, 0x10000, RX + (((i + 1) & 3) * 16));
    }
    out(R_COMMAND, C_START_RX | C_RXQUEUED);
    CHECK(!irq);
    for (int i = 0; i < 9; i++) {
        int      n   = i & 3;
        uint32_t len = 60 + (i * 180);

        CHECK(arrive(i, len) == 1);
        CHECK(irq && ((in(R_INTSTAT) & 0x1FFFF) == 0x10001));
        CHECK(rx_status(n) == (((len + 4) << 16) | 0x1001));
        CHECK(!memcmp(rx_data(n), frame(i), (len < 256) ? len : 256));
        CHECK((len <= 256) || !memcmp(&mem[FRAG + (n * 0x800)], frame(i) + 256, len - 256));
        out(R_INTSTAT, 0x01);
        CHECK(!irq);
        poke(RX + (n * 16), 0x8000);
        out(R_COMMAND, C_RXQUEUED);
    }

    memcpy(&mem[OUT], frame(1), 1514);
    poke(LIST + 0x800, 3);
    poke(LIST + 0x804, OUT);
    poke(LIST + 0x808, 14);
    poke(LIST + 0x80C, OUT + 14);
    poke(LIST + 0x810, 1000);
    poke(LIST + 0x814, OUT + 1014);
    poke(LIST + 0x818, 500);
    descriptor(TX, (1514u << 16) | 0x8000, LIST + 0x800, 0x10000, TX + 16);
    out(R_COMMAND, C_TXQUEUED);
    CHECK((sent == 1) && (last_len == 1514) && !memcmp(last, frame(1), 1514));
    CHECK(irq && ((in(R_INTSTAT) & 0x1FFFF) == 0x100C0));
    out(R_INTSTAT, 0xC0);
    CHECK(!irq);
}

static void
test_most_frames(void)
{
    /* The chip has no such limit. It is for descriptors in what is no RAM,
       which stay the card's. */
    start(0x78);
    for (int i = 0; i < 300; i++)
        descriptor(IN + (i * 16), (60 << 16) | 0x8000, OUT, 0x10003C, IN + (((i + 1) % 300) * 16));
    out(R_PTCDAR, IN);
    out(R_COMMAND, C_TXQUEUED);
    CHECK(sent == 256);
    CHECK(in(R_PTCDAR) == (IN + 0x1000));
    out(R_COMMAND, C_TXQUEUED);
    CHECK(sent == 300);
}

static void
test_most_descriptors(void)
{
    /* A frame can have one for each of its bytes, */
    start(0x78);
    memcpy(&mem[OUT], frame(1), 1518);
    for (int i = 0; i < 1522; i++)
        descriptor(IN + (i * 16), 0x8000, FRAG + i, 1, IN + ((i + 1) * 16));
    out(R_PRCDAR, IN);
    CHECK((arrive(1, 1518) == 1) && (peek(IN) == ((1522u << 16) | 0x1001)));
    CHECK(is_whole(&mem[FRAG], 1, 1518) && (in(R_PRCDAR) == (IN + (1522 * 16))));
    for (int i = 0; i < 1518; i++)
        descriptor(IN + (i * 16), (1518u << 16) | 0x8000, OUT + i, 1, IN + ((i + 1) * 16));
    poke(IN + (1518 * 16), 0);
    out(R_PTCDAR, IN);
    out(R_COMMAND, C_TXQUEUED);
    CHECK((sent == 1) && (last_len == 1518) && !memcmp(last, frame(1), 1518));
    CHECK(in(R_PTCDAR) == (IN + (1518 * 16)));

    /* and more, if some are empty. */
    start(0x78);
    for (int i = 0; i < 3000; i++)
        descriptor(IN + (i * 16), 0x8000, FRAG + i, i == 2999 ? 200 : 0, IN + ((i + 1) * 16));
    out(R_PRCDAR, IN);
    CHECK((arrive(1, 100) == 1) && (peek(IN) == ((104 << 16) | 0x1001)) && is_whole(&mem[FRAG + 2999], 1, 100));
    memcpy(&mem[OUT], frame(1), 100);
    for (int i = 0; i < 3000; i++)
        descriptor(IN + (i * 16), (100 << 16) | 0x8000, OUT, i == 2999 ? 100 : 0, IN + ((i + 1) * 16));
    poke(IN + (3000 * 16), 0);
    out(R_PTCDAR, IN);
    out(R_COMMAND, C_TXQUEUED);
    CHECK((sent == 1) && (last_len == 100) && !memcmp(last, frame(1), 100));

    /* One that does not fit in the whole ring is not cut, and is not told to be
       intact. It waits for a larger one. */
    for (int size = 0; size <= 26; size++) {
        start(0x78);
        for (int i = 0; i < 4; i++)
            rx_buffer(i, size);
        CHECK(arrive(1, 100) == (size == 26));
        CHECK((rx_status(0) == 0x8000) == (size < 26));
        CHECK(in(R_PRCDAR) == RX);
        if (size == 26)
            continue;
        CHECK((in(R_COMMAND) == 0x00) && ((in(R_INTSTAT) & 0x05) == 0x04));
        rx_buffer(3, 0x600);
        out(R_COMMAND, C_RXQUEUED);
        CHECK((arrive(1, 100) == 1) && (rx_status(0) == ((104 << 16) | 0x1001)));
    }
    /* Nor does an endless chain without buffers hang, that does not go back to
       the first, nor one for a frame that is sent. */
    start(0x78);
    rx_buffer(0, 10);
    descriptor(RX + 16, 0x8000, 0, 0, RX + 16);
    CHECK((arrive(1, 100) == 0) && (rx_status(0) == 0x8000) && (in(R_COMMAND) == 0x00) && (in(R_INTSTAT) & 0x04));
    descriptor(TX, (100 << 16) | 0x8000, OUT, 10, TX + 16);
    descriptor(TX + 16, 0x8000, OUT, 0, TX + 16);
    out(R_COMMAND, C_TXQUEUED);
    CHECK((sent == 0) && (peek(TX) == ((100 << 16) | 0x8000)) && ((in(R_INTSTAT) & 0x400C0) == 0x80));
    memcpy(&mem[OUT + 10], frame(1) + 10, 90);
    memcpy(&mem[OUT], frame(1), 10);
    descriptor(TX + 16, 0x8000, OUT + 10, 0x100000 | 90, 0);
    out(R_COMMAND, C_TXQUEUED);
    CHECK((sent == 1) && (last_len == 100) && !memcmp(last, frame(1), 100));
}

static void
test_mii(void)
{
    /* 60 and 96 bit times, or what is written. */
    start(0x78);
    CHECK(in(R_IPG) == 0x3C60);
    out(R_IPG, 0x1234);
    CHECK(in(R_IPG) == 0x1234);

    CHECK(phy_read(3, 1) == 0x782D);
    CHECK(in(R_MIICTRL) == ((3 << 9) | (1 << 4) | 8));
    CHECK(!(in(R_MIICTRL) & 8));
    phy_write(3, 4, 0x0061);
    CHECK(!(in(R_MIICTRL) & 3));
    CHECK(phy_read(3, 4) == 0x0061);
    phy_write(4, 4, 0x01E1);
    CHECK(phy_read(3, 4) == 0x0061);

    /* The bits that can be written. For 0, those of BMCR that act are out, as
       is the one of 31 that isolates the PHY. SMC's drivers write 27, for
       which there is nothing in the data sheet. */
    for (int reg = 0; reg < 32; reg++) {
        static const uint16_t masks[32] = {
            [0] = 0x61FF, [2] = 0xFFFF, [3] = 0xFFFF, [4] = 0x21FF, [17] = 0x1907, [27] = 0xFFFF, [30] = 0x807F, [31] = 0xAF43
        };
        uint16_t out_of = (reg == 0) ? 0x9E00 : ((reg == 31) ? 0x0020 : 0);
        uint16_t rest;

        phy_write(3, 0, 0x8000);
        phy_read(3, 6);
        rest = phy_read(3, reg);
        phy_write(3, reg, 0xFFFF & ~out_of);
        if (reg == 0) /* 100 Mbit/s in full duplex, without a negotiation */
            CHECK(phy_read(3, 0) == 0x61FF);
        else
            CHECK(phy_read(3, reg) == (rest | masks[reg]));
        phy_write(3, reg, 0x0000);
        CHECK(phy_read(3, reg) == ((reg == 0) ? 0 : (rest & ~masks[reg])));
    }
    phy_write(3, 0, 0x8000);

    /* There is no other PHY. */
    for (int phy = 0; phy < 32; phy++) {
        if (phy == 3)
            continue;
        CHECK(phy_read(phy, 2) == 0xFFFF);
        CHECK(!(in(R_MIICTRL) & 0x0B));
    }
    out(R_MIICTRL, (4 << 9) | (2 << 4) | 0x09);
    CHECK(!(in(R_MIICTRL) & 0x08));

    /* Both of these are over at once. */
    phy_write(3, 27, 0x5555);
    phy_write(3, 4, 0x0061);
    phy_write(3, 0, 0x9000);
    CHECK((phy_read(3, 0) == 0x3000) && (phy_read(3, 4) == 0x01E1) && (phy_read(3, 27) == 0x003E));
    phy_write(3, 0, 0x1200);
    CHECK(phy_read(3, 0) == 0x3000);

    /* GENCTL resets it as well, and a soft reset alone does not. */
    phy_write(3, 4, 0x0061);
    out(R_GENCTL, 0x01);
    CHECK(phy_read(3, 4) == 0x0061);
    out(R_GENCTL, 0x4001);
    CHECK(phy_read(3, 4) == 0x01E1);
    CHECK(in(R_GENCTL) == 0x100);
    /* SMC's drivers and NetBSD also do so without a soft reset. */
    phy_write(3, 4, 0x0061);
    out(R_IPG, 0x1234);
    out(R_GENCTL, 0x4000);
    out(R_GENCTL, 0x0000);
    CHECK((phy_read(3, 4) == 0x01E1) && (in(R_IPG) == 0x1234));
    out(R_IPG, 0x3C60);

    /* Two bits are read-only, and are so on real cards [1]. The data sheet has
       bit 3 tell of a PHY, but FreeBSD takes it for one of 10BASE-2. */
    out(R_MIICFG, 0x1B);
    CHECK(in(R_MIICFG) == 0x17);
}

static void
test_link(void)
{
    /* A loss of the link shows until it is read. */
    link_state(card.card_drv, NET_LINK_DOWN);
    CHECK(phy_read(3, 1) == 0x7809);
    CHECK(phy_read(3, 1) == 0x7809);
    CHECK((phy_read(3, 5) == 0x0001) && (phy_read(3, 6) == 0));
    link_state(card.card_drv, 0);
    CHECK(phy_read(3, 1) == 0x7829);
    CHECK(phy_read(3, 1) == 0x782D);
    CHECK((phy_read(3, 5) == 0x41E1) && (phy_read(3, 6) == 3) && (phy_read(3, 6) == 1));
    link_state(card.card_drv, NET_LINK_DOWN);
    link_state(card.card_drv, 0);
    CHECK(phy_read(3, 1) == 0x7829);
    CHECK(phy_read(3, 1) == 0x782D);

    /* It stays down over both resets, */
    link_state(card.card_drv, NET_LINK_DOWN);
    phy_write(3, 0, 0x8000);
    CHECK(phy_read(3, 1) == 0x7809);
    hard_reset();
    CHECK(phy_read(3, 1) == 0x7809);
    link_state(card.card_drv, 0);
    phy_read(3, 1);

    /* is off with the PHY, and needs no negotiation. */
    phy_write(3, 0, 0x1800);
    CHECK(phy_read(3, 1) == 0x7809);
    phy_write(3, 0, 0x2100);
    phy_read(3, 1);
    CHECK((phy_read(3, 1) == 0x780D) && (phy_read(3, 5) == 0x0001) && (phy_read(3, 6) == 0));
    phy_write(3, 0, 0x8000);
    CHECK(phy_read(3, 1) == 0x782D);

    /* It is also off for a PHY that is isolated, in either way. */
    for (int reg = 0; reg < 32; reg += 31) {
        uint16_t val = phy_read(3, reg);

        phy_read(3, 1);
        phy_write(3, reg, val | (reg ? 0x0020 : 0x0400));
        CHECK((phy_read(3, 1) == 0x7809) && (phy_read(3, 1) == 0x7809) && ((phy_read(3, 31) & 0x101C) == 0));
        phy_write(3, reg, val);
        CHECK((phy_read(3, 1) == 0x7829) && (phy_read(3, 1) == 0x782D) && (phy_read(3, 31) == 0x1DD8));
    }
    phy_write(3, 0, 0x2400);
    CHECK((phy_read(3, 1) == 0x7809) && (phy_read(3, 31) == 0x0DDC));
    phy_write(3, 0, 0x8000);

    /* The network tells a card that starts without. */
    smc_epic100_device.close(dev);
    CHECK((closed == 1) && (freed == dev));
    setup();
    CHECK(phy_read(3, 1) == 0x782D);
    link_state(card.card_drv, NET_LINK_DOWN);
    CHECK(phy_read(3, 1) == 0x7809);
    start(0x78);
    transmit(1, 100, 0);
    CHECK((arrive(1, 100) == 1) && (rx_status(0) == 0x8000) && (sent == 0));
    link_state(card.card_drv, 0);
}

/* The registers of real cards, as epic-diag read them, one after the other. */
static void
test_phy_dumps(void)
{
    static const uint16_t dumps[3][32] = {
        /* SMC9432TX without a link */
        {
            0x3000, 0x7809, 0x0181, 0x4401, 0x01E1, 0x0001, 0x0000, 0xFFFF,
            0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF,
            0x0040, 0x0018, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF,
            0xFFFF, 0xFFFF, 0xFFFF, 0x003E, 0xFFFF, 0x0010, 0x0000, 0x0DC0
        },
        /* SMC9432TX with a partner that does not negotiate, at 100 Mbit/s */
        {
            0x3000, 0x782D, 0x0181, 0x4401, 0x01E1, 0x0081, 0x0000, 0xFFFF,
            0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF,
            0x0040, 0x0018, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF,
            0xFFFF, 0xFFFF, 0xFFFF, 0x003E, 0xFFFF, 0x0040, 0x0000, 0x1DC8
        },
        /* SMC9432BTX, in full duplex after a negotiation. January 1999. */
        {
            0x3000, 0x782D, 0x0181, 0x4401, 0x01E1, 0x41E1, 0x0003, 0xFFFF,
            0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF,
            0x0040, 0x0018, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF,
            0xFFFF, 0xFFFF, 0xFFFF, 0x003E, 0xFFFF, 0x0048, 0x0000, 0x1DD8
        }
    };

    phy_write(3, 0, 0x8000);
    phy_read(3, 1);
    for (int reg = 0; reg < 32; reg++)
        CHECK(phy_read(3, reg) == dumps[2][reg]);

    /* Linux had written 1200h to BMCR before these were read. */
    link_state(card.card_drv, NET_LINK_DOWN);
    for (int i = 0; i < 2; i++) {
        phy_write(3, 0, i ? 0x1200 : 0x8000);
        for (int reg = 0; reg < 32; reg++)
            CHECK(phy_read(3, reg) == dumps[0][reg]);
    }
    /* Nor does BMCR keep the speed of a link that is lost. */
    link_state(card.card_drv, 0);
    phy_write(3, 4, 0x0061);
    phy_write(3, 0, 0x1200);
    CHECK(phy_read(3, 0) == 0x1000);
    link_state(card.card_drv, NET_LINK_DOWN);
    CHECK(phy_read(3, 0) == 0x3000);
    /* What is set without a negotiation stays. */
    phy_write(3, 0, 0x0100);
    CHECK(phy_read(3, 0) == 0x0100);

    /* The partner here always negotiates. Without the bits of its abilities
       and that it did, the second is the same as with only 100BASE-TX. */
    link_state(card.card_drv, 0);
    phy_write(3, 4, 0x0081);
    phy_write(3, 0, 0x1200);
    phy_read(3, 1);
    phy_read(3, 6);
    for (int reg = 0; reg < 32; reg++) {
        uint16_t out_of = (reg == 4) ? 0x0160 : ((reg == 5) ? 0x4160 : ((reg == 6) ? 0x0001 : ((reg == 29) ? 0x0008 : 0)));

        CHECK((phy_read(3, reg) & ~out_of) == (dumps[1][reg] & ~out_of));
    }
    phy_write(3, 0, 0x8000);
}

/* What a negotiation ends with, or what is set without one. */
static void
test_phy_modes(void)
{
    static const uint16_t modes[][4] = {
        /* ANAR, BMCR as written and read, and register 31 */
        { 0x01E1, 0x1000, 0x3000, 0x1DD8 },
        { 0x00E1, 0x1000, 0x3000, 0x1DC8 },
        { 0x0061, 0x3000, 0x1000, 0x1DD4 },
        { 0x0021, 0x3000, 0x1000, 0x1DC4 },
        { 0x0001, 0x1000, 0x3000, 0x0DC0 },
        { 0x01E1, 0x2100, 0x2100, 0x0DD8 },
        { 0x01E1, 0x2000, 0x2000, 0x0DC8 },
        { 0x01E1, 0x0100, 0x0100, 0x0DD4 },
        { 0x01E1, 0x0000, 0x0000, 0x0DC4 }
    };

    for (size_t i = 0; i < (sizeof(modes) / sizeof(modes[0])); i++) {
        bool link = (modes[i][3] & 0x1C) != 0;

        start(0x78);
        phy_write(3, 0, 0x8000);
        phy_write(3, 4, modes[i][0]);
        phy_write(3, 0, modes[i][1]);
        CHECK(phy_read(3, 0) == modes[i][2]);
        CHECK(phy_read(3, 31) == modes[i][3]);
        phy_read(3, 1);
        CHECK(phy_read(3, 1) == (0x7809 | (link ? 0x04 : 0) | ((modes[i][3] & 0x1000) ? 0x20 : 0)));
        transmit(1, 100, 0);
        CHECK(sent == link);
    }

    /* Without a mode in common, there is still what the partner can do. Dumps
       of June and November 1999 have that with no link: 5 as 4081h or 40A1h,
       6 as 3 and then 1, 29 as 0018h, and 31 as 0DC0h. */
    phy_write(3, 0, 0x8000);
    phy_write(3, 4, 0x0001);
    phy_write(3, 0, 0x1200);
    phy_read(3, 1);
    CHECK((phy_read(3, 0) == 0x3000) && (phy_read(3, 1) == 0x7809) && (phy_read(3, 5) == 0x41E1));
    CHECK(phy_read(3, 29) == 0x001A);
    CHECK((phy_read(3, 6) == 3) && (phy_read(3, 29) == 0x0018) && (phy_read(3, 31) == 0x0DC0));
    phy_write(3, 31, 0x0040);
    CHECK((phy_read(3, 6) == 1) && (phy_read(3, 5) == 0x41E1));
    /* Another negotiation gets its page again. */
    phy_write(3, 0, 0x1200);
    CHECK((phy_read(3, 6) == 3) && (phy_read(3, 6) == 1));
    /* It has none if it is not heard. */
    phy_write(3, 31, 0x0020);
    CHECK((phy_read(3, 5) == 0x0001) && (phy_read(3, 6) == 0));
    phy_write(3, 31, 0x0000);
    CHECK((phy_read(3, 5) == 0x41E1) && (phy_read(3, 6) == 3));
    for (int bmcr = 0x1400; bmcr <= 0x1800; bmcr += 0x0400) {
        phy_write(3, 0, bmcr);
        CHECK((phy_read(3, 5) == 0x0001) && (phy_read(3, 6) == 0) && (phy_read(3, 0) == (bmcr | 0x2000)));
    }
    phy_write(3, 0, 0x1000);
    link_state(card.card_drv, NET_LINK_DOWN);
    CHECK((phy_read(3, 5) == 0x0001) && (phy_read(3, 6) == 0) && (phy_read(3, 29) == 0x0010));
    link_state(card.card_drv, 0);
    CHECK((phy_read(3, 5) == 0x41E1) && (phy_read(3, 6) == 3) && (phy_read(3, 1) == 0x7809));
    phy_write(3, 0, 0x0000);
    CHECK((phy_read(3, 5) == 0x0001) && (phy_read(3, 6) == 0));
    phy_write(3, 0, 0x8000);
    phy_read(3, 1);
}

/* The PHY's interrupt, at the card's GPIO2. */
static void
test_phy_interrupt(void)
{
    /* The card holds GPIO2 low itself after a hard reset, as the EEPROM says.
       This is on in every register dump of real cards where NVCTL reads 1Dh.
       That it cannot be acknowledged is an assumption. */
    hard_reset();
    CHECK(in(R_INTSTAT) == 0x268000);
    out(R_INTSTAT, 0xFFFF);
    CHECK(in(R_INTSTAT) == 0x268000);
    out(R_GENCTL, 0x01);
    CHECK(in(R_INTSTAT) == 0x268000);
    out(R_NVCTL, 0x28);
    CHECK(in(R_INTSTAT) == 0x268000);
    out(R_INTSTAT, 0x8000);
    CHECK(in(R_INTSTAT) == 0x260000);
    out(R_NVCTL, 0x08);
    CHECK(in(R_INTSTAT) == 0x268000);

    /* The pins that are not driven are high. */
    for (uint32_t val = 0; val < 0x40; val += 4) {
        uint32_t want = val | 1;

        if (!(val & 0x04))
            want |= 0x10;
        if (!(val & 0x08))
            want |= 0x20;
        out(R_NVCTL, val);
        CHECK(in(R_NVCTL) == want);
    }

    /* SMC's drivers set it up so. What came before is told once it is enabled. */
    start(0x78);
    out(R_INTMASK, 0x8000);
    phy_write(3, 0, 0x8000);
    phy_read(3, 1);
    CHECK(!irq && (in(R_NVCTL) == 0x25));
    phy_write(3, 30, 0x0010);
    CHECK(!irq);
    phy_write(3, 30, 0x8050);
    CHECK(irq && (in(R_INTSTAT) == 0x258000) && (in(R_NVCTL) == 0x05));
    out(R_INTSTAT, 0x8000);
    CHECK(irq && (in(R_INTSTAT) & 0x8000));
    CHECK(phy_read(3, 29) == 0x004A);
    CHECK(irq && (in(R_NVCTL) == 0x25));
    out(R_INTSTAT, 0x8000);
    CHECK(!irq && (in(R_INTSTAT) == 0x240000));
    /* The sources stay for as long as the bits that they are copies of. */
    CHECK((phy_read(3, 6) == 3) && (phy_read(3, 29) == 0x0048) && !irq);

    /* The loss of a link, */
    link_state(card.card_drv, NET_LINK_DOWN);
    CHECK(irq && (phy_read(3, 29) == 0x0010));
    out(R_INTSTAT, 0x8000);
    CHECK(!irq);
    CHECK((phy_read(3, 1) == 0x7809) && (phy_read(3, 29) == 0x0010) && !irq);
    /* and its return, after a negotiation. */
    link_state(card.card_drv, 0);
    CHECK(irq && (phy_read(3, 29) == 0x005A) && (phy_read(3, 1) == 0x7829) && (phy_read(3, 29) == 0x004A));
    out(R_INTSTAT, 0x8000);
    CHECK(!irq);
    phy_read(3, 6);
    CHECK((phy_read(3, 1) == 0x782D) && (phy_read(3, 29) == 0x0048) && !irq);

    /* A read of BMSR does not take away an interrupt that is yet to come. */
    phy_write(3, 30, 0x0000);
    link_state(card.card_drv, NET_LINK_DOWN);
    CHECK(!irq && (phy_read(3, 1) == 0x7809) && (phy_read(3, 1) == 0x7809));
    phy_write(3, 30, 0x0010);
    CHECK(irq && (phy_read(3, 29) == 0x0010));
    out(R_INTSTAT, 0x8000);
    CHECK(!irq);
    link_state(card.card_drv, 0);
    phy_read(3, 1);
    phy_read(3, 6);
    phy_read(3, 29);
    out(R_INTSTAT, 0x8000);
    phy_write(3, 30, 0x8050);

    /* One more loss after BMSR alone was read is another, and a negotiation
       while it still shows the last one is not. */
    link_state(card.card_drv, NET_LINK_DOWN);
    link_state(card.card_drv, 0);
    phy_read(3, 29);
    out(R_INTSTAT, 0x8000);
    phy_read(3, 1);
    phy_write(3, 30, 0x0010);
    CHECK(!irq);
    link_state(card.card_drv, NET_LINK_DOWN);
    CHECK(irq);
    /* The bit has the pin's level, whatever was written. */
    out(R_NVCTL, 0x20);
    CHECK(in(R_NVCTL) == 0x11);
    link_state(card.card_drv, 0);
    phy_read(3, 29);
    out(R_INTSTAT, 0x8000);
    phy_write(3, 0, 0x1200);
    CHECK(!irq && (phy_read(3, 29) & 0x0010));
    phy_read(3, 1);
    phy_read(3, 6);

    /* Each source on its own, */
    for (int bit = 0; bit < 7; bit++) {
        phy_write(3, 30, 1 << bit);
        phy_write(3, 0, 0x1000);
        CHECK(!irq);
        phy_write(3, 0, 0x1200);
        CHECK(irq == !!((1 << bit) & 0x4A));
        phy_read(3, 29);
        out(R_INTSTAT, 0x8000);
        CHECK(!irq);
        /* where the page has to be read before there is another. */
        phy_read(3, 6);
        phy_read(3, 1);
    }
    phy_write(3, 30, 0x0010);
    link_state(card.card_drv, NET_LINK_DOWN);
    link_state(card.card_drv, 0);
    CHECK(irq);
    /* and none after a reset. */
    phy_write(3, 0, 0x8000);
    out(R_INTSTAT, 0x8000);
    CHECK(!irq && (phy_read(3, 30) == 0) && (phy_read(3, 29) == 0x004A));
    link_state(card.card_drv, NET_LINK_DOWN);
    link_state(card.card_drv, 0);
    phy_write(3, 0, 0x8000);
    phy_write(3, 30, 0x0010);
    CHECK(!irq && (phy_read(3, 29) == 0x004A));
    phy_read(3, 1);

    /* It does not come while the card drives the pin high. */
    phy_write(3, 30, 0x0040);
    out(R_NVCTL, 0x28);
    phy_write(3, 0, 0x1200);
    CHECK(!irq);
    out(R_NVCTL, 0x00);
    CHECK(irq);
    phy_write(3, 0, 0x8000);
    out(R_INTSTAT, 0x8000);
    CHECK(!irq);
}

static void
test_no_link(void)
{
    /* Nothing goes either way without a link, or with the PHY off. */
    for (int off = 0; off < 2; off++) {
        start(0x78);
        if (off)
            phy_write(3, 0, 0x1800);
        else
            link_state(card.card_drv, NET_LINK_DOWN);
        CHECK(arrive(1, 100) == 1);
        CHECK((rx_status(0) == 0x8000) && !(in(R_INTSTAT) & 0x05));
        /* It does not wait for a descriptor either. */
        out(R_COMMAND, C_STOP_RDMA);
        CHECK(arrive(1, 100) == 1);
        out(R_COMMAND, C_RXQUEUED);
        CHECK(rx_status(0) == 0x8000);

        transmit(1, 100, 0x40000);
        CHECK((sent == 0) && (peek(TX) == ((100 << 16) | 0x03)));
        CHECK((in(R_INTSTAT) & 0xE1) == 0xE0);
        out(R_TXCON, 0x7E);
        transmit(1, 100, 0);
        CHECK((sent == 0) && (rx_status(0) == 0x8000));

        /* The loopback modes do not need it. */
        for (uint32_t mode = 0x7A; mode <= 0x7C; mode += 2) {
            int n = (mode - 0x7A) / 2;

            out(R_TXCON, mode);
            transmit(n, 100, 0);
            CHECK((rx_status(n) == ((104 << 16) | 0x1001)) && !memcmp(rx_data(n), frame(n), 100));
        }

        out(R_TXCON, 0x78);
        if (off)
            phy_write(3, 0, 0x1000);
        else
            link_state(card.card_drv, 0);
        CHECK(arrive(3, 100) == 1);
        CHECK(!memcmp(rx_data(2), frame(3), 100));
        transmit(4, 100, 0);
        CHECK((sent == 1) && !memcmp(last, frame(4), 100));
    }
}

static void
test_pci(void)
{
    static const uint8_t ids[] = { 0xB8, 0x10, 0x05, 0x00 };
    static const uint8_t sub[] = { 0xB8, 0x10, 0x11, 0xA0 }; /* SMC9432TX */

    for (int i = 0; i < 4; i++) {
        CHECK(cfg_read(0, i, 1, dev) == ids[i]);
        CHECK(cfg_read(0, 0x2C + i, 1, dev) == sub[i]);
    }
    CHECK((io_mapped == IO) && mem_mapped && (map_base == MMIO) && (map_size == 0x1000));
    /* Fast back-to-back, fast DEVSEL, revision 6 */
    CHECK((cfg_read(0, 0x06, 1, dev) == 0x80) && (cfg_read(0, 0x07, 1, dev) == 0x00));
    CHECK(cfg_read(0, 0x08, 1, dev) == 0x06);
    /* The minimum grant and the maximum latency, of 8 and 28 on real cards [1] */
    CHECK((cfg_read(0, 0x3E, 1, dev) == 8) && (cfg_read(0, 0x3F, 1, dev) == 28));

    /* The command register turns each on and off. */
    for (int cmd = 0; cmd < 8; cmd++) {
        cfg_write(0, 0x04, 1, cmd, dev);
        CHECK(cfg_read(0, 0x04, 1, dev) == cmd);
        CHECK(io_mapped == ((cmd & 1) ? IO : 0));
        CHECK(mem_mapped == !!(cmd & 2));
        CHECK(!mem_mapped || ((map_base == MMIO) && (map_size == 0x1000)));
    }

    /* They can be moved while they are on, and leave where they were, */
    cfg_write(0, 0x11, 1, 0x70, dev);
    CHECK(io_mapped == 0x7000);
    CHECK(port_readl(0x7000 + R_LAN0, dev) == 0xE000);
    cfg_write(0, 0x17, 1, 0xD0, dev);
    CHECK(mem_mapped && (map_base == 0xD0000000));
    CHECK(mem_readl(0xD0000000 + R_LAN0, dev) == 0xE000);
    /* are nowhere at 0, */
    cfg_write(0, 0x11, 1, 0, dev);
    cfg_write(0, 0x17, 1, 0, dev);
    CHECK((io_mapped == 0) && !mem_mapped);
    cfg_write(0, 0x04, 1, 7, dev);
    CHECK((io_mapped == 0) && !mem_mapped);
    /* take whole pages only, */
    cfg_write(0, 0x04, 1, 4, dev);
    cfg_write(0, 0x10, 1, 0xFF, dev);
    cfg_write(0, 0x11, 1, 0xFF, dev);
    cfg_write(0, 0x14, 1, 0xFF, dev);
    CHECK((cfg_read(0, 0x10, 1, dev) == 0x01) && (cfg_read(0, 0x11, 1, dev) == 0xFF) && (cfg_read(0, 0x14, 1, dev) == 0));
    cfg_write(0, 0x11, 1, 0x70, dev);
    cfg_write(0, 0x04, 1, 7, dev);
    CHECK(io_mapped == 0x7000);
    cfg_write(0, 0x10, 1, 0xFF, dev);
    CHECK((io_mapped == 0x7000) && (port_readl(0x7000 + R_LAN0, dev) == 0xE000));
    /* and stay off when they are moved while they are off. */
    cfg_write(0, 0x04, 1, 4, dev);
    cfg_write(0, 0x11, 1, IO >> 8, dev);
    cfg_write(0, 0x17, 1, MMIO >> 24, dev);
    CHECK((io_mapped == 0) && !mem_mapped);
    cfg_write(0, 0x04, 1, 7, dev);
    CHECK((io_mapped == IO) && mem_mapped && (map_base == MMIO));
}

/* Each size of access, in ports and in memory. */
static void
test_sizes(void)
{
    for (int i = 0; i < 4; i++) {
        uint32_t want = 0x44332211;

        out(R_IPG, 0x44332211);
        CHECK(port_readb(IO + R_IPG + i, dev) == (0x11 * (i + 1)));
        CHECK(mem_readb(MMIO + R_IPG + i, dev) == (0x11 * (i + 1)));
        port_writeb(IO + R_IPG + i, 0xA5, dev);
        want = (want & ~(0xFFu << (i * 8))) | (0xA5u << (i * 8));
        CHECK(in(R_IPG) == want);
        out(R_IPG, 0x44332211);
        mem_writeb(MMIO + R_IPG + i, 0xA5, dev);
        CHECK(in(R_IPG) == want);
        /* All of the bits */
        port_writeb(IO + R_IPG + i, 0x00, dev);
        want &= ~(0xFFu << (i * 8));
        CHECK(in(R_IPG) == want);
        port_writeb(IO + R_IPG + i, 0xFF, dev);
        mem_writeb(MMIO + R_IPG + i, 0x00, dev);
        CHECK(in(R_IPG) == want);
    }
    for (int i = 0; i < 4; i += 2) {
        uint32_t want = i ? 0xA5B62211 : 0x4433A5B6;

        out(R_IPG, 0x44332211);
        CHECK(port_readw(IO + R_IPG + i, dev) == (i ? 0x4433 : 0x2211));
        CHECK(mem_readw(MMIO + R_IPG + i, dev) == (i ? 0x4433 : 0x2211));
        port_writew(IO + R_IPG + i, 0xA5B6, dev);
        CHECK(in(R_IPG) == want);
        out(R_IPG, 0x44332211);
        mem_writew(MMIO + R_IPG + i, 0xA5B6, dev);
        CHECK(in(R_IPG) == want);
    }

    /* There is nothing in the rest of the 4 KB. */
    out(R_IPG, 0x44332211);
    for (uint32_t page = 0x100; page < 0x1000; page += 0x100) {
        uint32_t addr = MMIO + page + R_IPG;

        CHECK(mem_readb(addr, dev) == 0xFF);
        CHECK(mem_readw(addr, dev) == 0xFFFF);
        CHECK(mem_readl(addr, dev) == 0xFFFFFFFF);
        mem_writeb(addr, 0xA5, dev);
        mem_writew(addr, 0xA5A5, dev);
        mem_writel(addr, 0xA5A5A5A5, dev);
        CHECK(in(R_IPG) == 0x44332211);
    }
    out(R_IPG, 0x3C60);
}

static void
test_parts(void)
{
    /* Bytes and words, for which there is nothing in the data sheet. */
    start(0x7A);
    out(R_LAN2, 0x5634);
    transmit(1, 100, 0x40000);
    port_writeb(IO + R_INTSTAT + 1, 0xFF, dev);
    port_writew(IO + R_INTSTAT + 2, 0xFFFF, dev);
    CHECK((in(R_INTSTAT) & 0xFFFF) == 0xE1);
    port_writeb(IO + R_INTSTAT, 0x20, dev);
    CHECK((in(R_INTSTAT) & 0xFFFF) == 0xC1);
    mem_writeb(MMIO + R_INTSTAT, 0x40, dev);
    CHECK((in(R_INTSTAT) & 0xFFFF) == 0x81);
    mem_writew(MMIO + R_INTSTAT, 0x80, dev);
    CHECK((in(R_INTSTAT) & 0xFFFF) == 0x01);
    CHECK(port_readb(IO + R_INTSTAT + 2, dev) == 0x24);
    CHECK(port_readw(IO + R_INTSTAT + 2, dev) == 0x24);
    CHECK(mem_readb(MMIO + R_INTSTAT + 2, dev) == 0x24);
    CHECK(mem_readw(MMIO + R_INTSTAT, dev) == 0x01);

    /* Linux writes COMMAND as a word. */
    port_writeb(IO + R_COMMAND + 1, 0xFF, dev);
    CHECK(!(in(R_INTSTAT) & 0x20000));
    port_writew(IO + R_COMMAND, C_STOP_RX | C_STOP_RDMA, dev);
    CHECK(in(R_INTSTAT) & 0x20000);

    /* The others keep the rest. */
    out(R_PRCDAR, 0x12345678);
    port_writeb(IO + R_PRCDAR + 1, 0xAB, dev);
    CHECK(in(R_PRCDAR) == 0x1234AB78);
    mem_writew(MMIO + R_PRCDAR + 2, 0xCDEF, dev);
    CHECK(mem_readl(MMIO + R_PRCDAR, dev) == 0xCDEFAB78);
}

static void
test_resets(void)
{
    for (int hard = 0; hard < 2; hard++) {
        start(0x7A);
        out(R_INTMASK, 0xFFFF);
        out(R_TXCON, 0x02);
        CHECK(in(R_TXCON) == 0x3C02);
        out(R_NVCTL, 0x42); /* only the EEPROM has the lowest two bits */
        CHECK(in(R_NVCTL) == 0x71);
        out(R_IDCHK, 0x3333);
        out(R_LAN0, 0x1111);
        out(R_MC1, 0x2222);
        out(R_IPG, 0x1234);
        out(R_TXTEST, 0x80);
        out(R_RXTHR, 0xFE0);
        /* This is reserved, and such registers read as 0 (p. 44). */
        out(R_TEST1, 0x08);
        CHECK(in(R_TEST1) == 0);
        cfg_write(0, 0x0D, 1, 0x47, dev);
        CHECK(cfg_read(0, 0x0D, 1, dev) == 0x40);
        out(R_MIICFG, 0x92);
        out(R_EECTL, 0x0F);
        card.byte_period = 0;
        out(R_GENCTL, 0x16);
        CHECK(irq);
        if (hard)
            hard_reset();
        else
            out(R_GENCTL, 0x4417);
        /* The EEPROM has the card hold GPIO2 low. */
        CHECK(in(R_INTSTAT) == (hard ? 0x268000 : 0x260000));
        CHECK(!irq && !dev->irq_state);
        CHECK(in(R_COMMAND) == 0);
        CHECK(in(R_INTMASK) == 0);
        /* Whatever was written. */
        CHECK(in(R_GENCTL) == 0x100);
        CHECK(in(R_RXCON) == 0);
        CHECK(in(R_TXCON) == 0x3C78); /* 78h, but for real cards [1] */
        CHECK(in(R_IPG) == 0x3C60);
        CHECK(in(R_TXTEST) == 0);
        CHECK(in(R_RXTHR) == 0x3FC);
        CHECK(in(R_MIICFG) == 0x14);
        CHECK((in(R_EECTL) & 0x0F) == 0);
        /* These are unknown on the chip, but for the lowest two bits. */
        CHECK((in(R_PRCDAR) == 0) && (in(R_PTCDAR) == 0));
        CHECK((card.byte_period == NET_PERIOD_100M) == hard);
        /* Only a hard reset reads the EEPROM. */
        CHECK(in(R_NVCTL) == (hard ? 0x1D : 0x71));
        CHECK(in(R_IDCHK) == (hard ? 0x5B00 : 0x3333));
        CHECK(cfg_read(0, 0x0D, 1, dev) == (hard ? 0 : 0x40));
        CHECK(in(R_LAN0) == (hard ? 0xE000 : 0x1111));
        CHECK(in(R_MC1) == 0x2222);
        out(R_LAN0, 0xE000);

        /* It is no longer in the loopback mode. */
        transmit(1, 100, 0);
        CHECK((sent == 1) && !memcmp(last, frame(1), 100));
        out(R_COMMAND, C_START_RX);
        CHECK(arrive(1, 100) == 0);
    }
}

static void
test_addresses(void)
{
    /* Descriptors and lists are at whole dwords, whatever the lowest bits. */
    for (int bits = 0; bits < 4; bits++) {
        start(0x78);
        for (int i = 0; i < 4; i++)
            poke(RX + (i * 16) + 12, peek(RX + (i * 16) + 12) | bits);
        out(R_PRCDAR, (RX + 16) | bits);
        CHECK(in(R_PRCDAR) == (RX + 16));
        CHECK(arrive(1, 100) == 1);
        CHECK(in(R_PRCDAR) == (RX + 32));
        CHECK(arrive(2, 100) == 1);
        CHECK(!memcmp(rx_data(1), frame(1), 100) && !memcmp(rx_data(2), frame(2), 100));
        poke(LIST, 1);
        poke(LIST + 4, FRAG);
        poke(LIST + 8, 200);
        rx_list(3, 0);
        poke(RX + 48 + 4, LIST | bits);
        CHECK(arrive(3, 100) == 1);
        CHECK(!memcmp(&mem[FRAG], frame(3), 100));

        descriptor(TX, (100 << 16) | 0x8000, LIST | bits, 0x10000, (TX + 32) | bits);
        descriptor(TX + 32, (60 << 16) | 0x8000, FRAG, 0x100000 | 60, 0);
        out(R_PTCDAR, TX | bits);
        CHECK(in(R_PTCDAR) == TX);
        out(R_COMMAND, C_TXQUEUED);
        CHECK((sent == 2) && !memcmp(last, frame(3), 60));
        CHECK(peek(TX) == ((100 << 16) | 0x03));
        poke(TX, (100 << 16) | 0x8000);
        poke(TX + 32, 0);
        out(R_PTCDAR, TX);
        out(R_COMMAND, C_TXQUEUED);
        CHECK((sent == 3) && (last_len == 100) && !memcmp(last, frame(3), 100));
    }

    /* The registers take 4 KB of memory, but only use the first 256 bytes. */
    for (int i = 0; i < 4; i++)
        cfg_write(0, 0x14 + i, 1, 0xFF, dev);
    CHECK((cfg_read(0, 0x14, 1, dev) == 0) && (cfg_read(0, 0x15, 1, dev) == 0xF0));
    CHECK((cfg_read(0, 0x16, 1, dev) == 0xFF) && (cfg_read(0, 0x17, 1, dev) == 0xFF));
    CHECK((map_base == 0xFFFFF000) && (map_size == 0x1000));
    CHECK(mem_readl(0xFFFFF000 + R_LAN0, dev) == 0xE000);
    CHECK(mem_readl(0xFFFFF100 + R_LAN0, dev) == 0xFFFFFFFF);
    for (int i = 0; i < 4; i++)
        cfg_write(0, 0x14 + i, 1, MMIO >> (i * 8), dev);
}

/* Every register that keeps what is written, at the data sheet's address. */
static void
test_registers(void)
{
    static const struct {
        uint8_t  reg;
        uint8_t  kept; /* by a soft reset */
        uint32_t val;
        uint32_t want;
        uint32_t reset; /* after a soft reset (pp. 45 to 61) */
    } regs[] = {
        { 0x08, 0, 0x0000A5C3, 0x0000A5C3, 0x0000 },
        { 0x0C, 0, 0x00003350, 0x00003350, 0x0100 },
        /* The pins are high, and only the EEPROM sets the lowest two bits. */
        { 0x10, 1, 0x00000582, 0x000005B1, 0x05B1 },
        { 0x14, 0, 0x00000009, 0x00000069, 0x0060 },
        { 0x18, 0, 0x0000002A, 0x0000002A, 0x0000 },
        { 0x1C, 0, 0x00000008, 0x00000000, 0x0000 }, /* reserved */
        { 0x20, 0, 0x00000021, 0x00000021, 0x0000 },
        { 0x24, 0, 0x00000022, 0x00000022, 0x0000 },
        { 0x28, 0, 0x00000023, 0x00000023, 0x0000 },
        { 0x30, 0, 0x00000420, 0x00000420, 0x0000 },
        { 0x34, 0, 0x00005A34, 0x00005A34, 0x0000 },
        { 0x38, 0, 0x000000D3, 0x000000D7, 0x0014 },
        { 0x3C, 0, 0x00001234, 0x00001234, 0x3C60 },
        { 0x40, 1, 0x00004041, 0x00004041, 0x4041 },
        { 0x44, 1, 0x00004445, 0x00004445, 0x4445 },
        { 0x48, 1, 0x00004849, 0x00004849, 0x4849 },
        { 0x4C, 1, 0x00004C4D, 0x00004C4D, 0x4C4D },
        { 0x50, 1, 0x00005051, 0x00005051, 0x5051 },
        { 0x54, 1, 0x00005455, 0x00005455, 0x5455 },
        { 0x58, 1, 0x00005859, 0x00005859, 0x5859 },
        { 0x5C, 1, 0x00005C5D, 0x00005C5D, 0x5C5D },
        { 0x60, 0, 0x0000003B, 0x0000003B, 0x0000 },
        { 0x70, 0, 0x00000039, 0x00003C39, 0x3C78 }, /* as on real cards [1] */
        { 0x74, 0, 0x00001075, 0x00001075, 0x0000 },
        { 0x7C, 0, 0x00000080, 0x00000080, 0x0000 },
        /* The addresses, PRSTAT and ETXTHR are unknown after a reset. */
        { 0x84, 0, 0x00018484, 0x00018484, 0x0000 },
        { 0xA4, 0, 0x00541021, 0x00541021, 0x0000 },
        { 0xB0, 0, 0x000002B0, 0x000002B0, 0x03FC },
        { 0xC4, 0, 0x0001C4C4, 0x0001C4C4, 0x0000 },
        { 0xDC, 0, 0x000005DC, 0x000005DC, 0x0000 }
    };
    int n = sizeof(regs) / sizeof(regs[0]);

    /* A write of each changes no other, in I/O and in memory space. */
    for (int in_memory = 0; in_memory < 2; in_memory++) {
        for (int i = 0; i < n; i++) {
            out(0x0C, 0x01);
            for (int j = 0; j < n; j++)
                out(regs[j].reg, 0);
            if (in_memory)
                mem_writel(MMIO + regs[i].reg, regs[i].val, dev);
            else
                port_writel(IO + regs[i].reg, regs[i].val, dev);
            tsc += 1000;
            for (int j = 0; j < n; j++) {
                uint32_t zero = (regs[j].reg == 0x10) ? 0x31 : ((regs[j].reg == 0x14) ? 0x60 : ((regs[j].reg == 0x38) ? 0x04 : ((regs[j].reg == 0x70) ? 0x3C00 : 0)));

                CHECK(in(regs[j].reg) == ((i == j) ? regs[i].want : zero));
            }
        }
        for (int i = 0; i < n; i++)
            out(regs[i].reg, regs[i].val);
        for (int i = 0; i < n; i++)
            CHECK((in_memory ? mem_readl(MMIO + regs[i].reg, dev) : port_readl(IO + regs[i].reg, dev)) == regs[i].want);
        /* A read clears the counters (pp. 50 and 51), and no other. */
        for (int i = 0; i < n; i++)
            CHECK(in(regs[i].reg) == (((regs[i].reg >= 0x20) && (regs[i].reg <= 0x28)) ? 0 : regs[i].want));
        for (int i = 0; i < n; i++)
            out(regs[i].reg, regs[i].val);
        out(0x0C, 0x01);
        for (int i = 0; i < n; i++)
            CHECK(in(regs[i].reg) == regs[i].reset);
        CHECK(in(0x00) == 0);
    }

    /* The counters have 8 bits, and these have 16. */
    for (uint32_t reg = 0x20; reg <= 0x28; reg += 4) {
        out(reg, 0x1FF);
        CHECK(in(reg) == 0xFF);
    }
    for (uint32_t reg = 0x40; reg <= 0x4C; reg += 4) {
        out(reg, 0x5A5A5A5A);
        CHECK(in(reg) == 0x5A5A);
        out(reg, 0xFFFFFFFF);
        CHECK(in(reg) == 0xFFFF);
    }

    /* All others are not there. */
    for (uint32_t reg = 0x04; reg < 0x100; reg += 4) {
        bool known = (reg == 0x04);

        for (int i = 0; i < n; i++)
            known |= regs[i].reg == reg;
        if (known)
            continue;
        out(reg, 0xFFFFFFFF);
        CHECK(in(reg) == 0);
    }

    /* A hard reset has the same, and what the EEPROM has. */
    for (int i = 0; i < n; i++)
        out(regs[i].reg, regs[i].val);
    hard_reset();
    for (int i = 0; i < n; i++) {
        if (!regs[i].kept)
            CHECK(in(regs[i].reg) == regs[i].reset);
    }
    CHECK((in(0x10) == 0x1D) && (in(0x40) == 0xE000) && (in(0x44) == 0x1229) && (in(0x48) == 0x5634) && (in(0x4C) == 0x5B00));

    /* The first byte after the registers, */
    CHECK((mem_readb(MMIO + 0x100, dev) == 0xFF) && (mem_readw(MMIO + 0x100, dev) == 0xFFFF) && (mem_readl(MMIO + 0x100, dev) == 0xFFFFFFFF));
    CHECK((mem_readb(MMIO + 0xFF, dev) == 0) && (mem_readw(MMIO + 0xFE, dev) == 0) && (mem_readl(MMIO + 0xFC, dev) == 0));
}

/* All of the PCI registers (pp. 64 to 67). */
static void
test_config_space(void)
{
    static const uint8_t regs[0x40] = {
        0xB8, 0x10, 0x05, 0x00, 0x07, 0x00, 0x80, 0x00, 0x06, 0x00, 0x00, 0x02, 0x00, 0x00, 0x00, 0x00,
        0x01, 0x60, 0x00, 0x00, 0x00, 0x00, 0x00, 0xE0, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xB8, 0x10, 0x11, 0xA0,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x0B, 0x01, 0x08, 0x1C
    };

    hard_reset();
    cfg_write(0, 0x3C, 1, 0x0B, dev);
    for (int i = 0; i < 256; i++)
        CHECK(cfg_read(0, i, 1, dev) == ((i < 0x40) ? regs[i] : 0));

    /* Only these can be written: the command, the latency, the bases, and the
       interrupt line. */
    for (int i = 0; i < 256; i++) {
        uint8_t want = regs[i & 0x3F];

        if (i >= 0x40)
            want = 0;
        else if (i == 0x04)
            want = 0x47; /* bits 3 to 5 and 7 return 0 (p. 65). */
        else if (i == 0x05)
            want = 0x01;
        else if (i == 0x0D)
            want = 0xF8;
        else if ((i == 0x11) || (i == 0x12) || (i == 0x13) || (i == 0x16) || (i == 0x17) || (i == 0x3C))
            want = 0xFF;
        else if (i == 0x15)
            want = 0xF0;
        cfg_write(0, i, 1, 0xFF, dev);
        CHECK(cfg_read(0, i, 1, dev) == want);
        cfg_write(0, i, 1, regs[i & 0x3F], dev);
        for (int j = 0; j < 256; j++)
            CHECK(cfg_read(0, j, 1, dev) == ((j < 0x40) ? regs[j] : 0));
    }

    /* A hard reset turns the card off (pp. 37 and 64), but leaves the interrupt
       line. After it, the bases are unknown on the chip, and kept here. */
    cfg_write(0, 0x05, 1, 0x01, dev);
    cfg_write(0, 0x0D, 1, 0x40, dev);
    out(R_NVCTL, 0x00);
    CHECK((io_mapped == IO) && mem_mapped);
    smc_epic100_device.reset(dev);
    CHECK((io_mapped == 0) && !mem_mapped);
    for (int i = 0; i < 256; i++)
        CHECK(cfg_read(0, i, 1, dev) == ((i == 0x04) ? 0 : ((i < 0x40) ? regs[i] : 0)));
    /* GPIO2 is low then, as the EEPROM has it (p. 48). */
    cfg_write(0, 0x04, 1, 1, dev);
    CHECK((in(R_INTSTAT) & 0x48000) == 0x48000);
    cfg_write(0, 0x04, 1, 0, dev);
    turn_on();
    CHECK(in(R_LAN0) == 0xE000);
    /* A soft reset does not. */
    out(R_GENCTL, 0x01);
    CHECK((cfg_read(0, 0x04, 1, dev) == 7) && (io_mapped == IO) && mem_mapped);
}

/* From the settings, or a random one that goes there. */
static void
test_station_address(void)
{
    static const struct {
        int     mac;
        int     set;
        uint8_t bytes[3];
        uint8_t check;
    } macs[] = {
        { 0xABCDEF, 0,        { 0xAB, 0xCD, 0xEF }, 0x90 },
        { -1,       0x356A9F, { 0x35, 0x6A, 0x9F }, 0xB9 }
    };

    for (int i = 0; i < 2; i++) {
        smc_epic100_device.close(dev);
        CHECK((closed == (2 + i)) && (freed == dev));
        config_mac     = macs[i].mac;
        config_mac_set = 0;
        next_random    = 0;
        memcpy(&own_mac[3], macs[i].bytes, 3);
        setup();
        CHECK(config_mac_set == macs[i].set);
        CHECK(in(0x40) == 0xE000);
        CHECK(in(0x44) == ((macs[i].bytes[0] << 8) | 0x29u));
        CHECK(in(0x48) == ((macs[i].bytes[2] << 8) | (uint32_t) macs[i].bytes[1]));
        /* All of it makes 00h with this, as on real cards [1]. */
        CHECK(in(0x4C) == ((uint32_t) macs[i].check << 8));
    }
    smc_epic100_device.close(dev);
    memcpy(own_mac, "\x00\xE0\x29\x12\x34\x56", 6);
    config_mac = 0x123456;
    setup();
}

/* A clock for the EEPROM, with what it gives then. */
static int
eeprom_clock(int di)
{
    out(R_EECTL, 0x03 | (di << 3));
    out(R_EECTL, 0x07 | (di << 3));
    return (in(R_EECTL) >> 4) & 1;
}

static uint32_t
eeprom_command(uint32_t bits, int count, int out_bits)
{
    uint32_t ret = 0;

    for (int i = count - 1; i >= 0; i--)
        CHECK(eeprom_clock((bits >> i) & 1) == 0);
    for (int i = 0; i < out_bits; i++)
        ret = (ret << 1) | eeprom_clock(0);
    return ret;
}

/* The lines of the 93C46: a start bit, two for the command, and six for the
   address, each taken at a rising edge of the clock (EECTL, p. 50). */
static void
test_eeprom_lines(void)
{
    start(0x78);

    /* Word 2Dh is 3943h. After its 16 bits, there are only zeros. */
    out(R_EECTL, 0x01);
    CHECK(eeprom_command(0x1AD, 9, 16) == 0x3943);
    CHECK(in(R_EECTL) & 0x10); /* the last bit, until the next edge */
    out(R_EECTL, 0x03);
    CHECK(in(R_EECTL) & 0x10);
    out(R_EECTL, 0x02); /* EEDO is always there */
    CHECK(in(R_EECTL) == 0x72);
    CHECK(eeprom_command(0, 0, 16) == 0);

    /* Without the chip select, it lets go of the line. */
    out(R_EECTL, 0x01);
    CHECK(eeprom_command(0x1AD, 9, 16) == 0x3943);
    out(R_EECTL, 0x05);
    CHECK(in(R_EECTL) == 0x65);
    out(R_EECTL, 0x03);
    out(R_EECTL, 0x01);
    out(R_EECTL, 0x05);
    /* A clock that is already high when it is selected is no edge, */
    out(R_EECTL, 0x0F);
    CHECK(in(R_EECTL) == 0x6F);
    /* nor is one that stays high, or a change of the data. */
    out(R_EECTL, 0x07);
    out(R_EECTL, 0x0F);
    CHECK(eeprom_command(0x1AC, 9, 16) == 0x4D53);
    /* Nor do clocks count without the chip select. */
    out(R_EECTL, 0x01);
    for (int i = 0; i < 4; i++) {
        out(R_EECTL, 0x0D);
        out(R_EECTL, 0x09);
    }
    out(R_EECTL, 0x0D);
    out(R_EECTL, 0x01);
    CHECK(eeprom_command(0x1AE, 9, 16) == 0x3334);

    /* Zeros before the start bit do not matter. */
    out(R_EECTL, 0x01);
    CHECK(eeprom_command(0x1AF, 14, 16) == 0x5432);

    /* It starts again when it is selected again, in the middle of a command */
    out(R_EECTL, 0x01);
    for (int count = 1; count < 9; count++) {
        CHECK(eeprom_command(0x1BF >> (9 - count), count, 0) == 0);
        out(R_EECTL, 0x01);
        CHECK(eeprom_command(0x185, 9, 16) == 0x1C08);
        out(R_EECTL, 0x01);
    }
    /* or of the data. */
    CHECK(eeprom_command(0x1AD, 9, 8) == 0x39);
    out(R_EECTL, 0x01);
    CHECK((in(R_EECTL) & 0x10) == 0);
    out(R_EECTL, 0x03);
    CHECK((in(R_EECTL) & 0x10) == 0);
    CHECK(eeprom_command(0x186, 9, 16) == 0x10B8);
    /* So it does after a soft reset, which clears EECTL. */
    out(R_EECTL, 0x01);
    CHECK(eeprom_command(0x1F, 5, 0) == 0);
    out(R_GENCTL, 0x01);
    CHECK(in(R_EECTL) == 0x60);
    CHECK(eeprom_command(0x187, 9, 16) == 0xA011);

    /* The other commands give no data, and change none. Word 2Dh again, with
       those to allow writes, to write, to erase, and to erase all. */
    static const uint16_t others[] = { 0x130, 0x16D, 0x1ED, 0x120, 0x110, 0x100 };
    for (int i = 0; i < 6; i++) {
        out(R_EECTL, 0x01);
        CHECK(eeprom_command(others[i], 9, 20) == 0);
        out(R_EECTL, 0x01);
        CHECK(eeprom_command(0x1AD, 9, 16) == 0x3943);
        /* Each can follow another without a new chip select here, one clock
           after the data. */
        CHECK(eeprom_clock(1) == 0);
        CHECK(eeprom_command(others[i], 9, 0) == 0);
        CHECK(eeprom_command(0x1AE, 9, 16) == 0x3334);
    }
    out(R_EECTL, 0x00);
}

/* Lengths at their limits, and that nothing more is read or written. */
static void
test_lengths(void)
{
    /* One buffer: the descriptor, the frame, and the next descriptor. */
    for (uint32_t len = 1; len <= 1530; len++) {
        start(0x78);
        dma_in = dma_out = 0;
        transmit(1, len, 0);
        CHECK(dma_in == (32 + ((len < 1522) ? len : 1522)));
        CHECK((dma_out == 4) && (peek(TX + 4) == OUT));
        CHECK(sent == (len <= 1518));
        CHECK(!sent || (last_len == (int) ((len < 60) ? 60 : len)));
        CHECK((in(R_INTSTAT) & 0xE0) == 0xC0);
    }
    for (int len = 1; len <= 1518; len++) {
        start(0x78);
        dma_in = dma_out = 0;
        CHECK(arrive(1, len) == 1);
        /* It reads its descriptor, and the next. */
        CHECK((dma_in == 32) && (dma_out == (uint32_t) (8 + ((len < 60) ? 60 : len))));
        CHECK(rx_status(0) == ((((uint32_t) ((len < 60) ? 60 : len) + 4) << 16) | 0x1001));
        CHECK(is_whole(rx_data(0), 1, len));
    }

    /* A frame ends when it has all of its bytes, without the bit for the last
       descriptor (p. 15), */
    start(0x78);
    for (int i = 0; i < 3; i++) {
        static const uint32_t sizes[3] = { 59, 89, 1000 };

        memcpy(&mem[OUT + (i * 0x800)], frame(i), 100);
        descriptor(TX + (i * 32), (100 << 16) | 0x8000, OUT + (i * 0x800), 41, TX + (i * 32) + 16);
        descriptor(TX + (i * 32) + 16, 0x8000, OUT + (i * 0x800) + 41, sizes[i], TX + 32 + (i * 32));
    }
    dma_in = dma_out = 0;
    out(R_COMMAND, C_TXQUEUED);
    CHECK((sent == 3) && (last_len == 100) && !memcmp(last, frame(2), 100));
    CHECK((dma_in == ((7 * 16) + 300)) && (dma_out == 12));
    /* and so does one from a list, */
    for (int more = 4; more <= 1000; more = (more * 13) + 4) {
        start(0x78);
        memcpy(&mem[OUT], frame(1), 100);
        poke(LIST, 3);
        poke(LIST + 4, OUT);
        poke(LIST + 8, 41);
        poke(LIST + 12, OUT + 41);
        poke(LIST + 16, 59 + more);
        poke(LIST + 20, OUT);
        poke(LIST + 24, 10);
        descriptor(TX, (100 << 16) | 0x8000, LIST, 0x10000, 0);
        dma_in = 0;
        out(R_COMMAND, C_TXQUEUED);
        CHECK((sent == 1) && (last_len == 100) && !memcmp(last, frame(1), 100));
        CHECK(dma_in == (16 + 4 + 16 + 100));
        /* and one that goes to a list. */
        rx_list(0, 0);
        poke(LIST + 4, FRAG);
        poke(LIST + 12, FRAG + 0x100);
        dma_in = dma_out = 0;
        CHECK(arrive(1, 100) == 1);
        CHECK((dma_in == (16 + 4 + 16 + 16)) && (dma_out == 108));
        CHECK(!memcmp(&mem[FRAG], frame(1), 41) && !memcmp(&mem[FRAG + 0x100], frame(1) + 41, 59));
    }

    /* Two buffers for a frame that is received, of odd sizes, where the second
       one is larger than what is left. */
    for (int size = 89; size <= 1001; size += 912) {
        start(0x78);
        rx_buffer(0, 41);
        rx_buffer(1, size);
        dma_in = dma_out = 0;
        CHECK(arrive(1, 100) == 1);
        CHECK((dma_in == 48) && (dma_out == 108) && (rx_status(0) == ((104 << 16) | 0x1001)));
        CHECK(!memcmp(rx_data(0), frame(1), 41) && (rx_data(0)[41] == 0));
        CHECK(!memcmp(rx_data(1), frame(1) + 41, 59) && (rx_data(1)[63] == 0));
        memcpy(rx_data(0) + 41, rx_data(1), 63);
        CHECK(is_whole(rx_data(0), 1, 100));
    }

    /* A list from an odd byte on, from the last ones, and from the end. */
    for (int from = 13; from <= 105; from = (from == 13) ? 99 : (from + 1)) {
        uint8_t whole[108] = { 0 };

        memcpy(whole, frame(1), 100);
        add_crc(whole, 100);
        start(0x78);
        poke(LIST, 1);
        poke(LIST + 4, FRAG);
        poke(LIST + 8, 200);
        rx_list(0, from);
        CHECK(arrive(1, 100) == 1);
        CHECK(rx_status(0) == ((104 << 16) | 0x1001));
        for (int i = 0; i < 105; i++)
            CHECK(mem[FRAG + i] == (((from + i) < 104) ? whole[from + i] : 0));
    }
    /* The CRC has to fit as well. */
    for (int size = 103; size <= 104; size++) {
        start(0x78);
        poke(LIST, 1);
        poke(LIST + 4, FRAG);
        poke(LIST + 8, size);
        rx_list(0, 0);
        CHECK((arrive(1, 100) == 1) && (rx_status(0) == (uint32_t) ((104 << 16) | ((size < 104) ? 0x3001 : 0x1001))));
    }

    /* A list of 63, which is the most there can be (p. 16). */
    start(0x78);
    memcpy(&mem[OUT], frame(1), 63);
    poke(LIST, 63);
    for (int i = 0; i < 64; i++) {
        poke(LIST + 4 + (i * 8), OUT + i);
        poke(LIST + 8 + (i * 8), 1);
    }
    descriptor(TX, (63 << 16) | 0x8000, LIST, 0x10000, 0);
    out(R_COMMAND, C_TXQUEUED);
    CHECK((sent == 1) && (last_len == 63) && !memcmp(last, frame(1), 63));

    /* With a CRC of its own, there has to be more than that. */
    start(0x78);
    transmit(1, 4, 0x80000);
    CHECK(sent == 0);
    transmit(1, 5, 0x80000);
    CHECK((sent == 1) && (last_len == 1) && (last[0] == frame(1)[0]));
}

/* Each bit on its own, where the next to it means something else. */
static void
test_single_bits(void)
{
    static const char other[]     = "\x00\xE0\x29\x12\x34\x57";
    static const char broadcast[] = "\xFF\xFF\xFF\xFF\xFF\xFF";
    static const char group[]     = "\x01\x00\x5E\x00\x00\x01";

    /* RXCON (p. 53) */
    for (int bit = 0; bit < 8; bit++) {
        uint8_t buf[60] = { 0 };

        CHECK(passes(1 << bit, other) == ((bit == 4) || (bit == 5)));
        CHECK(passes(1 << bit, broadcast) == (bit == 2));
        start(0x78);
        out(R_RXCON, 1 << bit);
        for (int i = 0; i < 4; i++)
            out(R_MC0 + (i * 4), 0xFFFF);
        memcpy(buf, group, 6);
        CHECK(net_rx(dev, buf, sizeof(buf)) == 1);
        CHECK(!(rx_status(0) & 0x8000) == (bit == 3));
    }

    /* TXCON (pp. 54 and 55): early transmit is no loopback, and changes none. */
    for (int mode = 0; mode < 8; mode++) {
        start(0x78 | mode);
        transmit(1, 100, 0);
        CHECK(sent == (((mode >> 1) == 0) || ((mode >> 1) == 3)));
        CHECK(!(rx_status(0) & 0x8000) == !sent);
    }

    /* The interrupts (pp. 45 to 47), each with only its bit in INTMASK: receive
       complete, receive queue empty, overflow, transmit complete, chain
       complete, transmit queue empty, and GPIO2. */
    for (int bit = 0; bit < 16; bit++) {
        start(0x7A);
        out(R_INTMASK, 1 << bit);
        CHECK(!irq);
        for (int i = 0; i < 4; i++)
            transmit(i, 1500, 0);
        CHECK(irq == (int) ((0x00C5 >> bit) & 1));
        transmit(4, 1500, 0x40000);
        CHECK(irq == ((0x00E5 >> bit) & 1));
        for (int i = 0; i < 3; i++)
            transmit(i, 1500, 0);
        CHECK(irq == ((0x00ED >> bit) & 1));
        CHECK(in(R_INTSTAT) == (((0x00ED >> bit) & 1) ? 0x500ED : 0x400ED));
        out(R_NVCTL, 0x08);
        CHECK(irq == ((0x80ED >> bit) & 1));
    }

    /* INTSTAT is not written by what goes to COMMAND, */
    start(0x7A);
    transmit(1, 100, 0x40000);
    out(R_COMMAND, 0x01 | 0x20 | 0x80);
    CHECK((in(R_INTSTAT) & 0xFFFF) == 0xE1);
    /* and GENCTL has the interrupt on by this bit alone (p. 49). */
    out(R_INTMASK, 0xFF);
    for (int bit = 1; bit < 14; bit++) {
        out(R_GENCTL, 1 << bit);
        CHECK(irq == ((bit == 1) || (bit == 2)));
        CHECK(in(R_GENCTL) == (1u << bit));
    }

    /* The transmit complete interrupt is not for a length that is odd (p. 60). */
    start(0x78);
    transmit(1, 101, 0);
    CHECK((in(R_INTSTAT) & 0xE0) == 0xC0);

    /* MMCTL (p. 51) without either of its two operations does nothing. */
    phy_write(3, 0, 0x8000);
    out(R_MIIDATA, 0x0061);
    out(R_MIICTRL, (3 << 9) | (4 << 4));
    CHECK((in(R_MIIDATA) == 0x0061) && !(in(R_MIICTRL) & 0x08) && (phy_read(3, 4) == 0x01E1));

    /* BMCR: the lowest bit is reserved. */
    phy_write(3, 0, 0x8000);
    phy_read(3, 1);
    phy_read(3, 6);
    phy_write(3, 0, 0x1001);
    CHECK((phy_read(3, 0) == 0x3001) && (phy_read(3, 1) == 0x782D) && (phy_read(3, 6) == 1));
    phy_write(3, 0, 0x2001);
    phy_read(3, 1);
    CHECK((phy_read(3, 1) == 0x780D) && (phy_read(3, 31) == 0x0DC8));
    start(0x7E);
    transmit(1, 100, 0);
    CHECK((sent == 1) && (rx_status(0) == 0x8000));
    phy_write(3, 0, 0x8000);
    phy_read(3, 1);
}

/* COMMAND (p. 45): the queued bits stay on until there is nothing left. */
static void
test_command(void)
{
    /* Idle, as real cards read it [1]. */
    start(0x78);
    CHECK((in(R_COMMAND) == 0x08) && (port_readb(IO, dev) == 0x08) && (mem_readl(MMIO, dev) == 0x08));
    /* What is sent is so at once. */
    transmit(1, 100, 0);
    CHECK(in(R_COMMAND) == 0x08);
    out(R_COMMAND, C_STOP_RX);
    CHECK(in(R_COMMAND) == 0x08);
    out(R_COMMAND, C_START_RX);
    CHECK(in(R_COMMAND) == 0x08);

    /* It ends at a descriptor of the host's. */
    poke(RX + 32, 0);
    CHECK((arrive(1, 100) == 1) && (in(R_COMMAND) == 0x08));
    CHECK((arrive(2, 100) == 1) && (in(R_COMMAND) == 0x00));
    out(R_COMMAND, C_RXQUEUED);
    CHECK(in(R_COMMAND) == 0x00);
    poke(RX + 32, 0x8000);
    CHECK(in(R_COMMAND) == 0x00);
    out(R_COMMAND, C_RXQUEUED);
    CHECK(in(R_COMMAND) == 0x08);
    out(R_COMMAND, C_STOP_RDMA);
    CHECK(in(R_COMMAND) == 0x00);

    /* So it does in the middle of a frame. */
    start(0x78);
    descriptor(TX, (100 << 16) | 0x8000, OUT, 40, TX + 16);
    descriptor(TX + 16, 0, OUT, 0x100000 | 60, 0);
    out(R_COMMAND, C_TXQUEUED);
    CHECK((in(R_COMMAND) == 0x08) && !(in(R_INTSTAT) & 0x40000));
}

/* Without the bus (p. 65), all that needs it waits. The data sheet does not
   tell what the queues do then. */
static void
test_bus_master(void)
{
    start(0x78);
    out(R_INTMASK, 0xFF);
    cfg_write(0, 0x04, 1, 3, dev);
    dma_in = dma_out = 0;
    memcpy(&mem[OUT], frame(1), 100);
    descriptor(TX, (100 << 16) | 0x8000, OUT, 0x100064, 0);
    CHECK(in(R_COMMAND) == 0x08);
    out(R_COMMAND, C_STOP_RDMA);
    CHECK(in(R_COMMAND) == 0x00);
    poke(RX + 16, 0);
    out(R_COMMAND, C_RXQUEUED | C_TXQUEUED);
    CHECK((in(R_COMMAND) == 0x0C) && (in(R_INTSTAT) == 0x200000) && !irq);
    CHECK((arrive(2, 100) == 0) && (arrive(2, 100) == 0));
    CHECK(net_rx(dev, (uint8_t *) memcpy(frame(3), "\x00\xE0\x29\x12\x34\x57", 6), 100) == 1);
    CHECK((sent == 0) && (dma_in == 0) && (dma_out == 0) && !irq);
    /* A write of the other bits does not give it. */
    cfg_write(0, 0x04, 1, 2, dev);
    cfg_write(0, 0x05, 1, 1, dev);
    cfg_write(0, 0x04, 1, 3, dev);
    CHECK((in(R_COMMAND) == 0x0C) && (dma_in == 0));
    /* It goes on once it has it, with no other write. */
    cfg_write(0, 0x04, 1, 7, dev);
    cfg_write(0, 0x05, 1, 0, dev);
    CHECK((sent == 1) && !memcmp(last, frame(1), 100) && (peek(TX) == ((100 << 16) | 0x03)));
    CHECK((in(R_COMMAND) == 0x08) && irq && (in(R_INTSTAT) == 0x2500C0));
    CHECK((arrive(2, 100) == 1) && !memcmp(rx_data(0), frame(2), 100) && (in(R_INTSTAT) == 0x2500C5));
    CHECK(in(R_COMMAND) == 0x00);

    /* A queue without a descriptor tells so only then. */
    start(0x78);
    out(R_INTMASK, 0x04);
    poke(RX, 0);
    cfg_write(0, 0x04, 1, 3, dev);
    out(R_COMMAND, C_RXQUEUED);
    CHECK((in(R_COMMAND) == 0x08) && !irq);
    cfg_write(0, 0x04, 1, 7, dev);
    CHECK((in(R_COMMAND) == 0x00) && irq);

    /* It does not look again when it has the bus already. */
    start(0x78);
    dma_in = 0;
    cfg_write(0, 0x04, 1, 7, dev);
    cfg_write(0, 0x04, 1, 6, dev);
    CHECK((dma_in == 0) && (io_mapped == 0) && mem_mapped);
    cfg_write(0, 0x04, 1, 7, dev);
    CHECK(dma_in == 0);

    /* The transmit queue can be stopped (p. 45), and ends as if there were no
       more (p. 18). STOP_RX does not do so. TXQUEUED takes the transmit queue
       empty interrupt back. */
    start(0x78);
    transmit(1, 100, 0);
    CHECK((in(R_INTSTAT) & 0xC0) == 0xC0);
    cfg_write(0, 0x04, 1, 3, dev);
    transmit(1, 100, 0);
    CHECK((sent == 1) && ((in(R_INTSTAT) & 0x400C0) == 0x40));
    out(R_INTSTAT, 0x40);
    out(R_COMMAND, C_STOP_RX);
    CHECK((in(R_COMMAND) == 0x0C) && ((in(R_INTSTAT) & 0x400C0) == 0));
    out(R_COMMAND, C_STOP_TDMA);
    CHECK((in(R_COMMAND) == 0x08) && ((in(R_INTSTAT) & 0x400C0) == 0x40040));
    cfg_write(0, 0x04, 1, 7, dev);
    CHECK((sent == 1) && (peek(TX) == ((100 << 16) | 0x8000)));
    /* There is nothing to stop. */
    out(R_INTSTAT, 0x40);
    out(R_COMMAND, C_STOP_TDMA);
    CHECK((in(R_INTSTAT) & 0x400C0) == 0x40000);
    out(R_COMMAND, C_TXQUEUED);
    CHECK((sent == 2) && !memcmp(last, frame(1), 100));

    /* In the middle of a frame, it does not end (p. 18). */
    start(0x78);
    memcpy(&mem[OUT], frame(1), 100);
    descriptor(TX, (100 << 16) | 0x8000, OUT, 40, TX + 16);
    descriptor(TX + 16, 0, OUT + 40, 0x100000 | 60, 0);
    out(R_COMMAND, C_TXQUEUED);
    cfg_write(0, 0x04, 1, 3, dev);
    out(R_COMMAND, C_TXQUEUED);
    out(R_COMMAND, C_STOP_TDMA);
    CHECK((in(R_COMMAND) == 0x08) && ((in(R_INTSTAT) & 0x400C0) == 0));
    cfg_write(0, 0x04, 1, 7, dev);
    poke(TX + 16, 0x8000);
    out(R_COMMAND, C_TXQUEUED);
    CHECK((sent == 1) && !memcmp(last, frame(1), 100));

    /* Frames that wait in the chip go on waiting. */
    start(0x7A);
    out(R_COMMAND, C_STOP_RDMA);
    transmit(1, 100, 0);
    cfg_write(0, 0x04, 1, 3, dev);
    out(R_COMMAND, C_RXQUEUED);
    CHECK((in(R_COMMAND) == 0x08) && !(in(R_INTSTAT) & 0x200001) && (rx_status(0) == 0x8000));
    cfg_write(0, 0x04, 1, 7, dev);
    CHECK((in(R_INTSTAT) & 0x200001) == 0x200001);
    CHECK(!memcmp(rx_data(0), frame(1), 100));

    /* Nothing is left of either queue after a reset. */
    for (int hard = 0; hard < 2; hard++) {
        start(0x78);
        cfg_write(0, 0x04, 1, 3, dev);
        transmit(1, 100, 0);
        CHECK(in(R_COMMAND) == 0x0C);
        if (hard)
            hard_reset();
        else {
            out(R_GENCTL, 0x01);
            cfg_write(0, 0x04, 1, 7, dev);
        }
        CHECK((in(R_COMMAND) == 0x00) && (sent == 0) && ((in(R_INTSTAT) & 0x400FF) == 0x40000));
    }
}

/* Frames that are not kept (MPCNT, pp. 30, 46 and 51) */
static void
test_missed(void)
{
    /* In monitor mode, those that would have been. */
    start(0x78);
    out(R_RXCON, 0x4C);
    out(R_INTMASK, 0x200);
    CHECK((arrive(1, 100) == 1) && (arrive(2, 100) == 1));
    CHECK(net_rx(dev, (uint8_t *) memcpy(frame(3), "\x00\xE0\x29\x12\x34\x57", 6), 100) == 1);
    CHECK(net_rx(dev, (uint8_t *) memset(frame(3), 0xFF, 6), 100) == 1);
    CHECK((rx_status(0) == 0x8000) && !(in(R_INTSTAT) & 0x01));
    CHECK((in(R_MPCNT) == 3) && (in(R_MPCNT) == 0));
    CHECK((in(R_CRCCNT) == 0) && (in(R_ALICNT) == 0));

    /* The interrupt comes at 192, and once. It stops at 255. */
    for (int i = 1; i <= 300; i++) {
        CHECK(arrive(1, 60) == 1);
        CHECK(irq == (i == 192));
        CHECK((in(R_INTSTAT) & 0xFFFF) == ((i == 192) ? 0x200 : 0));
        out(R_INTSTAT, 0x200);
        CHECK(!irq);
    }
    CHECK(port_readb(IO + R_MPCNT, dev) == 255);
    for (int i = 1; i <= 191; i++)
        arrive(1, 60);
    CHECK(!irq);
    CHECK((mem_readl(MMIO + R_MPCNT, dev) == 191) && (in(R_MPCNT) == 0));

    /* Not those that would not get to the receiver, */
    out(R_COMMAND, C_STOP_RX);
    CHECK(arrive(1, 100) == 1);
    out(R_COMMAND, C_START_RX);
    link_state(card.card_drv, NET_LINK_DOWN);
    CHECK(arrive(1, 100) == 1);
    link_state(card.card_drv, 0);
    phy_read(3, 1);
    out(R_TXCON, 0x7A);
    CHECK((arrive(1, 100) == 1) && (in(R_MPCNT) == 0));
    /* but those that are looped back, unless they are too short, or damaged. */
    transmit(1, 100, 0);
    transmit_own_crc(1, 63, 0);
    transmit_own_crc(1, 64, 0x80);
    CHECK((rx_status(0) == 0x8000) && (in(R_MPCNT) == 1));
    /* This does not need the bus. */
    out(R_TXCON, 0x78);
    cfg_write(0, 0x04, 1, 3, dev);
    CHECK((arrive(1, 100) == 1) && (in(R_MPCNT) == 1));
    cfg_write(0, 0x04, 1, 7, dev);
    /* None that is received, */
    out(R_RXCON, 0x0C);
    CHECK((arrive(1, 100) == 1) && (rx_status(0) == ((104 << 16) | 0x1001)) && (in(R_MPCNT) == 0));

    /* and those for which the chip has no memory. */
    start(0x7A);
    out(R_COMMAND, C_STOP_RDMA);
    for (int i = 0; i < 3; i++)
        transmit(i, 1500, 0);
    CHECK((in(R_MPCNT) == 0) && !(in(R_INTSTAT) & 0x08));
    for (int i = 0; i < 192; i++) {
        CHECK(!(in(R_INTSTAT) & 0x200));
        transmit(i, 1500, 0);
        CHECK(in(R_INTSTAT) & 0x08);
    }
    CHECK((in(R_INTSTAT) & 0x200) && (in(R_MPCNT) == 192));
}

/* BMCR bit 14 (QS6612, table 10 and p. 27) */
static void
test_phy_loopback(void)
{
    static const struct {
        uint16_t bmcr;
        uint8_t  txcon;
        uint16_t phyctl;
        bool     out;
        bool     back;
    } modes[] = {
        { 0x6100, 0x7E, 0x0000, false, true  },
        { 0x4100, 0x7E, 0x0000, false, true  },
        { 0x5000, 0x7E, 0x0000, false, true  },
        { 0x4001, 0x7E, 0x0000, false, true  },
        /* A station does not receive what it sends in half duplex. */
        { 0x6000, 0x78, 0x0000, false, false },
        /* The chip's own loopbacks */
        { 0x6100, 0x7A, 0x0000, false, true  },
        { 0x6100, 0x7C, 0x0000, false, true  },
        /* Isolated, or off. The packet driver of SMC sets the first for a PHY
           that it does not know. */
        { 0x4400, 0x7E, 0x0000, false, false },
        { 0x4800, 0x7E, 0x0000, false, false },
        { 0x6100, 0x7E, 0x0020, false, false },
        { 0x2100, 0x7E, 0x0000, true,  false }
    };

    for (int link = 1; link >= 0; link--) {
        link_state(card.card_drv, link ? 0 : NET_LINK_DOWN);
        for (size_t i = 0; i < (sizeof(modes) / sizeof(modes[0])); i++) {
            start(modes[i].txcon);
            phy_write(3, 0, modes[i].bmcr);
            phy_write(3, 31, modes[i].phyctl);
            transmit(1, 100, 0);
            CHECK(sent == (modes[i].out && link));
            CHECK(peek(TX) == ((100 << 16) | 0x03));
            CHECK((rx_status(0) == ((104 << 16) | 0x1001)) == modes[i].back);
            CHECK(!modes[i].back || !memcmp(rx_data(0), frame(1), 100));
            /* Nothing comes from the network, */
            CHECK(arrive(2, 100) == 1);
            CHECK((rx_status(modes[i].back) == 0x8000) == !(modes[i].out && link));
            /* and nothing is counted as missed. */
            CHECK(in(R_MPCNT) == 0);
            phy_write(3, 0, 0x8000);
        }
    }
    link_state(card.card_drv, 0);

    /* It leaves the link as it is, and ends with the bit. */
    phy_write(3, 0, 0x8000);
    phy_read(3, 1);
    phy_write(3, 0, 0x7000);
    CHECK((phy_read(3, 0) == 0x7000) && (phy_read(3, 1) == 0x782D));
    start(0x7E);
    phy_write(3, 0, 0x3000);
    transmit(1, 100, 0);
    CHECK((sent == 1) && (rx_status(0) == 0x8000));
    CHECK((arrive(2, 100) == 1) && !memcmp(rx_data(0), frame(2), 100));
    phy_write(3, 0, 0x8000);
}

/* Cases that differ in little from others: large buffers, empty fragments, both
   forms of a transmit list, and what goes first once there is the bus. */
static void
test_queue_details(void)
{
    /* The length of a buffer has 16 bits (p. 42). */
    for (uint32_t size = 0x1000; size <= 0x8000; size *= 2) {
        start(0x78);
        rx_buffer(0, size);
        CHECK(arrive(1, 1000) == 1);
        CHECK((rx_status(0) == ((1004 << 16) | 0x1001)) && !memcmp(rx_data(0), frame(1), 1000));
        CHECK(rx_status(1) == 0x8000);
        start(0x78);
        memcpy(&mem[OUT], frame(1), 1000);
        descriptor(TX, (1000 << 16) | 0x8000, OUT, size, 0);
        out(R_COMMAND, C_TXQUEUED);
        CHECK((sent == 1) && (last_len == 1000) && !memcmp(last, frame(1), 1000));
    }

    for (int lengths_first = 0; lengths_first < 2; lengths_first++) {
        static const uint32_t sizes[5] = { 0, 30, 0, 70, 0 };
        uint32_t              form     = lengths_first ? 0x20000 : 0;
        uint32_t              from     = 0;

        /* Fragments without data are passed over, wherever they are. */
        start(0x78);
        memset(&mem[FRAG], 0xEE, 0x1000);
        poke(LIST, 5);
        for (int i = 0; i < 5; i++) {
            poke(LIST + 4 + (i * 8) + (lengths_first * 4), FRAG + (i * 0x100));
            poke(LIST + 8 + (i * 8) - (lengths_first * 4), (i == 3) ? 200 : sizes[i]);
        }
        rx_list(0, form);
        CHECK((arrive(1, 100) == 1) && (rx_status(0) == ((104 << 16) | 0x1001)));
        CHECK(!memcmp(&mem[FRAG + 0x100], frame(1), 30) && !memcmp(&mem[FRAG + 0x300], frame(1) + 30, 70));
        CHECK((mem[FRAG] == 0xEE) && (mem[FRAG + 0x11E] == 0xEE) && (mem[FRAG + 0x200] == 0xEE) && (mem[FRAG + 0x400] == 0xEE));

        for (int i = 0; i < 5; i++) {
            memcpy(&mem[OUT + (i * 0x100)], frame(1) + from, sizes[i]);
            poke(LIST + 4 + (i * 8) + (lengths_first * 4), OUT + (i * 0x100));
            poke(LIST + 8 + (i * 8) - (lengths_first * 4), sizes[i]);
            from += sizes[i];
        }
        descriptor(TX, (100 << 16) | 0x8000, LIST, 0x10000 | form, 0);
        out(R_COMMAND, C_TXQUEUED);
        CHECK((sent == 1) && (last_len == 100) && !memcmp(last, frame(1), 100));
    }

    /* A frame that waited in the chip comes before one that is sent later. */
    start(0x7A);
    out(R_COMMAND, C_STOP_RDMA);
    transmit(1, 100, 0);
    CHECK(rx_status(0) == 0x8000);
    cfg_write(0, 0x04, 1, 3, dev);
    out(R_COMMAND, C_RXQUEUED);
    transmit(2, 200, 0);
    CHECK((rx_status(0) == 0x8000) && (in(R_COMMAND) == 0x0C));
    cfg_write(0, 0x04, 1, 7, dev);
    CHECK((rx_status(0) == ((104 << 16) | 0x1001)) && !memcmp(rx_data(0), frame(1), 100));
    CHECK((rx_status(1) == ((204 << 16) | 0x1001)) && !memcmp(rx_data(1), frame(2), 200));
}

/* What a host can send itself in loopback, with a CRC that it made (NOCRC):
   damaged frames and runts (pp. 29, 30, 41, 47 and 53). */
static void
test_errors(void)
{
    static const uint8_t check[10] = "123456789";
    uint8_t              buf[14];

    /* The test's own CRC is that which is usual. */
    memcpy(buf, check, 9);
    add_crc(buf, 9);
    CHECK((buf[9] == 0x26) && (buf[10] == 0x39) && (buf[11] == 0xF4) && (buf[12] == 0xCB));

    for (int wrong = 0; wrong < 2; wrong++) {
        for (int mode = 0; mode < 8; mode++) {
            bool errors  = mode & 1;
            bool runts   = mode & 2;
            bool monitor = mode & 4;

            for (int len = 9; len <= 1522; len = (len < 70) ? (len + 1) : (len + 1452)) {
                bool     runt   = len < 64;
                bool     there  = (len >= 10) && (!runt || runts);
                bool     keep   = there && (!wrong || errors);
                uint32_t status = ((uint32_t) len << 16) | 0x1000 | (wrong ? (runt ? 0 : 4) : 1);

                start(0x7A);
                out(R_RXCON, 0x0C | (mode & 3) | (monitor ? 0x40 : 0));
                transmit_own_crc(1, len, wrong << (len & 7));
                CHECK(rx_status(0) == ((keep && !monitor) ? status : 0x8000));
                CHECK(((in(R_INTSTAT) & 0x01) == 0x01) == (keep && !monitor));
                CHECK(((in(R_INTSTAT) & 0x10) == 0x10) == (there && wrong && !runt && !monitor));
                CHECK(in(R_CRCCNT) == (there && wrong && !runt));
                CHECK((in(R_ALICNT) == 0) && (in(R_MPCNT) == (keep && monitor)));
                CHECK(sent == 0);
                /* As it was sent, with the CRC of the host. */
                if (keep && !monitor)
                    CHECK(!memcmp(rx_data(0), &mem[OUT], len) && (rx_data(0)[len] == 0));
            }
        }
    }

    /* Its status waits with it. */
    start(0x7A);
    out(R_RXCON, 0x0F);
    out(R_COMMAND, C_STOP_RDMA);
    transmit_own_crc(1, 100, 1);
    transmit_own_crc(2, 30, 0);
    transmit(3, 80, 0);
    out(R_RXCON, 0x0C);
    out(R_COMMAND, C_RXQUEUED);
    CHECK((rx_status(0) == ((100 << 16) | 0x1004)) && (rx_data(0)[100] == 0) && (rx_data(0)[99] != 0));
    CHECK((rx_status(1) == ((30 << 16) | 0x1001)) && !memcmp(rx_data(1), frame(2), 26));
    CHECK((rx_status(2) == ((84 << 16) | 0x1001)) && is_whole(rx_data(2), 3, 80));
    CHECK(in(R_INTSTAT) & 0x200000);

    /* The counter has its interrupt as well, and stops. */
    start(0x7A);
    out(R_INTMASK, 0x200);
    for (int i = 1; i <= 300; i++) {
        transmit_own_crc(1, 100, 1);
        CHECK(irq == (i >= 192));
    }
    CHECK((in(R_CRCCNT) == 255) && (in(R_CRCCNT) == 0) && (rx_status(0) == 0x8000));

    /* What is a runt is set with the slot time, in units of 32 bit times less
       one (pp. 29 and 54). */
    for (int slot = 0; slot < 32; slot++) {
        int size = (slot + 1) * 4;

        for (int len = size - 1; len <= size; len++) {
            if (len < 10)
                continue;
            start((slot << 3) | 2);
            transmit_own_crc(1, len, 0);
            CHECK((rx_status(0) == 0x8000) == (len < size));
            start(slot << 3);
            if (len < 64)
                continue;
            CHECK(arrive(1, len - 4) == 1);
            CHECK((rx_status(0) == 0x8000) == (len < size));
            out(R_RXCON, 0x0E);
            CHECK((arrive(2, len - 4) == 1) && (rx_status(len >= size) != 0x8000));
        }
    }
    /* A short frame is one of 64 bytes here. */
    start(0x78);
    CHECK((arrive(1, 10) == 1) && (rx_status(0) == ((64 << 16) | 0x1001)));
    start(0x80);
    CHECK((arrive(1, 10) == 1) && (rx_status(0) == 0x8000));
}

/* EERDY goes off for 1.28 to 2.56 us with each write of EECTL (p. 31). */
static void
test_eeprom_ready(void)
{
    start(0x78);
    for (int access = 0; access < 3; access++) {
        uint64_t before = tsc;

        CHECK((in(R_EECTL) & 0x60) == 0x60);
        if (access == 0)
            port_writel(IO + R_EECTL, 0x01, dev);
        else if (access == 1)
            port_writeb(IO + R_EECTL, 0x01, dev); /* as FreeBSD does */
        else
            mem_writew(MMIO + R_EECTL, 0x01, dev);
        CHECK(in(R_EECTL) == 0x41);
        tsc = before + ((66 * 128) / 100);
        CHECK((in(R_EECTL) == 0x41) && (port_readb(IO + R_EECTL, dev) == 0x41));
        tsc = before + ((66 * 256) / 100) + 1;
        CHECK(in(R_EECTL) == 0x61);
        /* Neither a read nor another register does so. */
        out(R_NVCTL, 0x04);
        tsc -= 1000;
        CHECK(in(R_EECTL) == 0x61);
    }
    /* The time can start anew. */
    port_writel(IO + R_EECTL, 0x00, dev);
    tsc = 1;
    CHECK(in(R_EECTL) == 0x60);
    tsc = 1000;
}

/* GENCTL's bit 14 is the reset line of the PHY (p. 48). */
static void
test_phy_reset(void)
{
    start(0x7E);
    phy_write(3, 4, 0x0061);
    phy_write(3, 30, 0x0050);
    out(R_GENCTL, 0x4012);
    CHECK(in(R_GENCTL) == 0x4012);
    CHECK(in(R_INTSTAT) & 0x8000); /* from before */
    out(R_INTSTAT, 0x8000);
    /* It does not answer, */
    for (int reg = 0; reg < 32; reg++) {
        CHECK(phy_read(3, reg) == 0xFFFF);
        CHECK(!(in(R_MIICTRL) & 0x08));
        phy_write(3, reg, 0x0000);
    }
    /* does not send or receive, */
    transmit(1, 100, 0);
    CHECK((sent == 0) && (peek(TX) == ((100 << 16) | 0x03)));
    CHECK((arrive(1, 100) == 1) && (rx_status(0) == 0x8000));
    link_state(card.card_drv, NET_LINK_DOWN);
    link_state(card.card_drv, 0);
    CHECK((arrive(1, 100) == 1) && (rx_status(0) == 0x8000));
    /* and has no interrupt. The chip loops back without it. */
    CHECK((in(R_INTSTAT) & 0x8000) == 0);
    out(R_TXCON, 0x7A);
    transmit(1, 100, 0);
    CHECK((rx_status(0) == ((104 << 16) | 0x1001)) && is_whole(rx_data(0), 1, 100));
    out(R_TXCON, 0x7E);
    /* Other writes with the bit on change nothing. */
    out(R_GENCTL, 0x4512);
    CHECK((phy_read(3, 0) == 0xFFFF) && (in(R_GENCTL) == 0x4512));

    /* After it, it is as new, with a link. */
    out(R_GENCTL, 0x0512);
    CHECK((phy_read(3, 1) == 0x782D) && (phy_read(3, 0) == 0x3000) && (phy_read(3, 4) == 0x01E1) && (phy_read(3, 30) == 0x0000));
    transmit(1, 100, 0);
    CHECK(sent == 1);
    CHECK((arrive(2, 100) == 1) && (rx_status(1) == ((104 << 16) | 0x1001)));
    /* A write without the bit does not reset it. */
    phy_write(3, 4, 0x0061);
    out(R_GENCTL, 0x0112);
    CHECK(phy_read(3, 4) == 0x0061);

    /* Linux: with a soft reset, which takes it off. NVCTL and the PHY's address
       are as they were. */
    for (int before = 0; before < 2; before++) {
        for (int with = 0; with < 2; with++) {
            phy_write(3, 4, 0x0061);
            if (before)
                out(R_GENCTL, 0x4000);
            out(R_GENCTL, with ? 0x4001 : 0x0001);
            CHECK(in(R_GENCTL) == 0x100);
            CHECK(phy_read(3, 4) == ((before || with) ? 0x01E1 : 0x0061));
            CHECK(phy_read(3, 1) == 0x782D);
        }
    }
    /* A hard reset does as well. */
    phy_write(3, 4, 0x0061);
    out(R_GENCTL, 0x4000);
    hard_reset();
    CHECK((phy_read(3, 4) == 0x01E1) && (phy_read(3, 1) == 0x782D));
}

/* MMCTL needs the serial management interface, which is on after a reset
   (MIICFG bit 4, p. 52). */
static void
test_management(void)
{
    start(0x78);
    CHECK(in(R_MIICFG) == 0x14);
    phy_write(3, 4, 0x0061);
    out(R_MIICFG, 0xEF);
    CHECK(in(R_MIICFG) == 0xE7);
    CHECK((phy_read(3, 4) == 0xFFFF) && !(in(R_MIICTRL) & 0x08));
    phy_write(3, 4, 0x0021);
    /* The PHY works without it. */
    transmit(1, 100, 0);
    CHECK((sent == 1) && (arrive(1, 100) == 1) && (rx_status(0) == ((104 << 16) | 0x1001)));
    out(R_MIICFG, 0x10);
    CHECK((phy_read(3, 4) == 0x0061) && (in(R_MIICTRL) & 0x08));
    phy_write(3, 4, 0x01E1);
}

int
main(void)
{
    setup();
    CHECK((dev->io_base == IO) && (dev->mmio_base == MMIO));
    CHECK(in(R_INTSTAT) == 0x268000);

    test_eeprom();
    test_receive();
    test_receive_buffers();
    test_receive_queue();
    test_receive_lists();
    test_filter();
    test_transmit();
    test_transmit_buffers();
    test_transmit_lists();
    test_transmit_giants();
    test_loopback();
    test_interrupts();
    test_interrupt_line();
    test_own_registers();
    test_windows();
    test_most_frames();
    test_most_descriptors();
    test_mii();
    test_phy_dumps();
    test_phy_modes();
    test_phy_interrupt();
    test_link();
    test_no_link();
    test_pci();
    test_sizes();
    test_parts();
    test_resets();
    test_addresses();
    test_registers();
    test_config_space();
    test_station_address();
    test_eeprom_lines();
    test_lengths();
    test_single_bits();
    test_command();
    test_bus_master();
    test_missed();
    test_phy_loopback();
    test_queue_details();
    test_errors();
    test_eeprom_ready();
    test_phy_reset();
    test_management();

    smc_epic100_device.close(dev);
    CHECK((closed == 5) && (freed == dev));
    printf("%d failures\n", failures);
    return !!failures;
}
