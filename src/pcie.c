/* SPDX-License-Identifier: MIT */

#include "adt.h"
#include "pcie.h"
#include "pmgr.h"
#include "string.h"
#include "tunables.h"
#include "utils.h"

/*
 * The ADT uses 17 register sets:
 *
 * 0:  90000000 00000006 10000000 00000000  ECAM
 * 1:  80000000 00000006 00040000 00000000  RC
 * 2:  80080000 00000006 00090000 00000000  PHY
 * 3:  800c0000 00000006 00020000 00000000  PHY IP
 * 4:  8c000000 00000006 00004000 00000000  AXI
 * 5:  3d2bc000 00000000 00001000 00000000  fuses
 * 6:  81000000 00000006 00008000 00000000  port 0 config
 * 7:  81010000 00000006 00001000 00000000  port 0 LTSSM debug
 * 8:  80084000 00000006 00004000 00000000  port 0 PHY
 * 9:  800c8000 00000006 00016610 00000000  port 0 PHY IP
   <macOS 12.0 RC and later add a per-port Intr2AXI reg here>
 * 10: 82000000 00000006 00008000 00000000  port 1 config
 * 11: 82010000 00000006 00001000 00000000  port 1 LTSSM debug
 * 12: 80088000 00000006 00004000 00000000  port 1 PHY
 * 13: 800d0000 00000006 00006000 00000000  port 1 PHY IP
   <...>
 * 14: 83000000 00000006 00008000 00000000  port 2 config
 * 15: 83010000 00000006 00001000 00000000  port 2 LTSSM debug
 * 16: 8008c000 00000006 00004000 00000000  port 2 PHY
 * 17: 800d8000 00000006 00006000 00000000  port 2 PHY IP
   <...>
 */

/* PHY registers */

#define APCIE_PHY_CTRL             0x000
#define APCIE_PHY_CTRL_CLK0REQ     BIT(0)
#define APCIE_PHY_CTRL_CLK1REQ     BIT(1)
#define APCIE_PHY_CTRL_CLK0ACK     BIT(2)
#define APCIE_PHY_CTRL_CLK1ACK     BIT(3)
#define APCIE_PHY_CTRL_RESET_T8103 BIT(7)
#define APCIE_PHY_CTRL_RESET_T8132 BIT(4)

#define APCIE_PHYIF_CTRL     0x024
#define APCIE_PHYIF_CTRL_RUN BIT(0)

/* PHY common registers */
#define APCIE_PHYCMN_CLK         0x000
#define APCIE_PHYCMN_CLK_MODE    GENMASK(1, 0) /* Guesswork */
#define APCIE_PHYCMN_CLK_MODE_ON 1
#define APCIE_PHYCMN_CLK_100MHZ  BIT(31)

/* Port registers */

#define APCIE_PORT_LINKSTS      0x208
#define APCIE_PORT_LINKSTS_UP   BIT(0)
#define APCIE_PORT_LINKSTS_BUSY BIT(2)
#define APCIE_PORT_LINKSTS_L2   BIT(6)

#define APCIE_PORT_APPCLK    0x800
#define APCIE_PORT_APPCLK_EN BIT(0)

#define APCIE_PORT_STATUS     0x804
#define APCIE_PORT_STATUS_RUN BIT(0)

#define APCIE_PORT_RESET     0x814
#define APCIE_PORT_RESET_DIS BIT(0)

#define APCIE_T602X_PORT_RESET  0x82c
#define APCIE_T602X_PORT_MSIMAP 0x3800

/* PCIe capability registers */
#define PCIE_CAP_BASE    0x70
#define PCIE_LNKCAP      0x0c
#define PCIE_LNKCAP_SLS  GENMASK(3, 0)
#define PCIE_LNKCAP_MLW  GENMASK(9, 4)
#define PCIE_LNKCAP2     0x2c
#define PCIE_LNKCAP2_SLS GENMASK(6, 1)
#define PCIE_LNKCTL2     0x30
#define PCIE_LNKCTL2_TLS GENMASK(3, 0)

/* DesignWare PCIe Core registers */

#define DWC_DBI_RO_WR    0x8bc
#define DWC_DBI_RO_WR_EN BIT(0)

#define DWC_DBI_PORT_LINK_CONTROL        0x710
#define DWC_DBI_PORT_LINK_DLL_LINK_EN    BIT(5)
#define DWC_DBI_PORT_LINK_FAST_LINK_MODE BIT(7)
#define DWC_DBI_PORT_LINK_MODE           GENMASK(21, 16)
#define DWC_DBI_PORT_LINK_MODE_1_LANE    0x1
#define DWC_DBI_PORT_LINK_MODE_2_LANES   0x3
#define DWC_DBI_PORT_LINK_MODE_4_LANES   0x7
#define DWC_DBI_PORT_LINK_MODE_8_LANES   0xf
#define DWC_DBI_PORT_LINK_MODE_16_LANES  0x1f

#define DWC_DBI_LINK_WIDTH_SPEED_CONTROL 0x80c
#define DWC_DBI_LINK_WIDTH               GENMASK(12, 8)
#define DWC_DBI_SPEED_CHANGE             BIT(17)

#define PHY_STRIDE   0x4000
#define PHYIP_STRIDE 0x40000

struct fuse_bits {
    u16 src_reg;
    u16 tgt_reg;
    u8 src_bit;
    u8 tgt_bit;
    u8 width;
};

const struct fuse_bits pcie_fuse_bits_t8103[] = {
    {0x0084, 0x6238, 4, 0, 6},   {0x0084, 0x6220, 10, 14, 3}, {0x0084, 0x62a4, 13, 17, 2},
    {0x0418, 0x522c, 27, 9, 2},  {0x0418, 0x522c, 13, 12, 3}, {0x0418, 0x5220, 18, 14, 3},
    {0x0418, 0x52a4, 21, 17, 2}, {0x0418, 0x522c, 23, 16, 5}, {0x0418, 0x5278, 23, 20, 3},
    {0x0418, 0x5018, 31, 2, 1},  {0x041c, 0x1204, 0, 2, 5},   {},
};

const struct fuse_bits pcie_fuse_bits_t6000[] = {
    {0x004c, 0x1004, 3, 2, 5},   {0x0048, 0x522c, 26, 16, 5}, {0x0048, 0x522c, 29, 9, 2},
    {0x0048, 0x522c, 26, 12, 3}, {0x0048, 0x522c, 26, 16, 5}, {0x0048, 0x52a4, 24, 17, 2},
    {0x004c, 0x5018, 2, 3, 1},   {0x0048, 0x50a4, 14, 17, 2}, {0x0048, 0x62a4, 14, 17, 2},
    {0x0048, 0x6220, 8, 14, 3},  {0x0048, 0x6238, 2, 0, 6},   {},
};

/* clang-format off */
const struct fuse_bits pcie_fuse_bits_t8112[] = {
    {0x0490, 0x6238, 0, 0, 6},   {0x0490, 0x6220, 6, 14, 3},  {0x0490, 0x62a4, 12, 17, 2},
    {0x0490, 0x5018, 14, 2, 1},  {0x0490, 0x5220, 15, 14, 3}, {0x0490, 0x52a4, 18, 17, 2},
    {0x0490, 0x5278, 20, 20, 3}, {0x0490, 0x522c, 23, 12, 3}, {0x0490, 0x522c, 26, 9, 2},
    {0x0490, 0x522c, 28, 16, 4}, {0x0494, 0x522c, 0, 20, 1},  {0x0494, 0x1204, 5, 2, 5},
    {},
};
/* clang-format on */

enum apcie_type {
    APCIE_T81XX = 0,
    APCIE_T602X = 1,
    APCIE_T8122 = 2,
    APCIE_T6031 = 3,
    APCIE_T8132 = 4,
    APCIE_T8010 = 5,
};

struct reg_info {
    enum apcie_type type;
    enum apcie_type compat;
    int shared_reg_count;
    int config_idx;
    int rc_idx;
    int phy_common_idx;
    int phy_idx;
    u32 phy_ctrl_reset;
    int phy_ip_idx;
    int axi_idx;
    int fuse_idx;
    bool alt_phy_start;
};

static const struct reg_info regs_t8xxx_t600x = {
    .type = APCIE_T81XX,
    .compat = APCIE_T81XX,
    .shared_reg_count = 6,
    .config_idx = 0,
    .rc_idx = 1,
    .phy_common_idx = -1,
    .phy_idx = 2,
    .phy_ctrl_reset = APCIE_PHY_CTRL_RESET_T8103,
    .phy_ip_idx = 3,
    .axi_idx = 4,
    .fuse_idx = 5,
};

static const struct reg_info regs_t602x = {
    .type = APCIE_T602X,
    .compat = APCIE_T602X,
    .shared_reg_count = 8,
    .config_idx = 0,
    .rc_idx = 1,
    // 2 = phy unknown?
    .phy_common_idx = 3,
    .phy_idx = 4,
    .phy_ctrl_reset = APCIE_PHY_CTRL_RESET_T8103,
    .phy_ip_idx = 5,
    .axi_idx = 6,
    .fuse_idx = 7,
};

static const struct reg_info regs_t8122 = {
    .type = APCIE_T8122,
    .compat = APCIE_T8122,
    .shared_reg_count = 7,
    .config_idx = 0,
    .rc_idx = 1,
    .phy_common_idx = 2,
    .phy_idx = 2,
    .phy_ctrl_reset = APCIE_PHY_CTRL_RESET_T8103,
    .phy_ip_idx = 3,
    .axi_idx = 4,
    .fuse_idx = 5,
};

static const struct reg_info regs_t8132 = {
    .type = APCIE_T8132,
    .compat = APCIE_T8122,
    .shared_reg_count = 7,
    .config_idx = 0,
    .rc_idx = 1,
    .phy_common_idx = 2,
    .phy_idx = 2,
    .phy_ctrl_reset = APCIE_PHY_CTRL_RESET_T8132,
    .phy_ip_idx = 3,
    .axi_idx = 4,
    .fuse_idx = 5,
};

static const struct reg_info regs_t6031 = {
    .type = APCIE_T6031,
    .compat = APCIE_T8122,
    .shared_reg_count = 8,
    .config_idx = 0,
    .rc_idx = 1,
    .phy_common_idx = 2,
    .phy_idx = 2,
    .phy_ctrl_reset = APCIE_PHY_CTRL_RESET_T8103,
    .phy_ip_idx = 3,
    .axi_idx = 4,
};

static const struct reg_info regs_t8010 = {
    .type = APCIE_T8010,
    .compat = APCIE_T8010,
};

static bool pcie_initialized = false;

enum PCIE_CONTROLLERS {
    APCIE,
    APCIE_GE0,
    APCIE_GE1,
    NUM_CONTROLLERS,
};

#define MAX_PHYS 4

struct state {
    int num_phys;
    u64 rc_base;
    u64 axi_base;
    u64 phy_common_base;
    u64 phy_base[MAX_PHYS];
    u64 phy_ip_base[MAX_PHYS];
    u64 fuse_base;
    u32 port_count;
    u64 port_base[8];
    u64 port_ltssm_base[8];
    u64 port_phy_base[8];
    u64 port_intr2axi_base[8];
    const struct reg_info *pcie_regs;
    u64 gpio_base;
    u32 perst_gpio;
    bool powered;
    bool initialized;
};

static struct state controllers[NUM_CONTROLLERS];

enum pcie_controller_result {
    PCIE_CONTROLLER_REQUIRED_FAILED = -2,
    PCIE_CONTROLLER_FAILED = -1,
    PCIE_CONTROLLER_OK = 0,
    PCIE_CONTROLLER_NOT_FOUND = 1,
};

struct t8010_gpio_function {
    u32 phandle;
    char fourcc[4];
    u32 gpio;
    u32 flags;
} PACKED;

struct t8010_simple_function {
    u32 phandle;
    char fourcc[4];
} PACKED;

struct t8010_port_function {
    u32 phandle;
    char fourcc[4];
    u32 bridge_phandle;
} PACKED;

#define T8010_GPIO_DATA     BIT(0)
#define T8010_GPIO_IRQ_MASK GENMASK(3, 1)
#define T8010_GPIO_OUTPUT   BIT(1)
#define T8010_GPIO_PERIPH   BIT(5)
#define T8010_GPIO_CFG_DONE BIT(9)

/* ADT FourCC values are stored as little-endian u32s ("GPIO" is raw "OIPG"). */
#define T8010_GPIO_FUNCTION_FOURCC_RAW "OIPG"
#define T8010_FORCE_ACTIVE_FOURCC_RAW  "tcaF"
#define T8010_PORT_CONTROL_FOURCC_RAW  "CtrP"

#define T8010_DART_BASE               0x601008000
#define T8010_DART_DIAG_VALUE         0x00000100
#define T8010_DART_FETCH_VALUE        0x000e0303
#define T8010_DART_EXPECTED_OPTIONS   7
#define T8010_DART_EXPECTED_PAGE_SIZE 0x1000
#define T8010_DART_EXPECTED_VM_SIZE   0x3c000000
#define T8010_DART_EXPECTED_VM_OFFSET 0x0800000080000000ULL

#define T8010_NVMMU_BASE              0x601004000
#define T8010_NVMMU_SART_BASE         0x8bee00000
#define T8010_NVMMU_SART_SIZE         0x01200000
#define T8010_NVMMU_SART_VIRTUAL_BASE 0xbc000000
#define T8010_NVMMU_VIRTUAL_BASE      0x40000000
#define T8010_NVMMU_TAGS              64
#define T8010_NVMMU_SGL_ENTRIES       256

#define T8010_NVME_CONFIG_OFFSET 0x100000
#define T8010_NVME_BAR0_BUS      0xc0000000
#define T8010_NVME_BAR0_CPU      0x7c0000000
#define T8010_NVME_CAP           0x0000
#define T8010_NVME_VS            0x0008
#define T8010_NVME_CC            0x0014
#define T8010_NVME_CSTS          0x001c
#define T8010_NVME_INIT_REGULAR  0x1800
#define T8010_NVME_INIT_DEBUG    0x1804
#define T8010_NVME_HMB_SIZE_REQ  0x1808
#define T8010_NVME_HMB_ALIGN_REQ 0x180c
#define T8010_NVME_HMB_ADDR_LO   0x1810
#define T8010_NVME_HMB_ADDR_HI   0x1814
#define T8010_NVME_HMB_CONTROL   0x1818
#define T8010_NVME_CORE_MASK     0x1824
#define T8010_NVME_LOG_SIZE      0x1828
#define T8010_NVME_FW_MARKER     0x1b18

#define T8010_SOC_CHIP_ID_REG 0x20e0b8000

/* Raw T8010 GPIO modes materialized by the SecureROM GPIO helper. */
#define T8010_ROM_GPIO                 10
#define T8010_ROM_GPIO_INPUT_MASK      0x0007026e
#define T8010_ROM_GPIO_INPUT           0x00070200
#define T8010_ROM_GPIO_OUTPUT_MASK     0x0007026f
#define T8010_ROM_GPIO_OUTPUT_LOW      0x00070202
#define T8010_ROM_GPIO_OUTPUT_HIGH     0x00070203
#define T8010_ROM_GPIO_PERIPHERAL_MASK 0x0007026e
#define T8010_ROM_GPIO_PERIPHERAL      0x00070220

#define T8010_S3E_WARM_CAP            0x00000020f00103ffULL
#define T8010_S3E_WARM_VS             0x00010001
#define T8010_S3E_WARM_HMB_SIZE_D111  0x00e00000
#define T8010_S3E_WARM_HMB_SIZE_J172  0x00c00000
#define T8010_S3E_WARM_HMB_ALIGN      0x00001000
#define T8010_S3E_WARM_CORE_MASK 0x00000003
#define T8010_S3E_WARM_LOG_SIZE  0x000000ff
#define T8010_S3E_WARM_MARKER    0x00badadd
#define T8010_S3E_COLD_MARKER    0xbfbfbfbf

/* D111 and J172 Restore and normal iBoot hand off distinct boot/debug strap configurations. */
#define T8010_S3E_RESTORE_BOOT_FROM_HOST   0x00078a03
#define T8010_S3E_RESTORE_DEBUG_GPIO_D111 0x0007888e
#define T8010_S3E_RESTORE_DEBUG_GPIO_J172 0x0007000e
#define T8010_S3E_NORMAL_BOOT_FROM_HOST    0x00078a02
#define T8010_S3E_NORMAL_DEBUG_GPIO_D111  0x0007888c
#define T8010_S3E_NORMAL_DEBUG_GPIO_J172  0x0007000c

#define T8010_PCI_BUS_NUMBERS       0x00010100
#define T8010_PCI_MEMORY_BASE_LIMIT 0xc000c000

#define T8010_PCI_COMMAND_MEMORY BIT(1)
#define T8010_PCI_COMMAND_MASTER BIT(2)
#define T8010_PCI_CAP_PM         0x01
#define T8010_PCI_CAP_PCIE       0x10

#define T8010_ROM_READY_TIMEOUT_US 1000000
#define T8010_ROM_LINK_TIMEOUT_US  10000000
#define T8010_S3E_READY_ATTEMPTS   500

struct t8010_s3e_state {
    u64 cap;
    u32 vs;
    u32 cc;
    u32 csts;
    u32 init_regular;
    u32 init_debug;
    u32 hmb_size;
    u32 hmb_align;
    u32 hmb_addr_lo;
    u32 hmb_addr_hi;
    u32 hmb_control;
    u32 core_mask;
    u32 log_size;
    u32 marker;
};

enum t8010_s3e_boot_state {
    T8010_S3E_UNKNOWN,
    T8010_S3E_COLD,
    T8010_S3E_WARM,
};

static bool t8010_is_supported(void)
{
    const char *target = adt_getprop(adt, 0, "target-type", NULL);

    if (chip_id != T8010 || !target)
        return false;

    return true;
}

static void t8010_gpio_config(u64 base, u32 gpio, bool output, bool value)
{
    u64 reg = base + 4 * gpio;
    u32 val = read32(reg);

    val &= ~(T8010_GPIO_CFG_DONE | T8010_GPIO_IRQ_MASK | T8010_GPIO_DATA);
    if (output) {
        val &= ~T8010_GPIO_PERIPH;
        val |= T8010_GPIO_OUTPUT;
        if (value)
            val |= T8010_GPIO_DATA;
    } else {
        val |= T8010_GPIO_PERIPH;
    }

    write32(reg, val);
    write32(reg, val | T8010_GPIO_CFG_DONE);
}

static void t8010_gpio_rom_mode(u64 base, u32 gpio, u32 mask, u32 config)
{
    u64 reg = base + 4 * gpio;
    u32 old = read32(reg);
    u32 old_cfg_done = old & T8010_GPIO_CFG_DONE;
    u32 val = (old & ~mask) | (config & mask);

    /* Match the ROM helper: preserve an existing CFG_DONE, otherwise latch it last. */
    write32(reg, (val & ~T8010_GPIO_CFG_DONE) | old_cfg_done);
    if ((val & T8010_GPIO_CFG_DONE) && !old_cfg_done)
        write32(reg, val);
}

static int t8010_get_gpio_function(int node, const char *property,
                                   struct t8010_gpio_function *function)
{
    if (adt_getprop_copy(adt, node, property, function, sizeof(*function)) < 0 ||
        memcmp(function->fourcc, T8010_GPIO_FUNCTION_FOURCC_RAW, 4)) {
        printf("pcie: Invalid T8010 GPIO function %s\n", property);
        return -1;
    }

    return 0;
}

static int t8010_get_simple_function(int node, const char *property, const char *fourcc,
                                     struct t8010_simple_function *function)
{
    if (adt_getprop_copy(adt, node, property, function, sizeof(*function)) < 0 ||
        memcmp(function->fourcc, fourcc, 4)) {
        printf("pcie: Invalid T8010 function %s\n", property);
        return -1;
    }

    return 0;
}

static int t8010_get_port_function(int node, const char *property,
                                   struct t8010_port_function *function)
{
    if (adt_getprop_copy(adt, node, property, function, sizeof(*function)) < 0 ||
        memcmp(function->fourcc, T8010_PORT_CONTROL_FOURCC_RAW, 4)) {
        printf("pcie: Invalid T8010 port function %s\n", property);
        return -1;
    }

    return 0;
}

static int t8010_poll_range(u64 reg, u32 mask, u32 min, u32 max, u32 timeout_us)
{
    while (timeout_us--) {
        u32 value = read32(reg) & mask;

        if (value >= min && value <= max)
            return 0;
        udelay(1);
    }

    return -1;
}

static u32 t8010_find_cap(u64 config_base, u8 cap_id)
{
    u32 ptr = read32(config_base + 0x34) & 0xff;

    for (int i = 0; ptr && i < 48; i++) {
        if (ptr < 0x40 || ptr > 0xfc || (ptr & 3))
            return 0;

        u32 cap = read32(config_base + ptr);
        if ((cap & 0xff) == cap_id)
            return ptr;
        ptr = (cap >> 8) & 0xff;
    }

    return 0;
}

static void t8010_read_s3e_state(u64 bar0, struct t8010_s3e_state *state)
{
    state->cap = read32(bar0 + T8010_NVME_CAP);
    state->cap |= (u64)read32(bar0 + T8010_NVME_CAP + 4) << 32;
    state->vs = read32(bar0 + T8010_NVME_VS);
    state->cc = read32(bar0 + T8010_NVME_CC);
    state->csts = read32(bar0 + T8010_NVME_CSTS);
    state->init_regular = read32(bar0 + T8010_NVME_INIT_REGULAR);
    state->init_debug = read32(bar0 + T8010_NVME_INIT_DEBUG);
    state->hmb_size = read32(bar0 + T8010_NVME_HMB_SIZE_REQ);
    state->hmb_align = read32(bar0 + T8010_NVME_HMB_ALIGN_REQ);
    state->hmb_addr_lo = read32(bar0 + T8010_NVME_HMB_ADDR_LO);
    state->hmb_addr_hi = read32(bar0 + T8010_NVME_HMB_ADDR_HI);
    state->hmb_control = read32(bar0 + T8010_NVME_HMB_CONTROL);
    state->core_mask = read32(bar0 + T8010_NVME_CORE_MASK);
    state->log_size = read32(bar0 + T8010_NVME_LOG_SIZE);
    state->marker = read32(bar0 + T8010_NVME_FW_MARKER);
}

static bool t8010_s3e_states_equal(const struct t8010_s3e_state *a, const struct t8010_s3e_state *b)
{
    return a->cap == b->cap && a->vs == b->vs && a->cc == b->cc && a->csts == b->csts &&
           a->init_regular == b->init_regular && a->init_debug == b->init_debug &&
           a->hmb_size == b->hmb_size && a->hmb_align == b->hmb_align &&
           a->hmb_addr_lo == b->hmb_addr_lo && a->hmb_addr_hi == b->hmb_addr_hi &&
           a->hmb_control == b->hmb_control && a->core_mask == b->core_mask &&
           a->log_size == b->log_size && a->marker == b->marker;
}

static enum t8010_s3e_boot_state t8010_classify_s3e_state(const struct t8010_s3e_state *state)
{
    if (state->cap == T8010_S3E_WARM_CAP && state->vs == T8010_S3E_WARM_VS && state->cc == 0 &&
        state->csts == 0 && state->init_regular == 0 && state->init_debug == 0 &&
        (state->hmb_size == T8010_S3E_WARM_HMB_SIZE_D111 ||
         state->hmb_size == T8010_S3E_WARM_HMB_SIZE_J172) &&
        state->hmb_align == T8010_S3E_WARM_HMB_ALIGN && state->hmb_addr_lo == 0 &&
        state->hmb_addr_hi == 0 && state->hmb_control == 0 &&
        state->core_mask == T8010_S3E_WARM_CORE_MASK &&
        state->log_size == T8010_S3E_WARM_LOG_SIZE && state->marker == T8010_S3E_WARM_MARKER)
        return T8010_S3E_WARM;

    if (state->cap == 0 && state->vs == 0 && state->cc == 0 && state->csts == 0 &&
        state->init_regular == 0 && state->init_debug == 0 && state->hmb_size == 0 &&
        state->hmb_align == 0 && state->hmb_addr_lo == 0 && state->hmb_addr_hi == 0 &&
        state->hmb_control == 0 && state->core_mask == 0 && state->log_size == 0 &&
        state->marker == T8010_S3E_COLD_MARKER)
        return T8010_S3E_COLD;

    return T8010_S3E_UNKNOWN;
}

static enum t8010_s3e_boot_state t8010_get_stable_s3e_state(u64 bar0, struct t8010_s3e_state *state)
{
    struct t8010_s3e_state second;

    t8010_read_s3e_state(bar0, state);
    udelay(10000);
    t8010_read_s3e_state(bar0, &second);
    if (!t8010_s3e_states_equal(state, &second))
        return T8010_S3E_UNKNOWN;

    return t8010_classify_s3e_state(state);
}

static void t8010_print_s3e_state(const char *prefix, const struct t8010_s3e_state *state)
{
    printf("pcie: %s CAP=0x%lx VS=0x%08x CC=0x%08x CSTS=0x%08x "
           "init=0x%08x/0x%08x HMB=0x%08x/0x%08x addr=0x%08x%08x ctl=0x%08x "
           "core=0x%08x log=0x%08x marker=0x%08x\n",
           prefix, state->cap, state->vs, state->cc, state->csts, state->init_regular,
           state->init_debug, state->hmb_size, state->hmb_align, state->hmb_addr_hi,
           state->hmb_addr_lo, state->hmb_control, state->core_mask, state->log_size,
           state->marker);
}

static int t8010_prepare_cold_s3e_straps(struct state *state,
                                         const struct t8010_gpio_function *boot_from_host,
                                         const struct t8010_gpio_function *debug_gpio)
{
    u64 boot_reg = state->gpio_base + 4 * boot_from_host->gpio;
    u64 debug_reg = state->gpio_base + 4 * debug_gpio->gpio;
    u32 boot_state = read32(boot_reg);
    u32 debug_state = read32(debug_reg);

    /*
     * SecureROM's USB source path concretely drives packed GPIO 0x1906
     * (GPIO206), while its internal-storage path does not.  The direct
     * Restore handoff additionally leaves boot_from_host high.  The known-good
     * normal-iBoot/Pongo handoff has boot_from_host low and GPIO206's output
     * driver disabled.  This helper is called only after PERST# has been
     * asserted by the cold-only link restart.  Prepare the boot source before
     * releasing the debug output so the endpoint samples the normal profile
     * when that same restart releases PERST#.
     *
     * Require the exact captured Restore state.  A different board, firmware
     * profile, or partially initialized endpoint must fail without a write.
     */
    if (boot_state != T8010_S3E_RESTORE_BOOT_FROM_HOST ||
        (debug_state != T8010_S3E_RESTORE_DEBUG_GPIO_D111 &&
         debug_state != T8010_S3E_RESTORE_DEBUG_GPIO_J172)) {
        printf("pcie: Refusing unexpected cold S3E GPIO state boot=0x%08x debug=0x%08x\n",
               boot_state, debug_state);
        return -1;
    }

    t8010_gpio_rom_mode(state->gpio_base, boot_from_host->gpio, T8010_ROM_GPIO_OUTPUT_MASK,
                        T8010_ROM_GPIO_OUTPUT_LOW);
    sysop("dmb sy");
    t8010_gpio_rom_mode(state->gpio_base, debug_gpio->gpio, T8010_GPIO_OUTPUT, 0);
    sysop("dmb sy");

    boot_state = read32(boot_reg);
    debug_state = read32(debug_reg);
    if (boot_state != T8010_S3E_NORMAL_BOOT_FROM_HOST ||
        (debug_state != T8010_S3E_NORMAL_DEBUG_GPIO_D111 &&
         debug_state != T8010_S3E_NORMAL_DEBUG_GPIO_J172)) {
        printf("pcie: Cold S3E GPIO release did not reach normal state "
               "boot=0x%08x debug=0x%08x\n",
               boot_state, debug_state);
        return -1;
    }

    printf("pcie: Cold S3E straps prepared while PERST# is asserted\n");
    return 0;
}

static int t8010_get_rom_phy_profile(u32 *profile)
{
    u32 revision = (read32(T8010_SOC_CHIP_ID_REG) >> 8) & 0xff;

    switch (revision) {
        case 2:
        case 3:
            *profile = 1;
            return 0;
        case 4:
        case 5:
            *profile = 0;
            return 0;
        default:
            printf("pcie: Refusing unknown T8010 silicon revision 0x%x\n", revision);
            return -1;
    }
}

static void t8010_program_rom_phy_lanes(u64 phy_ip, u32 lane_mask)
{
    for (u32 lane = 0; lane_mask; lane++, lane_mask >>= 1) {
        u64 offset = lane * 0x800;

        if (!(lane_mask & 1))
            continue;

        set32(phy_ip + 0x20308 + offset, BIT(15));
        set32(phy_ip + 0x20340 + offset, BIT(6));
        set32(phy_ip + 0x100fc + offset, BIT(0));
        mask32(phy_ip + 0x207a0 + offset, 0xff, 0x9f);
        mask32(phy_ip + 0x207a8 + offset, 0xff, 0x01);
        write32(phy_ip + 0x2009c + offset, 0xaf);
        write32(phy_ip + 0x200dc + offset, 0xaf);
    }
}

static int t8010_prepare_nvme_endpoint(u64 config_base)
{
    u64 endpoint = config_base + T8010_NVME_CONFIG_OFFSET;
    u32 endpoint_id;
    u32 pm_cap;

    /* Route ECAM bus 1 and BAR0 through the root port before touching S3E. */
    write32(config_base + 0x18, T8010_PCI_BUS_NUMBERS);
    write32(config_base + 0x20, T8010_PCI_MEMORY_BASE_LIMIT);
    set32(config_base + 0x04, T8010_PCI_COMMAND_MEMORY);
    udelay(10000);

    endpoint_id = read32(endpoint);
    if (endpoint_id != 0x2002106b) {
        printf("pcie: Refusing unexpected T8010 NVMe endpoint 0x%08x\n", endpoint_id);
        return -1;
    }

    pm_cap = t8010_find_cap(endpoint, T8010_PCI_CAP_PM);
    if (!pm_cap) {
        printf("pcie: T8010 NVMe endpoint has no PM capability\n");
        return -1;
    }

    mask32(endpoint + pm_cap + 4, GENMASK(1, 0), 0);
    write32(endpoint + 0x10, T8010_NVME_BAR0_BUS | BIT(2));
    write32(endpoint + 0x14, 0);
    set32(endpoint + 0x04, T8010_PCI_COMMAND_MEMORY | T8010_PCI_COMMAND_MASTER);
    return 0;
}

static int t8010_rom_link(struct state *state, const char *path, u64 config_base, u64 phy_status,
                          u64 phy_ip, u32 clkreq_gpio,
                          const struct t8010_gpio_function *boot_from_host,
                          const struct t8010_gpio_function *debug_gpio)
{
    bool cold_s3e_restart = boot_from_host && debug_gpio;
    u32 profile;
    u32 pcie_cap;
    u32 lane_mask;

    if (t8010_get_rom_phy_profile(&profile))
        return -1;

    if (!!boot_from_host != !!debug_gpio) {
        printf("pcie: Refusing incomplete T8010 cold-S3E strap request\n");
        return -1;
    }

    printf("pcie: Using SecureROM T8010 sequence for %s (profile %u)\n",
           cold_s3e_restart ? "cold S3E restart" : "first link", profile);

    t8010_gpio_config(state->gpio_base, state->perst_gpio, true, false);
    udelay(250);
    if (cold_s3e_restart && t8010_prepare_cold_s3e_straps(state, boot_from_host, debug_gpio))
        return -1;

    clear32(state->port_base[0] + 0x80, BIT(0));
    clear32(state->rc_base + 0x134, BIT(0));
    clear32(state->rc_base + 0x124, BIT(0));
    clear32(state->rc_base + 0x100, BIT(0));
    if (poll32(state->rc_base + 0x104, BIT(0), 0, 250000)) {
        printf("pcie: T8010 first-link port teardown timed out\n");
        return -1;
    }

    int power_ret = pmgr_adt_power_disable(path);
    state->powered = false;
    if (power_ret) {
        printf("pcie: Failed to power down T8010 PCIe before first link\n");
        if (!pmgr_adt_power_enable(path))
            state->powered = true;
        return -1;
    }

    if (pmgr_adt_power_enable(path)) {
        printf("pcie: Failed to restore T8010 PCIe power for first link\n");
        return -1;
    }
    state->powered = true;

    /* Shared SecureROM/iBoot cold preamble; the lane program below is ROM-specific. */
    clear32(state->rc_base + 0x110, BIT(0));
    clear32(state->rc_base + 0x24, BIT(0));
    t8010_gpio_rom_mode(state->gpio_base, T8010_ROM_GPIO, T8010_ROM_GPIO_PERIPHERAL_MASK,
                        T8010_ROM_GPIO_PERIPHERAL);
    set32(state->rc_base + 0x14, BIT(0));
    udelay(100);
    set32(state->rc_base + 0x24, BIT(0));
    write32(state->rc_base + 0x4, 0x10 | profile);
    if (poll32(state->rc_base + 0x28, BIT(0), BIT(0), T8010_ROM_READY_TIMEOUT_US)) {
        printf("pcie: T8010 SecureROM common-ready timeout\n");
        return -1;
    }
    set32(state->rc_base + 0x34, BIT(0));
    if (poll32(state->rc_base + 0x28, BIT(4), BIT(4), T8010_ROM_READY_TIMEOUT_US)) {
        printf("pcie: T8010 SecureROM common-init timeout\n");
        return -1;
    }
    t8010_gpio_rom_mode(state->gpio_base, state->perst_gpio, T8010_ROM_GPIO_OUTPUT_MASK,
                        T8010_ROM_GPIO_OUTPUT_LOW);
    t8010_gpio_rom_mode(state->gpio_base, clkreq_gpio, T8010_ROM_GPIO_INPUT_MASK,
                        T8010_ROM_GPIO_INPUT);
    if (poll32(state->gpio_base + 4 * clkreq_gpio, T8010_GPIO_DATA, 0, T8010_ROM_LINK_TIMEOUT_US)) {
        printf("pcie: T8010 SecureROM CLKREQ# timeout\n");
        return -1;
    }
    t8010_gpio_rom_mode(state->gpio_base, clkreq_gpio, T8010_ROM_GPIO_PERIPHERAL_MASK,
                        T8010_ROM_GPIO_PERIPHERAL);

    clear32(state->rc_base + 0x134, BIT(0));
    set32(state->rc_base + 0x124, BIT(0));
    if (poll32(state->rc_base + 0x28, BIT(4), BIT(4), T8010_ROM_READY_TIMEOUT_US)) {
        printf("pcie: T8010 SecureROM port-init timeout\n");
        return -1;
    }
    set32(state->rc_base + 0x100, BIT(0));
    set32(state->rc_base + 0x134, BIT(0));
    if (poll32(state->rc_base + 0x104, BIT(0), BIT(0), T8010_ROM_READY_TIMEOUT_US)) {
        printf("pcie: T8010 SecureROM port-ready timeout\n");
        return -1;
    }

    set32(state->port_base[0] + 0x130, BIT(1));
    set32(state->port_base[0] + 0x134, BIT(0));
    write32(state->port_base[0] + 0x90, 0x28);
    set32(state->port_base[0] + 0x140, BIT(31));
    udelay(100);
    t8010_gpio_rom_mode(state->gpio_base, state->perst_gpio, T8010_ROM_GPIO_OUTPUT_MASK,
                        T8010_ROM_GPIO_OUTPUT_HIGH);

    pcie_cap = t8010_find_cap(config_base, T8010_PCI_CAP_PCIE);
    if (!pcie_cap) {
        printf("pcie: T8010 first-link root port has no PCIe capability\n");
        return -1;
    }
    mask32(config_base + pcie_cap + 0x30, GENMASK(3, 0), 1);
    if ((read32(T8010_SOC_CHIP_ID_REG) & 0xfe00) == 0x400) {
        mask32(config_base + DWC_DBI_LINK_WIDTH_SPEED_CONTROL, DWC_DBI_LINK_WIDTH,
               FIELD_PREP(DWC_DBI_LINK_WIDTH, 1));
        mask32(config_base + DWC_DBI_PORT_LINK_CONTROL, DWC_DBI_PORT_LINK_MODE,
               FIELD_PREP(DWC_DBI_PORT_LINK_MODE, DWC_DBI_PORT_LINK_MODE_1_LANE));
    }
    mask32(config_base + 0x164, 0x00f8ff00, 0);
    set32(state->rc_base + 0x4020, 3);

    lane_mask = profile ? 3 : 1;
    if (poll32(phy_status + 0xc, lane_mask, lane_mask, T8010_ROM_READY_TIMEOUT_US)) {
        printf("pcie: T8010 SecureROM PHY-lane mask 0x%x timeout\n", lane_mask);
        return -1;
    }
    t8010_program_rom_phy_lanes(phy_ip, lane_mask);

    set32(state->port_base[0] + 0x80, BIT(0));
    if (poll32(state->port_base[0] + 0x208, BIT(0), BIT(0), T8010_ROM_LINK_TIMEOUT_US) ||
        t8010_poll_range(state->port_base[0] + 0x208, 0x3f00, 0x1100, 0x1400,
                         T8010_ROM_LINK_TIMEOUT_US)) {
        printf("pcie: T8010 SecureROM link training timed out (status 0x%08x)\n",
               read32(state->port_base[0] + 0x208));
        return -1;
    }

    /* Keep the interrupt routing expected by the downstream H9P Linux driver. */
    write32(state->port_base[0] + 0x104, 0xff002f0f);
    write32(state->port_base[0] + 0x124, 0x31);
    write32(state->port_base[0] + 0x128, 0);

    return 0;
}

static void t8010_port_cleanup(struct state *state)
{
    if (state->powered && state->port_base[0])
        clear32(state->port_base[0] + 0x80, BIT(0));
    if (state->gpio_base)
        t8010_gpio_config(state->gpio_base, state->perst_gpio, true, false);
}

static int pcie_init_t8010(struct state *state, const char *path, int adt_offset, int *adt_path)
{
    const u64 expected_addr[] = {
        0x610000000, 0x601000000, 0x601004000, 0x602000000, 0x602004000, 0x603000000,
        0x603004000, 0x604000000, 0x604004000, 0x600000000, 0x600008000, 0x60a000000,
    };
    const u64 expected_size[] = {
        0x1000000, 0x4000, 0x4000, 0x4000, 0x4000, 0x4000,
        0x4000,    0x4000, 0x4000, 0x8000, 0x4000, 0x40000,
    };
    struct t8010_gpio_function boot_from_host, debug_gpio, perst, clkreq;
    struct t8010_simple_function dart_force_active, nvmmu_force_active;
    struct t8010_port_function port_control;
    int dart_path[8], gpio_path[8], nvmmu_path[8];
    int dart_node, gpio_node, nvmmu_node, bridge, endpoint;
    u64 config_base, dart_base, nvmmu_base, phy_status, phy_ip, size;
    u64 dart_vm_offset, nvmmu_sart_region[2], s3e_scratch_region[2];
    u32 bridge_phandle, dart_diag, dart_manual, dart_options, dart_page_size, dart_phandle;
    u32 dart_fetch, dart_vm_size;
    u32 gpio_phandle, max_speed, nvmmu_phandle, nvmmu_sart_virtual_base;
    u32 nvmmu_sgl_entries, nvmmu_tags, nvmmu_virtual_base, pcie_phandle, port_count;

    if (ADT_GETPROP(adt, adt_offset, "#ports", &port_count) < 0 || port_count != 4) {
        printf("pcie: Unexpected T8010 port count\n");
        return -1;
    }

    for (size_t i = 0; i < ARRAY_SIZE(expected_addr); i++) {
        u64 addr;

        if (adt_get_reg(adt, adt_path, "reg", i, &addr, &size) || addr != expected_addr[i] ||
            size != expected_size[i]) {
            printf("pcie: Refusing unknown T8010 register layout at index %lu\n", i);
            return -1;
        }
    }

    bridge = adt_subnode_offset(adt, adt_offset, "pci-bridge0");
    endpoint = bridge < 0 ? -1 : adt_subnode_offset(adt, bridge, "s3e");
    gpio_node = adt_path_offset_trace(adt, "/arm-io/gpio", gpio_path);
    dart_node = adt_path_offset_trace(adt, "/arm-io/dart-apcie0", dart_path);
    nvmmu_node = adt_path_offset_trace(adt, "/arm-io/nvme-mmu0", nvmmu_path);
    if (bridge < 0 || endpoint < 0 || gpio_node < 0 || dart_node < 0 || nvmmu_node < 0 ||
        ADT_GETPROP(adt, adt_offset, "AAPL,phandle", &pcie_phandle) < 0 ||
        ADT_GETPROP(adt, bridge, "AAPL,phandle", &bridge_phandle) < 0 ||
        ADT_GETPROP(adt, gpio_node, "AAPL,phandle", &gpio_phandle) < 0 ||
        ADT_GETPROP(adt, dart_node, "AAPL,phandle", &dart_phandle) < 0 ||
        ADT_GETPROP(adt, nvmmu_node, "AAPL,phandle", &nvmmu_phandle) < 0 ||
        adt_get_reg(adt, gpio_path, "reg", 0, &state->gpio_base, &size) ||
        state->gpio_base != 0x20f100000 || size != 0x100000 ||
        adt_get_reg(adt, dart_path, "reg", 0, &dart_base, &size) || dart_base != T8010_DART_BASE ||
        size != 0x4000 || adt_get_reg(adt, nvmmu_path, "reg", 0, &nvmmu_base, &size) ||
        nvmmu_base != T8010_NVMMU_BASE || size != 0x4000 ||
        t8010_get_gpio_function(adt_offset, "function-debug_gpio", &debug_gpio) ||
        t8010_get_gpio_function(bridge, "function-perst", &perst) ||
        t8010_get_gpio_function(bridge, "function-clkreq", &clkreq) ||
        t8010_get_gpio_function(endpoint, "function-boot_from_host", &boot_from_host) ||
        t8010_get_simple_function(bridge, "function-dart_force_active",
                                  T8010_FORCE_ACTIVE_FOURCC_RAW, &dart_force_active) ||
        t8010_get_simple_function(bridge, "function-nvme_mmu_force_active",
                                  T8010_FORCE_ACTIVE_FOURCC_RAW, &nvmmu_force_active) ||
        t8010_get_port_function(endpoint, "function-pcie_port_control", &port_control) ||
        debug_gpio.phandle != gpio_phandle || perst.phandle != gpio_phandle ||
        clkreq.phandle != gpio_phandle || boot_from_host.phandle != gpio_phandle ||
        debug_gpio.gpio != 206 || perst.gpio != 12 || clkreq.gpio != 16 ||
        (boot_from_host.gpio != 165 && boot_from_host.gpio != 87) ||
        debug_gpio.flags != 257 || perst.flags != 0 ||
        clkreq.flags != 2 || boot_from_host.flags != 257 ||
        dart_force_active.phandle != dart_phandle || nvmmu_force_active.phandle != nvmmu_phandle ||
        port_control.phandle != pcie_phandle || port_control.bridge_phandle != bridge_phandle ||
        ADT_GETPROP(adt, bridge, "maximum-link-speed", &max_speed) < 0 || max_speed != 3 ||
        !adt_getprop(adt, bridge, "nvme-mode", NULL)) {
        printf("pcie: Refusing unexpected T8010 PCIe GPIO or bridge description\n");
        return -1;
    }

    if (!adt_is_compatible(adt, dart_node, "dart,t8010") ||
        !adt_is_compatible(adt, nvmmu_node, "nvme-mmu,t8010") ||
        ADT_GETPROP(adt, dart_node, "manual-availability", &dart_manual) < 0 ||
        ADT_GETPROP(adt, dart_node, "dart-options", &dart_options) < 0 ||
        ADT_GETPROP(adt, dart_node, "page-size", &dart_page_size) < 0 ||
        ADT_GETPROP(adt, dart_node, "fetch-config", &dart_fetch) < 0 ||
        ADT_GETPROP(adt, dart_node, "diag-config", &dart_diag) < 0 ||
        ADT_GETPROP(adt, dart_node, "vm-size", &dart_vm_size) < 0 ||
        ADT_GETPROP(adt, dart_node, "vm-offset", &dart_vm_offset) < 0 || dart_manual != 1 ||
        dart_options != T8010_DART_EXPECTED_OPTIONS ||
        dart_page_size != T8010_DART_EXPECTED_PAGE_SIZE || dart_fetch != T8010_DART_FETCH_VALUE ||
        dart_diag != T8010_DART_DIAG_VALUE || dart_vm_size != T8010_DART_EXPECTED_VM_SIZE ||
        dart_vm_offset != T8010_DART_EXPECTED_VM_OFFSET ||
        adt_getprop_copy(adt, nvmmu_node, "sart-region", nvmmu_sart_region,
                         sizeof(nvmmu_sart_region)) < 0 ||
        adt_getprop_copy(adt, endpoint, "nvme-scratch-virt-region", s3e_scratch_region,
                         sizeof(s3e_scratch_region)) < 0 ||
        ADT_GETPROP(adt, nvmmu_node, "sart-virtual-base", &nvmmu_sart_virtual_base) < 0 ||
        ADT_GETPROP(adt, nvmmu_node, "virtual-base", &nvmmu_virtual_base) < 0 ||
        ADT_GETPROP(adt, nvmmu_node, "tags", &nvmmu_tags) < 0 ||
        ADT_GETPROP(adt, nvmmu_node, "sgl-entries", &nvmmu_sgl_entries) < 0 ||
        nvmmu_sart_region[0] != T8010_NVMMU_SART_BASE ||
        nvmmu_sart_region[1] != T8010_NVMMU_SART_SIZE ||
        s3e_scratch_region[0] != T8010_NVMMU_SART_VIRTUAL_BASE ||
        s3e_scratch_region[1] != T8010_NVMMU_SART_SIZE ||
        nvmmu_sart_virtual_base != T8010_NVMMU_SART_VIRTUAL_BASE ||
        nvmmu_virtual_base != T8010_NVMMU_VIRTUAL_BASE || nvmmu_tags != T8010_NVMMU_TAGS ||
        nvmmu_sgl_entries != T8010_NVMMU_SGL_ENTRIES) {
        printf("pcie: Refusing unexpected T8010 DART, NVMMU, or S3E scratch description\n");
        return -1;
    }

    config_base = expected_addr[0];
    state->port_base[0] = expected_addr[1];
    state->port_ltssm_base[0] = expected_addr[2];
    state->rc_base = expected_addr[9];
    phy_status = expected_addr[10];
    phy_ip = expected_addr[11];
    state->perst_gpio = perst.gpio;
    state->port_count = 1;

    if (pmgr_adt_power_enable(path)) {
        printf("pcie: Failed to enable T8010 PCIe power\n");
        return -1;
    }
    state->powered = true;

    printf("pcie: Initializing T8010 NVMe port with T8010 register layout\n");
    if (t8010_rom_link(state, path, config_base, phy_status, phy_ip, clkreq.gpio, NULL, NULL))
        goto fail;

    printf("pcie: T8010 NVMe first link reached operational state 0x%08x\n",
           read32(state->port_base[0] + 0x208));

    if (t8010_prepare_nvme_endpoint(config_base))
        goto fail;

    struct t8010_s3e_state s3e_state;
    enum t8010_s3e_boot_state s3e_boot_state =
        t8010_get_stable_s3e_state(T8010_NVME_BAR0_CPU, &s3e_state);

    t8010_print_s3e_state("initial S3E state", &s3e_state);
    if (s3e_boot_state == T8010_S3E_COLD) {
        printf("pcie: Exact uninitialized S3E signature detected\n");

        /*
         * Cold S3E samples both strap GPIOs while PERST# is asserted. Apply
         * the guarded normal-iBoot states before releasing PERST# in the same
         * reconstructed SecureROM link sequence.
         */
        if (t8010_rom_link(state, path, config_base, phy_status, phy_ip, clkreq.gpio,
                           &boot_from_host, &debug_gpio))
            goto fail;

        printf("pcie: T8010 cold-S3E restart link reached operational state 0x%08x\n",
               read32(state->port_base[0] + 0x208));
        if (t8010_prepare_nvme_endpoint(config_base))
            goto fail;

        for (u32 attempt = 0; attempt < T8010_S3E_READY_ATTEMPTS; attempt++) {
            s3e_boot_state = t8010_get_stable_s3e_state(T8010_NVME_BAR0_CPU, &s3e_state);
            if (s3e_boot_state == T8010_S3E_WARM)
                break;
            udelay(10000);
        }
        t8010_print_s3e_state("post-restart S3E state", &s3e_state);
        if (s3e_boot_state != T8010_S3E_WARM) {
            printf("pcie: Cold-S3E reset-time straps did not produce the exact warm signature\n");
            goto fail;
        }
    } else if (s3e_boot_state == T8010_S3E_WARM) {
        printf("pcie: S3E already initialized; cold bootstrap skipped\n");
    } else {
        printf("pcie: Refusing unknown or changing S3E state\n");
        goto fail;
    }

    state->initialized = true;
    printf("pcie: T8010 NVMe link trained (status 0x%08x)\n", read32(state->port_base[0] + 0x208));
    return 0;

fail:
    t8010_port_cleanup(state);
    return -1;
}

static int pcie_init_controller(int controller, const char *path)
{
    struct state *state = &controllers[controller];
    int adt_path[8];
    int adt_offset;
    u32 lane_mode = DWC_DBI_PORT_LINK_MODE_1_LANE;
    u32 link_width = 1;
    const struct fuse_bits *fuse_bits;

    adt_offset = adt_path_offset_trace(adt, path, adt_path);
    if (adt_offset < 0) {
        printf("pcie: Error getting node %s\n", path);
        return PCIE_CONTROLLER_NOT_FOUND;
    }

    state->initialized = false;
    state->powered = false;
    state->num_phys = 1;

    if (adt_is_compatible(adt, adt_offset, "apcie,t8010")) {
        int ret;

        if (!t8010_is_supported()) {
            printf("pcie: T8010 controller is not a supported device\n");
            return PCIE_CONTROLLER_FAILED;
        }

        state->pcie_regs = &regs_t8010;
        ret = pcie_init_t8010(state, path, adt_offset, adt_path);
        return ret ? PCIE_CONTROLLER_REQUIRED_FAILED : PCIE_CONTROLLER_OK;
    }

    if (adt_is_compatible(adt, adt_offset, "apcie,t8103")) {
        fuse_bits = pcie_fuse_bits_t8103;
        state->pcie_regs = &regs_t8xxx_t600x;
        printf("pcie: Initializing t8103 PCIe controller\n");
    } else if (adt_is_compatible(adt, adt_offset, "apcie,t6000")) {
        fuse_bits = pcie_fuse_bits_t6000;
        state->pcie_regs = &regs_t8xxx_t600x;
        printf("pcie: Initializing t6000 PCIe controller\n");
    } else if (adt_is_compatible(adt, adt_offset, "apcie,t8112")) {
        fuse_bits = pcie_fuse_bits_t8112;
        state->pcie_regs = &regs_t8xxx_t600x;
        printf("pcie: Initializing t8112 PCIe controller\n");
    } else if (adt_is_compatible(adt, adt_offset, "apcie,t8122")) {
        fuse_bits = NULL;
        state->pcie_regs = &regs_t8122;
        printf("pcie: Initializing t8122 PCIe controller\n");
    } else if (adt_is_compatible(adt, adt_offset, "apcie,t6030")) {
        fuse_bits = NULL;
        state->pcie_regs = &regs_t8122;
        printf("pcie: Initializing t6030 PCIe controller\n");
    } else if (adt_is_compatible(adt, adt_offset, "apcie,t6020")) {
        fuse_bits = NULL;
        state->pcie_regs = &regs_t602x;
        printf("pcie: Initializing t6020 PCIe controller\n");
    } else if (adt_is_compatible(adt, adt_offset, "apcie,t6031")) {
        fuse_bits = NULL;
        state->pcie_regs = &regs_t6031;
        printf("pcie: Initializing t6031 PCIe controller\n");
    } else if (adt_is_compatible(adt, adt_offset, "apcie,t8132")) {
        fuse_bits = NULL;
        state->pcie_regs = &regs_t8132;
        printf("pcie: Initializing t8132 PCIe controller\n");
    } else if (adt_is_compatible(adt, adt_offset, "apcie,t6040")) {
        fuse_bits = NULL;
        state->pcie_regs = &regs_t8132;
        printf("pcie: Initializing t6040 PCIe controller\n");
    } else if (adt_is_compatible(adt, adt_offset, "apcie-ge,t6020")) {
        u32 lane_cfg;
        fuse_bits = NULL;
        state->pcie_regs = &regs_t602x;

        printf("pcie: Initializing t6020 PCIe GE controller\n");
        if (ADT_GETPROP(adt, adt_offset, "lane-cfg", &lane_cfg) < 0) {
            printf("pcie: Error getting lane_cfg for %s\n", path);
            return -1;
        }
        switch (lane_cfg) {
            case 0:
                state->num_phys = 4;
                lane_mode = DWC_DBI_PORT_LINK_MODE_16_LANES;
                link_width = 16;
                break;
            case 1:
                state->num_phys = 2;
                lane_mode = DWC_DBI_PORT_LINK_MODE_8_LANES;
                link_width = 8;
                break;
            default:
                printf("pcie: Unknown lane config %d for %s\n", lane_cfg, path);
                return -1;
        }
    } else {
        printf("pcie: Unsupported compatible\n");
        return -1;
    }

    if (ADT_GETPROP(adt, adt_offset, "#ports", &state->port_count) < 0) {
        printf("pcie: Error getting port count for %s\n", path);
        return -1;
    }

    u64 config_base;
    if (adt_get_reg(adt, adt_path, "reg", state->pcie_regs->config_idx, &config_base, NULL)) {
        printf("pcie: Error getting reg with index %d for %s\n", state->pcie_regs->config_idx,
               path);
        return -1;
    }

    if (adt_get_reg(adt, adt_path, "reg", state->pcie_regs->rc_idx, &state->rc_base, NULL)) {
        printf("pcie: Error getting reg with index %d for %s\n", state->pcie_regs->rc_idx, path);
        return -1;
    }

    if (adt_get_reg(adt, adt_path, "reg", state->pcie_regs->axi_idx, &state->axi_base, NULL)) {
        printf("pcie: Error getting reg with index %d for %s\n", state->pcie_regs->axi_idx, path);
        return -1;
    }

    if (state->pcie_regs->phy_common_idx != -1) {
        if (adt_get_reg(adt, adt_path, "reg", state->pcie_regs->phy_common_idx,
                        &state->phy_common_base, NULL)) {
            printf("pcie: Error getting reg with index %d for %s\n",
                   state->pcie_regs->phy_common_idx, path);
            return -1;
        }
    } else {
        state->phy_common_base = 0;
    }

    if (adt_get_reg(adt, adt_path, "reg", state->pcie_regs->phy_idx, &state->phy_base[0], NULL)) {
        printf("pcie: Error getting reg with index %d for %s\n", state->pcie_regs->phy_idx, path);
        return -1;
    }

    if (adt_get_reg(adt, adt_path, "reg", state->pcie_regs->phy_ip_idx, &state->phy_ip_base[0],
                    NULL)) {
        printf("pcie: Error getting reg with index %d for %s\n", state->pcie_regs->phy_ip_idx,
               path);
        return -1;
    }

    if (state->pcie_regs->compat == APCIE_T8122) {
        // The T8122 init seems very similar to the T602X, with different offsets,
        // and with reg[2], [3] and [4] coalesced to reg[2] in the ADT.
        state->phy_base[0] = state->phy_base[0] + 0x8000;
        state->phy_common_base += 0x4000;
    }

    for (int phy = 1; phy < state->num_phys; phy++) {
        state->phy_base[phy] = state->phy_base[0] + PHY_STRIDE * phy;
        state->phy_ip_base[phy] = state->phy_ip_base[0] + PHYIP_STRIDE * phy;
    }

    if (adt_get_reg(adt, adt_path, "reg", state->pcie_regs->fuse_idx, &state->fuse_base, NULL)) {
        printf("pcie: Error getting reg with index %d for %s\n", state->pcie_regs->fuse_idx, path);
        return -1;
    }

    u32 reg_len;
    if (!adt_getprop(adt, adt_offset, "reg", &reg_len)) {
        printf("pcie: Error getting reg length for %s\n", path);
        return -1;
    }

    int port_regs = (reg_len / 16) - state->pcie_regs->shared_reg_count;

    if (port_regs % state->port_count) {
        printf("pcie: %d port registers do not evenly divide into %d ports\n", port_regs,
               state->port_count);
        return -1;
    }

    int port_reg_cnt = port_regs / state->port_count;
    printf("pcie: ADT uses %d reg entries per port\n", port_reg_cnt);

    if (pmgr_adt_power_enable(path)) {
        printf("pcie: Error enabling power for %s\n", path);
        return -1;
    }

    if (!adt_getprop(adt, adt_offset, "apcie-axi2af-tunables", NULL)) {
        printf("pcie: No axi2af tunables\n");
    } else if (tunables_apply_local(path, "apcie-axi2af-tunables", state->pcie_regs->axi_idx)) {
        printf("pcie: Error applying %s for %s\n", "apcie-axi2af-tunables", path);
        return -1;
    }

    /* ??? */
    if (controller == APCIE)
        write32(state->rc_base + 0x4, 0);

    if (!adt_getprop(adt, adt_offset, "apcie-common-tunables", NULL)) {
        printf("pcie: No common tunables\n");
    } else if (tunables_apply_local(path, "apcie-common-tunables", state->pcie_regs->rc_idx)) {
        printf("pcie: Error applying %s for %s\n", "apcie-common-tunables", path);
        return -1;
    }

    /*
     * Initialize PHY.
     */

    if (!adt_getprop(adt, adt_offset, "apcie-phy-tunables", NULL)) {
        printf("pcie: No PHY tunables\n");
    } else if (tunables_apply_local(path, "apcie-phy-tunables", state->pcie_regs->phy_idx)) {
        printf("pcie: Error applying %s for %s\n", "apcie-phy-tunables", path);
        return -1;
    }

    if (state->pcie_regs->type == APCIE_T602X || state->pcie_regs->type == APCIE_T6031) {
        if (poll32(state->phy_common_base + APCIE_PHYCMN_CLK, APCIE_PHYCMN_CLK_100MHZ,
                   APCIE_PHYCMN_CLK_100MHZ, 250000)) {
            printf("pcie: Reference clock not available\n");
            return -1;
        }
    }

    for (int phy = 0; phy < state->num_phys; phy++) {
        set32(state->phy_base[phy] + APCIE_PHY_CTRL, APCIE_PHY_CTRL_CLK0REQ);
        if (poll32(state->phy_base[phy] + APCIE_PHY_CTRL, APCIE_PHY_CTRL_CLK0ACK,
                   APCIE_PHY_CTRL_CLK0ACK, 50000)) {
            printf("pcie: Timeout enabling PHY CLK0\n");
            return -1;
        }

        set32(state->phy_base[phy] + APCIE_PHY_CTRL, APCIE_PHY_CTRL_CLK1REQ);
        if (poll32(state->phy_base[phy] + APCIE_PHY_CTRL, APCIE_PHY_CTRL_CLK1ACK,
                   APCIE_PHY_CTRL_CLK1ACK, 50000)) {
            printf("pcie: Timeout enabling PHY CLK1\n");
            return -1;
        }

        clear32(state->phy_base[phy] + APCIE_PHY_CTRL, state->pcie_regs->phy_ctrl_reset);
        udelay(1);

        /* ??? */
        if (state->pcie_regs->type == APCIE_T81XX) {
            set32(state->rc_base + APCIE_PHYIF_CTRL, APCIE_PHYIF_CTRL_RUN);
            udelay(1);
        } else if (state->pcie_regs->type == APCIE_T602X ||
                   state->pcie_regs->compat == APCIE_T8122) {
            set32(state->phy_base[phy] + 4, 0x01);
        }

        /* Apply "fuses". */
        for (int i = 0; fuse_bits && fuse_bits[i].width; i++) {
            u32 fuse;
            fuse = (read32(state->fuse_base + fuse_bits[i].src_reg) >> fuse_bits[i].src_bit);
            fuse &= (1 << fuse_bits[i].width) - 1;
            mask32(state->phy_ip_base[phy] + fuse_bits[i].tgt_reg,
                   ((1 << fuse_bits[i].width) - 1) << fuse_bits[i].tgt_bit,
                   fuse << fuse_bits[i].tgt_bit);
        }

        char pll_prop[64];
        char auspma_prop[64];

        if (state->num_phys == 1) {
            strcpy(pll_prop, "apcie-phy-ip-pll-tunables");
            strcpy(auspma_prop, "apcie-phy-ip-auspma-tunables");
        } else {
            snprintf(pll_prop, sizeof(pll_prop), "apcie-phy-%d-ip-pll-tunables", phy);
            snprintf(auspma_prop, sizeof(auspma_prop), "apcie-phy-%d-ip-auspma-tunables", phy);
        }

        if (tunables_apply_local_addr(path, pll_prop, state->phy_ip_base[phy])) {
            printf("pcie: Error applying %s for %s\n", pll_prop, path);
            return -1;
        }
        if (tunables_apply_local_addr(path, auspma_prop, state->phy_ip_base[phy])) {
            printf("pcie: Error applying %s for %s\n", auspma_prop, path);
            return -1;
        }

        if (state->pcie_regs->type == APCIE_T602X || state->pcie_regs->compat == APCIE_T8122) {
            set32(state->phy_base[phy] + 4, 0x10);
        }
    }

    if (state->pcie_regs->type == APCIE_T602X || state->pcie_regs->compat == APCIE_T8122) {
        mask32(state->phy_common_base + APCIE_PHYCMN_CLK, APCIE_PHYCMN_CLK_MODE,
               FIELD_PREP(APCIE_PHYCMN_CLK_MODE, 1));

        // Why always PHY 1 in this case?
        u32 off = state->num_phys > 1 ? PHY_STRIDE : 0;
        if (poll32(state->phy_base[0] + off + 0x8, 1, 1, 250000)) {
            printf("pcie: PHY clock enable timed out\n");
            return -1;
        }
        for (int phy = 0; phy < state->num_phys; phy++) {
            if (state->pcie_regs->type == APCIE_T602X) {
                set32(state->phy_base[phy] + APCIE_PHY_CTRL, 0x300);
            } else if (state->pcie_regs->compat == APCIE_T8122) {
                set32(state->phy_base[phy] + APCIE_PHY_CTRL, 0x200);
            }
        }
        write32(state->rc_base + 0x54, 0x140);
        write32(state->rc_base + 0x50, 0x1);
        if (poll32(state->rc_base + 0x58, 1, 1, 250000)) {
            printf("pcie: Failed to initialize RC thing\n");
            return -1;
        }
        if (state->pcie_regs->type == APCIE_T602X) {
            if (controller == APCIE)
                clear32(state->rc_base + 0x3c, 0x1);
            pmgr_adt_power_disable_index(path, 1);
        }
    }

    for (u32 port = 0; port < state->port_count; port++) {
        char bridge[64];
        int bridge_offset;

        /*
         * Initialize RC port.
         */

        switch (controller) {
            case APCIE:
                snprintf(bridge, sizeof(bridge), "%s/pci-bridge%d", path, port);
                break;
            case APCIE_GE0:
                strcpy(bridge, "/arm-io/apcie-ge0/pci-ge0-bridge");
                break;
            case APCIE_GE1:
                strcpy(bridge, "/arm-io/apcie-ge1/pci-ge1-bridge");
                break;
        }

        if ((bridge_offset = adt_path_offset(adt, bridge)) < 0)
            continue;

        printf("pcie: Initializing port %d\n", port);

        if (adt_get_reg(adt, adt_path, "reg",
                        port * port_reg_cnt + state->pcie_regs->shared_reg_count,
                        &state->port_base[port], NULL)) {
            printf("pcie: Error getting reg with index %d for %s\n",
                   port * port_reg_cnt + state->pcie_regs->shared_reg_count, path);
            return -1;
        }

        if (adt_get_reg(adt, adt_path, "reg",
                        port * port_reg_cnt + state->pcie_regs->shared_reg_count + 1,
                        &state->port_ltssm_base[port], NULL)) {
            printf("pcie: Error getting reg with index %d for %s\n",
                   port * port_reg_cnt + state->pcie_regs->shared_reg_count + 1, path);
            return -1;
        }

        if (adt_get_reg(adt, adt_path, "reg",
                        port * port_reg_cnt + state->pcie_regs->shared_reg_count + 2,
                        &state->port_phy_base[port], NULL)) {
            printf("pcie: Error getting reg with index %d for %s\n",
                   port * port_reg_cnt + state->pcie_regs->shared_reg_count + 2, path);
            return -1;
        }

        if (port_reg_cnt >= 5) {
            if (adt_get_reg(adt, adt_path, "reg",
                            port * port_reg_cnt + state->pcie_regs->shared_reg_count + 4,
                            &state->port_intr2axi_base[port], NULL)) {
                printf("pcie: Error getting reg with index %d for %s\n",
                       port * port_reg_cnt + state->pcie_regs->shared_reg_count + 4, path);
                return -1;
            }
        } else {
            state->port_intr2axi_base[port] = 0;
        }

        if (state->pcie_regs->type == APCIE_T602X) {
            set32(state->rc_base + 0x3c, 0x1);

            // ??????
            if (controller == APCIE)
                write32(state->port_base[port] + 0x10, 0x2);
        }

        if (state->pcie_regs->type == APCIE_T6031) {
            clear32(state->axi_base + 0x600, BIT(16));
        }

        if (state->pcie_regs->type == APCIE_T602X || state->pcie_regs->compat == APCIE_T8122) {
            write32(state->port_base[port] + 0x88, 0x110);
            write32(state->port_base[port] + 0x100, 0xffffffff);
            write32(state->port_base[port] + 0x148, 0xffffffff);
            write32(state->port_base[port] + 0x210, 0xffffffff);
            write32(state->port_base[port] + 0x80, 0x0);
            write32(state->port_base[port] + 0x84, 0x0);
            if (state->pcie_regs->type == APCIE_T602X) {
                write32(state->port_base[port] + 0x104, 0x7fffffff);
            } else if (state->pcie_regs->compat == APCIE_T8122) {
                write32(state->port_base[port] + 0x104, 0xfffffff0);
            }
            write32(state->port_base[port] + 0x124, 0x100);
            write32(state->port_base[port] + 0x16c, 0x0);
            write32(state->port_base[port] + 0x13c, 0x10);
            write32(state->port_base[port] + 0x800, 0x100100);
            write32(state->port_base[port] + 0x808, 0x1000ff);
            write32(state->port_base[port] + 0x82c, 0x0);
            if (state->pcie_regs->compat == APCIE_T8122) {
                for (int i = 0; i < 16; i++) {
                    write32(state->port_base[port] + 0x3000 + 4 * i, 0);
                }
            }
            // It seems fine to write the full range (512) here.
            for (int i = 0; i < 512; i++) {
                write32(state->port_base[port] + APCIE_T602X_PORT_MSIMAP + 4 * i, 0);
            }
            if (state->pcie_regs->type == APCIE_T602X) {
                write32(state->port_base[port] + 0x397c, 0x0);
            }
            if (controller == APCIE)
                write32(state->port_base[port] + 0x130, 0x3000000);
            else
                write32(state->port_base[port] + 0x130, 0x3000008);
            write32(state->port_base[port] + 0x140, 0x10);
            write32(state->port_base[port] + 0x144, 0x253770);
            write32(state->port_base[port] + 0x21c, 0x0);
            write32(state->port_base[port] + 0x834, 0x0);
            if (controller != APCIE || state->pcie_regs->compat == APCIE_T8122)
                write32(state->port_base[port] + 0x83c, 0x0);
        }

        if (tunables_apply_local_addr(bridge, "apcie-config-tunables", state->port_base[port])) {
            printf("pcie: Error applying %s for %s\n", "apcie-config-tunables", bridge);
            return -1;
        }

        set32(state->port_base[port] + APCIE_PORT_APPCLK, APCIE_PORT_APPCLK_EN);

        if (state->pcie_regs->type == APCIE_T602X || state->pcie_regs->compat == APCIE_T8122) {
            clear32(state->port_phy_base[port] + APCIE_PHY_CTRL,
                    APCIE_PHY_CTRL_CLK0REQ | APCIE_PHY_CTRL_CLK1REQ);

            set32(state->port_phy_base[port] + APCIE_PHY_CTRL, APCIE_PHY_CTRL_CLK0REQ);
            if (poll32(state->port_phy_base[port] + APCIE_PHY_CTRL, APCIE_PHY_CTRL_CLK0ACK,
                       APCIE_PHY_CTRL_CLK0ACK, 50000)) {
                printf("pcie: Timeout enabling PHY CLK0\n");
                return -1;
            }

            set32(state->port_phy_base[port] + APCIE_PHY_CTRL, APCIE_PHY_CTRL_CLK1REQ);
            if (poll32(state->port_phy_base[port] + APCIE_PHY_CTRL, APCIE_PHY_CTRL_CLK1ACK,
                       APCIE_PHY_CTRL_CLK1ACK, 50000)) {
                printf("pcie: Timeout enabling PHY CLK1\n");
                return -1;
            }

            if (state->pcie_regs->type == APCIE_T602X) {
                clear32(state->port_phy_base[port] + APCIE_PHY_CTRL, 0x4000);
            } else if (state->pcie_regs->compat == APCIE_T8122) {
                clear32(state->port_phy_base[port] + APCIE_PHY_CTRL, 0x10);
            }
            set32(state->port_phy_base[port] + APCIE_PHY_CTRL, 0x200);
            set32(state->port_phy_base[port] + APCIE_PHY_CTRL, 0x400);

            set32(state->port_base[port] + APCIE_T602X_PORT_RESET, APCIE_PORT_RESET_DIS);
        } else {
            /* PERSTN */
            set32(state->port_base[port] + APCIE_PORT_RESET, APCIE_PORT_RESET_DIS);
        }

        if (poll32(state->port_base[port] + APCIE_PORT_STATUS, APCIE_PORT_STATUS_RUN,
                   APCIE_PORT_STATUS_RUN, 250000)) {
            printf("pcie: Port failed to come up on %s\n", bridge);
            return -1;
        }

        if (state->pcie_regs->type == APCIE_T602X && controller != APCIE) {
            write32(state->port_ltssm_base[port] + 0x10, 0x2);
            write32(state->port_ltssm_base[port] + 0x1c, 0x4);
            set32(state->port_ltssm_base[port] + 0x20, 0x2);
            write32(state->port_ltssm_base[port] + 0x14, 0x1);

            clear32(state->port_base[port] + APCIE_PORT_APPCLK, 0x100);
        }

        if (poll32(state->port_base[port] + APCIE_PORT_LINKSTS, APCIE_PORT_LINKSTS_BUSY, 0,
                   250000)) {
            printf("pcie: Port failed to become idle on %s\n", bridge);
            return -1;
        }

        /* Do it again? */
        if (state->pcie_regs->type == APCIE_T602X && controller == APCIE) {
            clear32(state->port_base[port] + APCIE_T602X_PORT_RESET, APCIE_PORT_RESET_DIS);
            set32(state->port_base[port] + APCIE_T602X_PORT_RESET, APCIE_PORT_RESET_DIS);

            if (poll32(state->port_base[port] + APCIE_PORT_LINKSTS, APCIE_PORT_LINKSTS_BUSY, 0,
                       250000)) {
                printf("pcie: Port failed to become idle (2) on %s\n", bridge);
                return -1;
            }

            udelay(1000);

            write32(state->port_ltssm_base[port] + 0x10, 0x2);
            write32(state->port_ltssm_base[port] + 0x1c, 0x4);
            set32(state->port_ltssm_base[port] + 0x20, 0x2);
            write32(state->port_ltssm_base[port] + 0x14, 0x1);
        }

        /* Make Designware PCIe Core registers writable. */
        set32(config_base + DWC_DBI_RO_WR, DWC_DBI_RO_WR_EN);

        if (tunables_apply_local_addr(bridge, "pcie-rc-tunables", config_base)) {
            printf("pcie: Error applying %s for %s\n", "pcie-rc-tunables", bridge);
            return -1;
        }
        if (tunables_apply_local_addr(bridge, "pcie-rc-gen3-shadow-tunables", config_base)) {
            printf("pcie: Error applying %s for %s\n", "pcie-rc-gen3-shadow-tunables", bridge);
            return -1;
        }
        if (tunables_apply_local_addr(bridge, "pcie-rc-gen4-shadow-tunables", config_base)) {
            printf("pcie: Error applying %s for %s\n", "pcie-rc-gen4-shadow-tunables", bridge);
            return -1;
        }

        u32 max_speed;
        if (ADT_GETPROP(adt, bridge_offset, "maximum-link-speed", &max_speed) >= 0) {
            /* Some devices override "maximum-link-speed" in the device child nodes.
             * The property used for the link speed seems to be ad-hoc made up.
             * The 10 GB ethernet adapter uses "target-link-speed" and the SD card
             * reader uses "expected-link-speed". Assume that PCIe link speed override
             * resides in the first (only?) child node.
             */
            if (max_speed == 1) {
                int np = adt_first_child_offset(adt, bridge_offset);
                if (np >= 0) {
                    int target_speed;
                    if (ADT_GETPROP(adt, np, "target-link-speed", &target_speed) >= 0 &&
                        target_speed > 0) {
                        max_speed = target_speed;
                    } else if (ADT_GETPROP(adt, np, "expected-link-speed", &target_speed) >= 0 &&
                               target_speed > 0) {
                        max_speed = target_speed;
                    }
                }
            }

            printf("pcie: Port %d max speed = %d\n", port, max_speed);

            if (max_speed == 0) {
                printf("pcie: Invalid max-speed\n");
                return -1;
            }

            mask32(config_base + PCIE_CAP_BASE + PCIE_LNKCAP, PCIE_LNKCAP_SLS,
                   FIELD_PREP(PCIE_LNKCAP_SLS, max_speed));

            mask32(config_base + PCIE_CAP_BASE + PCIE_LNKCAP2, PCIE_LNKCAP2_SLS,
                   FIELD_PREP(PCIE_LNKCAP2_SLS, (1 << max_speed) - 1));

            mask16(config_base + PCIE_CAP_BASE + PCIE_LNKCTL2, PCIE_LNKCTL2_TLS,
                   FIELD_PREP(PCIE_LNKCTL2_TLS, max_speed));

            set32(config_base + DWC_DBI_LINK_WIDTH_SPEED_CONTROL, DWC_DBI_SPEED_CHANGE);
        }

        /* Max link width */
        mask32(config_base + DWC_DBI_PORT_LINK_CONTROL, DWC_DBI_PORT_LINK_MODE,
               FIELD_PREP(DWC_DBI_PORT_LINK_MODE, lane_mode));
        mask32(config_base + DWC_DBI_LINK_WIDTH_SPEED_CONTROL, DWC_DBI_LINK_WIDTH,
               FIELD_PREP(DWC_DBI_LINK_WIDTH, link_width));
        mask32(config_base + PCIE_CAP_BASE + PCIE_LNKCAP, PCIE_LNKCAP_MLW,
               FIELD_PREP(PCIE_LNKCAP_MLW, link_width));

        /* Make Designware PCIe Core registers readonly. */
        clear32(config_base + DWC_DBI_RO_WR, DWC_DBI_RO_WR_EN);

        if (state->pcie_regs->type == APCIE_T602X || state->pcie_regs->type == APCIE_T6031) {
            write32(state->port_base[port] + 0x4020, 0x3);
            if (state->port_intr2axi_base[port])
                write32(state->port_intr2axi_base[port] + 0x80, 0x1);

            clear32(state->rc_base + 0x3c, 0x1);
            for (int i = 0; i < 32; i++)
                write32(state->port_base[port] + APCIE_T602X_PORT_MSIMAP + 4 * i, 0x80000000 | i);
        }

        read32(state->port_base[port] + APCIE_PORT_LINKSTS);

        /* Move to the next PCIe device on this bus. */
        config_base += (1 << 15);
    }

    printf("pcie: Initialized controller %d\n", controller);
    state->initialized = true;

    return 0;
}

int pcie_init(void)
{
    bool success = false;
    int ret;

    if (pcie_initialized)
        return 0;

    ret = pcie_init_controller(APCIE, "/arm-io/apcie");
    if (ret == PCIE_CONTROLLER_NOT_FOUND)
        ret = pcie_init_controller(APCIE, "/arm-io/apcie0");
    if (ret == PCIE_CONTROLLER_REQUIRED_FAILED)
        return -1;
    success |= ret == PCIE_CONTROLLER_OK;

    ret = pcie_init_controller(APCIE_GE0, "/arm-io/apcie-ge0");
    if (ret == PCIE_CONTROLLER_REQUIRED_FAILED)
        return -1;
    success |= ret == PCIE_CONTROLLER_OK;

    ret = pcie_init_controller(APCIE_GE1, "/arm-io/apcie-ge1");
    if (ret == PCIE_CONTROLLER_REQUIRED_FAILED)
        return -1;
    success |= ret == PCIE_CONTROLLER_OK;

    if (success)
        pcie_initialized = true;

    /* PCIe is optional on platforms without a matching controller. */
    return 0;
}

int pcie_shutdown(void)
{
    if (!pcie_initialized)
        return 0;

    for (u32 controller = 0; controller < NUM_CONTROLLERS; controller++) {
        struct state *state = &controllers[controller];

        if (!state->initialized)
            continue;

        if (state->pcie_regs->type == APCIE_T8010) {
            t8010_port_cleanup(state);
            state->initialized = false;
            continue;
        }

        for (u32 port = 0; port < state->port_count; port++) {
            if (state->pcie_regs->type == APCIE_T602X)
                clear32(state->port_base[port] + APCIE_T602X_PORT_RESET, APCIE_PORT_RESET_DIS);
            else
                clear32(state->port_base[port] + APCIE_PORT_RESET, APCIE_PORT_RESET_DIS);
            clear32(state->port_base[port] + APCIE_PORT_APPCLK, APCIE_PORT_APPCLK_EN);
        }

        for (int phy = 0; phy < state->num_phys; phy++) {
            clear32(state->phy_base[phy] + APCIE_PHY_CTRL, state->pcie_regs->phy_ctrl_reset);
            clear32(state->phy_base[phy] + APCIE_PHY_CTRL, APCIE_PHY_CTRL_CLK1REQ);
            clear32(state->phy_base[phy] + APCIE_PHY_CTRL, APCIE_PHY_CTRL_CLK0REQ);
        }

        state->initialized = false;
    }

    pcie_initialized = false;
    printf("pcie: Shutdown.\n");

    return 0;
}
