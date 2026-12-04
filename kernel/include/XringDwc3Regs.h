// SPDX-License-Identifier: BSD-2-Clause-Patent
/*
 * XringDwc3Regs.h — Verified XRING O1 USB2-HS Device Mode Register Map & Constants
 *
 * Cross-verified against:
 *   - references/violin-v-oss/platform/O1/{hss1_crg.h,lpis_actrl.h,usb_sctrl.h,DWC_usb31_header.h}
 *   - references/violin-v-oss/xring-modules/drivers/usb/{xr-usb-o1.c,xr-usb-hsphy.c,xr-usb-repeater.c}
 *   - Live Stage-7I silicon probe (outputs/stage7i-bank1-usb-pogo/stage7i_probe.S, TOTAL_TRAPS=0)
 */
#ifndef XRING_DWC3_REGS_H
#define XRING_DWC3_REGS_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Verified non-secure physical base addresses on XRING O1 / O81A (violin) */
#define XR_USB_HSS1_CRG_PA              0xE1A83000ULL
#define XR_USB_LPIS_ACTRL_PA            0xE1508000ULL
#define XR_USB_SCTRL_PA                 0xE1890000ULL
#define XR_USB_DWC3_PA                  0xE1AC0000ULL
#define XR_USB_I2C12_PA                 0xEC10C000ULL

#define XR_USB_I2C12_PERI_CRG_BIT       12u
#define XR_USB_PTN3222_ADDR7            0x4Fu
#define XR_USB_PTN3222_RESET_GPIO       154u /* GPIO5 bit 9 */

/* ---- HSS1_CRG (0xE1A83000) ---- */
#define XR_HSS1_CLKGT0_W1S              0x0000u
#define XR_HSS1_CLKGT0_W1C              0x0004u
#define XR_HSS1_CLKGT0_RO               0x0008u
#define XR_HSS1_CLKST0                  0x000Cu
#define XR_HSS1_CLKGT2_W1S              0x0010u
#define XR_HSS1_CLKGT2_W1C              0x0014u
#define XR_HSS1_CLKGT2_RO               0x0018u
#define XR_HSS1_CLKST2                  0x001Cu
#define XR_HSS1_RST0_W1S                0x0020u
#define XR_HSS1_RST0_W1C                0x0024u
#define XR_HSS1_RST0_RO                 0x0028u

/* 10 USB clocks in CLKGT0: bits 6..12, 26..28 */
#define XR_HSS1_CLKGT0_USB_MASK         0x1C001FC0u
#define XR_HSS1_CLKGT0_SCTRL_APB_BIT    (1u << 8)
/* 2 USB clocks in CLKGT2: ACLK_USBCTRL_TPC(1), PCLK_EUSB_ABRG_SLV(2) */
#define XR_HSS1_CLKGT2_USB_MASK         0x00000006u
/* SCTRL, USBSYS_APB_N (eUSB, TCA and both ComboPHY APBs), VCC and USBCTRL TPC. */
#define XR_HSS1_RST0_USB_MASK           0x00207E00u

/* ---- LPIS_ACTRL (0xE1508000) ---- */
#define XR_LPIS_HSS1_BUS_PDOM_REQ       0x04C0u
#define XR_LPIS_HSS1_BUS_PDOM_IDLE      0x04C4u

#define XR_LPIS_USB_IDLEREQ_BIT         (1u << 2)
#define XR_LPIS_USB_IDLEREQ_BMBW        (1u << (2u + 16u)) /* 0x00040000 */
#define XR_LPIS_USB_IDLEACK_BIT         (1u << 2)
#define XR_LPIS_USB_IDLE_BIT            (1u << 8)
#define XR_LPIS_USB_IDLE_STATUS_MASK    (XR_LPIS_USB_IDLEACK_BIT | XR_LPIS_USB_IDLE_BIT) /* 0x104 */

/* ---- USB_SCTRL (0xE1890000) ---- */
#define XR_USBS_VERSION                 0x0000u
#define XR_USBS_DEBUG_STATUS            0x0034u
#define XR_USBS_PIPE_STATUS             0x0038u
#define XR_USBS_VBUS_VALID_CC_SEL       0x0040u
#define XR_USBS_PIPE_MX_PCLK_READY      0x0090u
#define XR_USBS_INTR_MASK               0x00BCu
#define XR_USBS_CTRL_RST_N_W1S          0x00C0u
#define XR_USBS_CTRL_RST_N_W1C          0x00C4u
#define XR_USBS_CTRL_RST_N_RO           0x00C8u
#define XR_USBS_PHY_PLL_CPBIAS          0x010Cu
#define XR_USBS_EUSB_SOFT_ENABLE        0x0138u
#define XR_USBS_TEST_IDDQ               0x0150u
#define XR_USBS_EUSB_RST_W1S            0x016Cu
#define XR_USBS_EUSB_RST_W1C            0x0170u
#define XR_USBS_EUSB_RST_RO             0x0174u
#define XR_USBS_UTMI_CLK_FORCE_EN       0x0184u
#define XR_USBS_PHY_TEST_MODE           0x0224u
#define XR_USBS_COMBOPHY_POWER_PRESENT  0x023Cu
#define XR_USBS_COMBOPHY_APB0_MODE      0x0250u
#define XR_USBS_COMBOPHY_RESET_W1C      0x0294u
#define XR_USBS_COMBOPHY_POWER_EN       0x02A0u
#define XR_USBS_COMBOPHY_POWER_STABLE   0x02A4u
#define XR_USBS_COMBOPHY_SRAM_BOOT      0x02A8u
#define XR_USBS_COMBOPHY_SRAM_INIT      0x02ACu

#define XR_USBS_VBUS_SEL_BIT            (1u << 0)
#define XR_USBS_VBUS_CC_BIT             (1u << 1)
#define XR_USBS_INTR_ACPU_MASK_BIT      (1u << 0)
#define XR_USBS_INTR_ADSP_MASK_BIT      (1u << 2)
#define XR_USBS_PLL_CPBIAS_MASK         0x0000007Fu
#define XR_USBS_PHY_TEST_PWRDN_BIT      (1u << 1)
#define XR_USBS_COMBOPHY_POWER_MASK     0x07u /* PCS, PMA and UPCS */
#define XR_USBS_COMBOPHY_STABLE_MASK    0x03u /* PCS and UPCS */
#define XR_USBS_COMBOPHY_APB0_MODE_MASK 0x03u
#define XR_USBS_COMBOPHY_BOOT_MODE_MASK 0x1Eu /* SRAM mode and bootload mode */
#define XR_USBS_COMBOPHY_SRAM_DONE_BIT  0x01u
#define XR_USB_TCA_TIMEOUT_REG          0x24u
#define XR_USB_TCA_TIMEOUT_MASK         0xFFFFFu
#define XR_USB_COMBOPHY_FW_OFFSET       0x20000u
#define XR_USB_COMBOPHY_APB_SIZE        0x40000u

/* ---- PTN3222 eUSB2 Repeater @ 0x4F (xr-usb-repeater.c) ---- */
#define XR_PTN_REG_RESET_CONTROL        0x01u
#define XR_PTN_REG_LINK_CONTROL1        0x02u
#define XR_PTN_REG_EUSB2_RX_CONTROL     0x04u
#define XR_PTN_REG_USB2_RX_CONTROL      0x06u
#define XR_PTN_REG_USB2_TX_CONTROL1     0x07u
#define XR_PTN_REG_USB2_TX_CONTROL2     0x08u
#define XR_PTN_REG_USB2_SQUELCH_TUNE    0x0Au
#define XR_PTN_REG_DEVICE_STATUS        0x0Fu
#define XR_PTN_REG_LINK_STATUS          0x10u
#define XR_PTN_REG_REVISION_ID          0x13u
#define XR_PTN_REG_CHIP_ID_0            0x14u
#define XR_PTN_REG_CHIP_ID_1            0x15u
#define XR_PTN_REG_CHIP_ID_2            0x16u

#define XR_PTN3222_EXPECTED_CHIP_ID     0x00113222u

typedef struct {
    uint8_t reg;
    uint8_t val;
} XringPtn3222RegPair;

/* Exact O81A / violin Device-mode PTN3222 tuning table from running-fdt.dts:17428-17439 */
#define XR_PTN3222_DEVICE_TUNE_COUNT 5u
static const XringPtn3222RegPair kXringPtn3222DeviceTune[XR_PTN3222_DEVICE_TUNE_COUNT] = {
    { XR_PTN_REG_EUSB2_RX_CONTROL, 0x33u },
    { XR_PTN_REG_USB2_RX_CONTROL,  0x52u },
    { XR_PTN_REG_USB2_TX_CONTROL1, 0x22u },
    { XR_PTN_REG_USB2_TX_CONTROL2, 0x65u },
    { XR_PTN_REG_USB2_SQUELCH_TUNE, 0x03u },
};

/* ---- Synopsys DWC_usb31 v2.00a (0xE1AC0000, DWC_usb31_header.h) ---- */
#define XR_DWC3_CAPLENGTH               0x0000u
#define XR_DWC3_GCTL                    0xC110u
#define XR_DWC3_GSTS                    0xC118u
#define XR_DWC3_GUCTL1                  0xC11Cu
#define XR_DWC3_GSNPSID                 0xC120u
#define XR_DWC3_GHWPARAMS0              0xC140u
#define XR_DWC3_GHWPARAMS1              0xC144u
#define XR_DWC3_GHWPARAMS3              0xC14Cu
#define XR_DWC3_GBMUCTL                 0xC164u
#define XR_DWC3_USB31_VER_NUMBER        0xC1A0u
#define XR_DWC3_USB31_VER_TYPE          0xC1A4u
#define XR_DWC3_GUSB2PHYCFG0            0xC200u
#define XR_DWC3_GUSB3PIPECTL0           0xC2C0u
#define XR_DWC3_GEVNTADRLO0             0xC400u
#define XR_DWC3_GEVNTADRHI0             0xC404u
#define XR_DWC3_GEVNTSIZ0               0xC408u
#define XR_DWC3_GEVNTCOUNT0             0xC40Cu
#define XR_DWC3_DCFG                    0xC700u
#define XR_DWC3_DCTL                    0xC704u
#define XR_DWC3_DEVTEN                  0xC708u
#define XR_DWC3_DSTS                    0xC70Cu
#define XR_DWC3_DALEPENA                0xC720u

#define XR_DWC3_EXPECTED_VER_NUMBER     0x3230302Au /* "200*" = v2.00a */
#define XR_DWC3_EXPECTED_VER_TYPE       0x67612A2Au /* "ga**" */

/* GCTL bits */
#define XR_DWC3_GCTL_DSBLCLKGTNG        (1u << 0)
#define XR_DWC3_GCTL_CORESOFTRESET      (1u << 11)
#define XR_DWC3_GCTL_PRTCAPDIR_SHIFT    12u
#define XR_DWC3_GCTL_PRTCAPDIR_MASK     (3u << 12)
#define XR_DWC3_GCTL_PRTCAP_HOST        1u
#define XR_DWC3_GCTL_PRTCAP_DEVICE      2u

/* GUCTL1 / GBMUCTL quirks (xr-usb-hsphy.c:287-308) */
#define XR_DWC3_GUCTL1_HW_LPM_HLE_DIS   (1u << 13)
#define XR_DWC3_GUCTL1_HW_LPM_CAP_DIS   (1u << 14)
#define XR_DWC3_GBMUCTL_ACTIVE_ID_EN    (1u << 1)

/* GUSB2PHYCFG0 / GUSB3PIPECTL0 bits */
#define XR_DWC3_GUSB2PHYCFG_SUSPHY      (1u << 6)
#define XR_DWC3_GUSB2PHYCFG_ENBLSLPM    (1u << 8)
#define XR_DWC3_GUSB2PHYCFG_PHYSOFTRST  (1u << 31)
#define XR_DWC3_GUSB3PIPECTL_SUSPHY     (1u << 17)
#define XR_DWC3_GUSB3PIPECTL_PHYSOFTRST (1u << 31)

/* GEVNTSIZ0 bits */
#define XR_DWC3_GEVNTSIZ_SIZE_MASK      0x0000FFFFu
#define XR_DWC3_GEVNTSIZ_INTMASK        (1u << 31)
#define XR_DWC3_EVNTBUF_ALIGN           64u
#define XR_DWC3_EVNTBUF_MAX_BYTES       65532u

/* DCFG / DCTL / DSTS bits */
#define XR_DWC3_DCFG_DEVSPD_MASK        0x00000007u
#define XR_DWC3_DCFG_DEVSPD_HS          0u /* USB 2.0 High-Speed */
#define XR_DWC3_DCFG_DEVADDR_MASK       (0x7Fu << 3)
#define XR_DWC3_DCTL_CSFTRST            (1u << 30)
#define XR_DWC3_DCTL_RUN_STOP           (1u << 31)
#define XR_DWC3_DSTS_DEVCTRLHLT         (1u << 22)

/* Basic Device Events: Disconnect(0), USBReset(1), ConnectDone(2), LinkStChg(3), Wakeup(4) */
#define XR_DWC3_DEVTEN_BASIC_MASK       0x0000001Fu

/* Bring-up status / error codes */
typedef enum {
    XR_DWC3_OK = 0,
    XR_DWC3_ERR_INVALID_ARG = -1,
    XR_DWC3_ERR_CLK_GATE = -2,
    XR_DWC3_ERR_BUS_IDLE_TIMEOUT = -3,
    XR_DWC3_ERR_RST_GATE = -4,
    XR_DWC3_ERR_PTN_GPIO = -5,
    XR_DWC3_ERR_PTN_I2C = -6,
    XR_DWC3_ERR_PTN_ID = -7,
    XR_DWC3_ERR_SCTRL_DEAD = -8,
    XR_DWC3_ERR_CTRL_RST = -9,
    XR_DWC3_ERR_DWC3_ID = -10,
    XR_DWC3_ERR_CSFTRST_TIMEOUT = -11,
    XR_DWC3_ERR_EVNTBUF_INVALID = -12,
    XR_DWC3_ERR_HALT_TIMEOUT = -13,
    XR_DWC3_ERR_COMBOPHY_POWER = -14,
    XR_DWC3_ERR_COMBOPHY_SRAM = -15,
} XringDwc3Status;

/* MMIO block selector for host-testable callbacks */
typedef enum {
    XR_USB_BLK_HSS1_CRG = 0,
    XR_USB_BLK_LPIS_ACTRL = 1,
    XR_USB_BLK_USB_SCTRL = 2,
    XR_USB_BLK_DWC3 = 3,
    XR_USB_BLK_COMBOPHY_APB,
    XR_USB_BLK_COMBOPHY_TCA,
    XR_USB_BLK_COUNT,
} XringUsbBlock;

typedef struct {
    void *ctx;
    uint32_t (*mmio_read32)(void *ctx, XringUsbBlock blk, uint32_t off);
    void (*mmio_write32)(void *ctx, XringUsbBlock blk, uint32_t off, uint32_t val);
    void (*delay_us)(void *ctx, uint32_t us);
    bool (*gpio_set_output)(void *ctx, uint32_t gpio, bool high);
    bool (*i2c_read8)(void *ctx, uint8_t addr7, uint8_t reg, uint8_t *out_val);
    bool (*i2c_write8)(void *ctx, uint8_t addr7, uint8_t reg, uint8_t val);
} XringDwc3Ops;

typedef struct {
    uint64_t evnt_buf_pa;      /* 64-byte aligned physical address of non-coherent Event Buffer */
    uint32_t evnt_buf_size;    /* 4..65532 bytes, multiple of 4 (typically 4096) */
    const uint16_t *combophy_firmware;
    uint32_t combophy_words;
    bool configure_ptn3222;    /* Drive GPIO_154 + verify/tune PTN3222 @ 0x4F on I2C12 */
    bool enable_acpu_irq;      /* Unmask USB_INTR_MASK bit 0 (ACPU); always masks ADSP bit 2 */
    bool assert_run_stop;      /* Assert DCTL.RUN_STOP (bit 31) at end of bring-up */
} XringDwc3Config;

typedef struct {
    uint32_t stage;            /* 0..9 bring-up milestone */
    uint32_t sctrl_version;
    uint32_t sctrl_debug;
    uint32_t sctrl_pclk_ready;
    uint32_t dwc3_gsnpsid;
    uint32_t dwc3_ver_number;
    uint32_t dwc3_ver_type;
    uint32_t dwc3_hwparams0;
    uint32_t dwc3_hwparams3;
    uint32_t dwc3_num_eps;
    uint32_t dwc3_gctl;
    uint32_t dwc3_gusb2phycfg0;
    uint32_t dwc3_gusb3pipectl0;
    uint32_t dwc3_dctl;
    uint32_t dwc3_dsts;
    uint8_t  ptn_rev_id;
    uint32_t ptn_chip_id;
    XringDwc3Status last_error;
} XringDwc3State;

#ifdef __cplusplus
}
#endif

#endif /* XRING_DWC3_REGS_H */
