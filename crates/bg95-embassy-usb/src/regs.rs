//! Synopsys DWC3 (`0x01A0_0000`) + Qualcomm QSCRATCH (`0x01AF_8800`) register map.
//!
//! Verified against `svd/specs/a7/usb_dwc3.yaml` and `sim/a7/machine/mdm9205_dwc3.h`.

use bg95_pac::offsets::a7::usb_dwc3 as reg;

/// USB20S / Synopsys DWC3 physical MMIO base on MDM9205 (2 MiB window, from `bg95-pac`).
pub const DWC3_BASE: usize = bg95_pac::a7::UsbDwc3::ADDR;
/// QSCRATCH physical MMIO base (`DWC3_BASE + 0xF8800`).
pub const QSCRATCH_BASE: usize = DWC3_BASE + (reg::QSCRATCH_008 - 0x08);

/// GIC interrupt ID for `usb20s_ee1_irq` (SPI 43 = GIC INTID 75).
pub const USB20S_EE1_IRQ: u16 = 75;
/// GIC interrupt ID for `spmi_pic_irq` (SPI 190 = GIC INTID 222, VBUS PID `0xC0`).
pub const SPMI_PIC_IRQ: u16 = 222;
/// PME9205 SPMI VREGMGR / USB VBUS peripheral ID (channel 0, `INT_RT_STS +0x10` bit 0).
pub const SPMI_PID_VBUS: u8 = 0xC0;

/// Hardware silicon identity constants (`mdm9205_dwc3.h`).
pub const GSNPSID_MDM9205: u32 = 0x5533_320A;
pub const GHWPARAMS3_MDM9205: u32 = 0x0821_0084;
pub const NUM_PHYS_EPS: usize = 16;

// ---- Global registers (relative to DWC3_BASE, from `bg95_pac::offsets::a7::usb_dwc3`) ----
pub const GSBUSCFG0: usize = reg::GSBUSCFG0;
pub const GSBUSCFG1: usize = reg::GSBUSCFG1;
pub const GTXTHRCFG: usize = reg::GTXTHRCFG;
pub const GRXTHRCFG: usize = reg::GRXTHRCFG;
pub const GCTL: usize = reg::GCTL;
pub const GSTS: usize = reg::GSTS;
pub const GSNPSID: usize = reg::GSNPSID;
pub const GGPIO: usize = reg::GGPIO;
pub const GUID: usize = reg::GUID;
pub const GUCTL: usize = reg::GUCTL;
pub const GHWPARAMS3: usize = reg::GHWPARAMS3;
pub const GUSB2PHYCFG0: usize = reg::GUSB2PHYCFG0;
pub const GUSB3PIPECTL0: usize = reg::GUSB3PIPECTL0;
pub const GUSB3PIPECTL_SUSPENDENABLE: u32 = 1 << 17;
pub const GUSB3PIPECTL_U2SSINP3OK_OR_SUSP: u32 = 1 << 18;

// QSCRATCH_GENERAL_CFG (`0x01AF_8808`) bit masks (firehose.elf FUN_08c53638)
pub const QSCRATCH_GEN_PIPE_UTMI_CLK_SEL: u32 = 1 << 0;
pub const QSCRATCH_GEN_PIPE3_PHYSTATUS_SW: u32 = 1 << 3;
pub const QSCRATCH_GEN_PIPE_UTMI_CLK_DIS: u32 = 1 << 8;

// DCTL HIRDTHRES field (bits [28:24], firehose.elf writes 0x0780_0000)
pub const DCTL_HIRDTHRES_MASK: u32 = 0x1FF << 20;
pub const DCTL_HIRDTHRES_DEFAULT: u32 = 0x0780_0000;

// GCTL bits
pub const GCTL_DSBLCLKGTNG: u32 = 1 << 0;
pub const GCTL_CORESOFTRESET: u32 = 1 << 11;
pub const GCTL_PRTCAP_MASK: u32 = 3 << 12;
pub const GCTL_PRTCAP_HOST: u32 = 1 << 12;
pub const GCTL_PRTCAP_DEVICE: u32 = 2 << 12;

// ---- Event Buffer registers (0xC400 + n * 0x10, n = 0..3) ----
pub const GEVNT_BASE: usize = reg::GEVNTADRLO;
#[inline]
pub const fn gevntadrlo(n: usize) -> usize {
    reg::GEVNTADRLO + n * reg::GEVNTADRLO_STRIDE
}
#[inline]
pub const fn gevntadrhi(n: usize) -> usize {
    reg::GEVNTADRHI + n * reg::GEVNTADRHI_STRIDE
}
#[inline]
pub const fn gevntsiz(n: usize) -> usize {
    reg::GEVNTSIZ + n * reg::GEVNTSIZ_STRIDE
}
#[inline]
pub const fn gevntcount(n: usize) -> usize {
    reg::GEVNTCOUNT + n * reg::GEVNTCOUNT_STRIDE
}
pub const GEVNTSIZ_SIZE_MASK: u32 = 0x0000_FFFF;
pub const GEVNTSIZ_INTMASK: u32 = 1 << 31;
pub const GEVNTCOUNT_MASK: u32 = 0x0000_FFFF;

// ---- Device registers (0xC700..0xC720) ----
pub const DCFG: usize = reg::DCFG;
pub const DCTL: usize = reg::DCTL;
pub const DEVTEN: usize = reg::DEVTEN;
pub const DSTS: usize = reg::DSTS;
pub const DGCMDPAR: usize = reg::DGCMDPAR;
pub const DGCMD: usize = reg::DGCMD;
pub const DALEPENA: usize = reg::DALEPENA;

// DCFG bits
pub const DCFG_SPEED_MASK: u32 = 0x7;
pub const DCFG_HIGHSPEED: u32 = 0;
pub const DCFG_FULLSPEED: u32 = 1;
pub const DCFG_SUPERSPEED: u32 = 4;
pub const DCFG_DEVADDR_SHIFT: u32 = 3;
pub const DCFG_DEVADDR_MASK: u32 = 0x7F << DCFG_DEVADDR_SHIFT;
pub const DCFG_INTRNUM_SHIFT: u32 = 12;
pub const DCFG_NUMP_SHIFT: u32 = 17;
pub const DCFG_LPMCAP: u32 = 1 << 22;

// DCTL bits
pub const DCTL_RUN_STOP: u32 = 1 << 31;
pub const DCTL_CSFTRST: u32 = 1 << 30;

// DEVTEN bits
pub const DEVTEN_DISSCONNEVTEN: u32 = 1 << 0;
pub const DEVTEN_USBRSTEVTEN: u32 = 1 << 1;
pub const DEVTEN_CONNECTDONEEVTEN: u32 = 1 << 2;
pub const DEVTEN_ULSTCNGEN: u32 = 1 << 3;
pub const DEVTEN_WKUPEVTEN: u32 = 1 << 4;
pub const DEVTEN_HIBERREQEVTEN: u32 = 1 << 5;
pub const DEVTEN_U3L2L1SUSPEN: u32 = 1 << 6;
pub const DEVTEN_SOFTEVTEN: u32 = 1 << 7;
pub const DEVTEN_ERRTICERREVTEN: u32 = 1 << 9;
pub const DEVTEN_CMDCMPLTEN: u32 = 1 << 10;
pub const DEVTEN_EVNTOVERFLOWEN: u32 = 1 << 11;

/// Default device events enabled for USB 2.0 HS enumeration & transfers.
pub const DEVTEN_DEFAULT: u32 = DEVTEN_DISSCONNEVTEN
    | DEVTEN_USBRSTEVTEN
    | DEVTEN_CONNECTDONEEVTEN
    | DEVTEN_ULSTCNGEN
    | DEVTEN_WKUPEVTEN
    | DEVTEN_U3L2L1SUSPEN
    | DEVTEN_ERRTICERREVTEN;

// DSTS bits
pub const DSTS_CONNECTSPD_MASK: u32 = 0x7;
pub const DSTS_USBLNKST_SHIFT: u32 = 18;
pub const DSTS_USBLNKST_MASK: u32 = 0xF << DSTS_USBLNKST_SHIFT;
pub const DSTS_DEVCTRLHLT: u32 = 1 << 22;

// ---- Physical Endpoint Command registers (0xC800 + ep * 0x10) ----
pub const DEPCMD_BASE: usize = reg::DEPCMDPAR2;
#[inline]
pub const fn depcmdpar2(ep: u8) -> usize {
    reg::DEPCMDPAR2 + (ep as usize) * reg::DEPCMDPAR2_STRIDE
}
#[inline]
pub const fn depcmdpar1(ep: u8) -> usize {
    reg::DEPCMDPAR1 + (ep as usize) * reg::DEPCMDPAR1_STRIDE
}
#[inline]
pub const fn depcmdpar0(ep: u8) -> usize {
    reg::DEPCMDPAR0 + (ep as usize) * reg::DEPCMDPAR0_STRIDE
}
#[inline]
pub const fn depcmd(ep: u8) -> usize {
    reg::DEPCMD + (ep as usize) * reg::DEPCMD_STRIDE
}

// DEPCMD bits & command types
pub const DEPCMD_CMDTYP_MASK: u32 = 0xF;
pub const DEPCMD_CMDIOC: u32 = 1 << 8;
pub const DEPCMD_CMDACT: u32 = 1 << 10;
pub const DEPCMD_HIPRI_FORCERM: u32 = 1 << 11;
pub const DEPCMD_STATUS_SHIFT: u32 = 12;
pub const DEPCMD_STATUS_MASK: u32 = 0xF << DEPCMD_STATUS_SHIFT;
pub const DEPCMD_PARAM_SHIFT: u32 = 16;
pub const DEPCMD_RSC_IDX_MASK: u32 = 0x7F;

pub const DEPCMD_SETEPCONFIG: u32 = 1;
pub const DEPCMD_SETTRANSFRESOURCE: u32 = 2;
pub const DEPCMD_GETEPSTATE: u32 = 3;
pub const DEPCMD_SETSTALL: u32 = 4;
pub const DEPCMD_CLEARSTALL: u32 = 5;
pub const DEPCMD_STARTTRANSFER: u32 = 6;
pub const DEPCMD_UPDATETRANSFER: u32 = 7;
pub const DEPCMD_ENDTRANSFER: u32 = 8;
pub const DEPCMD_DEPSTARTCFG: u32 = 9;

// SETEPCONFIG PAR0 / PAR1 bitfields
pub const DEPCFG_EP_TYPE_SHIFT: u32 = 1;
pub const DEPCFG_MPS_SHIFT: u32 = 3;
pub const DEPCFG_FIFO_NUM_SHIFT: u32 = 17;
pub const DEPCFG_BURST_SIZE_SHIFT: u32 = 22;
pub const DEPCFG_ACTION_INIT: u32 = 0 << 30;
pub const DEPCFG_ACTION_MODIFY: u32 = 2 << 30;

pub const DEPCFG_XFER_CMPL_EN: u32 = 1 << 8;
pub const DEPCFG_XFER_IN_PROG_EN: u32 = 1 << 9;
pub const DEPCFG_XFER_NRDY_EN: u32 = 1 << 10;
pub const DEPCFG_EP_DIR_IN: u32 = 1 << 25;
pub const DEPCFG_EP_NUM_SHIFT: u32 = 26;

pub const EP_TYPE_CONTROL: u8 = 0;
pub const EP_TYPE_ISOC: u8 = 1;
pub const EP_TYPE_BULK: u8 = 2;
pub const EP_TYPE_INTR: u8 = 3;

// ---- QSCRATCH glue registers (relative to DWC3_BASE) ----
pub const QSCRATCH_GENERAL_CFG: usize = reg::QSCRATCH_008;
pub const QSCRATCH_RAM1_REG: usize = reg::QSCRATCH_00C;
pub const QSCRATCH_HS_PHY_CTRL: usize = reg::QSCRATCH_010;
pub const QSCRATCH_SS_PHY_CTRL: usize = reg::QSCRATCH_SS_PHY_CTRL;
pub const QSCRATCH_PWR_EVNT_IRQ_STAT: usize = reg::QSCRATCH_058;
pub const QSCRATCH_PWR_EVNT_IRQ_MASK: usize = reg::QSCRATCH_05C;

/// `QSCRATCH_HS_PHY_CTRL` (`0x01AF_8810`) bits 20 & 28 (apps.elf `0x815203d4`).
pub const QSCRATCH_HS_PHY_UTMI_VBUS_VALID: u32 = 1 << 20;
pub const QSCRATCH_HS_PHY_SW_SESSVLD_SEL: u32 = 1 << 28;
pub const QSCRATCH_SS_PHY_LANE0_PWR_PRESENT: u32 = 1 << 24;

// ---- 32-bit Event word encodings ----
pub const EVENT_IS_NON_EP: u32 = 1 << 0;
pub const DEPEVT_EPNUM_SHIFT: u32 = 1;
pub const DEPEVT_EPNUM_MASK: u32 = 0x1F;
pub const DEPEVT_TYPE_SHIFT: u32 = 6;
pub const DEPEVT_TYPE_MASK: u32 = 0xF;
pub const DEPEVT_STATUS_SHIFT: u32 = 12;
pub const DEPEVT_STATUS_MASK: u32 = 0xF;

pub const DEPEVT_XFERCOMPLETE: u8 = 0x01;
pub const DEPEVT_XFERINPROGRESS: u8 = 0x02;
pub const DEPEVT_XFERNOTREADY: u8 = 0x03;
pub const DEPEVT_EPCMDCMPLT: u8 = 0x07;

pub const DEPEVT_STATUS_CTRL_DATA: u8 = 1;
pub const DEPEVT_STATUS_CTRL_STATUS: u8 = 2;

pub const DEVT_TYPE_SHIFT: u32 = 8;
pub const DEVT_TYPE_MASK: u32 = 0xF;
pub const DEVT_INFO_SHIFT: u32 = 16;

pub const DEVT_DISCONN: u8 = 0x00;
pub const DEVT_USBRST: u8 = 0x01;
pub const DEVT_CONNECTDONE: u8 = 0x02;
pub const DEVT_ULSTCHNG: u8 = 0x03;
pub const DEVT_WAKEUP: u8 = 0x04;
pub const DEVT_SUSPEND: u8 = 0x06;
pub const DEVT_SOF: u8 = 0x07;
pub const DEVT_ERRATICERROR: u8 = 0x09;
pub const DEVT_CMDCMPL: u8 = 0x0A;
pub const DEVT_OVERFLOW: u8 = 0x0B;

// ---- 16-byte TRB control flags ----
pub const TRB_SIZE_MASK: u32 = 0x00FF_FFFF;
pub const TRB_CTRL_HWO: u32 = 1 << 0;
pub const TRB_CTRL_LST: u32 = 1 << 1;
pub const TRB_CTRL_CHN: u32 = 1 << 2;
pub const TRB_CTRL_CSP: u32 = 1 << 3;
pub const TRB_CTRL_TRBCTL_SHIFT: u32 = 4;
pub const TRB_CTRL_ISP_IMI: u32 = 1 << 10;
pub const TRB_CTRL_IOC: u32 = 1 << 11;

pub const TRBCTL_NORMAL: u32 = 1;
pub const TRBCTL_CONTROL_SETUP: u32 = 2;
pub const TRBCTL_CONTROL_STATUS2: u32 = 3;
pub const TRBCTL_CONTROL_STATUS3: u32 = 4;
pub const TRBCTL_CONTROL_DATA: u32 = 5;
pub const TRBCTL_LINK_TRB: u32 = 8;

/// Compute DWC3 physical endpoint index (`0..=15`) from logical ep + direction.
#[inline]
pub const fn phys_ep(ep_num: u8, is_in: bool) -> u8 {
    ((ep_num & 0x7) << 1) | (is_in as u8)
}
