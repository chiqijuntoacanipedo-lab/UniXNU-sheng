// SPDX-License-Identifier: BSD-2-Clause-Patent
// WiFi bring-up on the sheng board. Stage 1 (boot argument wifi=1) is a read-only look at what the boot loaders left of the WCN7850
// path. Stage 2 (wifi=2) powers it and trains the PCIe0 link: WLAN_EN, the PCIe0 and PHY GDSCs, clocks, block resets, the QMP PHY
// tables (WifiPcieTables.h), the controller's PARF setup, PERST# release, LTSSM, and a configuration read of the endpoint's ID.
// The PHY supplies (L1E 0.88 V, L3E 1.2 V) are shared with the UFS PHY. WcnPower coordinates the WCN7850 PMU's six input rails and sleep
// clock between Wi-Fi and Bluetooth; the PCIe NoC vote belongs to Wi-Fi.
// The devicetree facts: the WCN7850 sits on PCIe0 (pcie@1c00000, qcom,pcie-sm8550, two lanes, device 17cb:1107 below the root port),
// WLAN_EN is GPIO 80, BT_EN GPIO 81, SW_CTRL GPIO 82, PERST# GPIO 94 (active low), WAKE# GPIO 96.
// gcc-sm8550.c: PCIe0 GDSC at 0x6b004 (bit 31 PWR_ON); clock votes in 0x52008 (slv_axi 0, mstr_axi 1, cfg_ahb 2, aux 3, pipe 4,
// slv_q2a 5, cnoc_sf 6) and 0x52000 (aggre_noc 12, ddrss_sf 19, phy_rchng 22); each branch reports CLK_OFF in bit 31 of its halt
// register. The controller's registers are read only when the GDSC is on and the cfg_ahb, aux, master and slave branches run: a read
// of an unclocked block stalls the bus.
#include <IOKit/IOLib.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IODeviceMemory.h>
#include <kern/thread.h>
#include <kern/cpu_data.h>
#include <pexpert/pexpert.h>
#include "WifiPcieTables.h"
#include <string.h>
#include "QcomRpmh.h"
#include "BootResetCore.h"
#include "MhiBoot.h"
#include "nw_abi.h"
#include "WifiFirmware.h"
#include "WcnPower.h"
#include "nw_control_endpoint.h"
#include <IOKit/IOLocks.h>
#include <sys/kern_control.h>
#include <sys/kern_control_private.h>
#include <sys/kpi_mbuf.h>
#include <sys/errno.h>
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IODeviceTreeSupport.h>
#include <libkern/c++/OSData.h>
#include <libkern/OSKextLib.h>
#include <mach/kmod.h>
#include <stdarg.h>
#include <kern/task.h>
#include <stdint.h>

extern "C" void native_wifi_logf(int level, const char *fmt, ...);

// [0] stage (1 mapped, 2 clocks read, 3 controller read; negative: the step that failed), [1] vote 0x52008, [2] vote 0x52000,
// [3] GDSC, [4] halt bits (bit i set: branch i of kBranches is off), [5] GPIO 80 | 82 << 8 | 94 << 16 (bit 0 input level, bit 1 output),
// [6] PARF LTSSM, [7] root port vendor/device, [8] link control/status, [9] PARF PHY control.
// Stage 2 steps in [0]: 10 WLAN_EN high, 11 GDSCs on, 12 clocks on, 13 PARF set up, 14 PHY ready and root port set up, 15 PERST# released, 16 link up,
// 17 endpoint ID read. [10] GPIO word after WLAN_EN, [11] GDSC bits (bit 0 PCIe0, bit 1 PHY) | halt bits << 8, [12] PCS_STATUS1 |
// PHY poll count << 16, [13] port debug 0 (LTSSM state in bits 0-5), [14] port debug 1, [15] endpoint vendor/device, [16] link ms
extern "C" int armcpu_spi_attach(uint32_t, bool, void (*)(void *), void *, uint32_t *, uint64_t *) __attribute__((weak_import));
extern "C" volatile uint32_t native_ufs_extra_stream __attribute__((weak_import));
extern "C" uint8_t *native_ufs_extra_va __attribute__((weak_import));
extern "C" volatile uint32_t native_ufs_extra_uncached __attribute__((weak_import));
extern "C" int native_ufs_extra_fault(uint32_t *) __attribute__((weak_import));
extern "C" volatile uint32_t native_ufs_extra_atos[8] __attribute__((weak_import));
extern "C" volatile uint32_t native_ufs_extra_iova __attribute__((weak_import)), native_ufs_extra_bytes __attribute__((weak_import));
extern "C" volatile uint32_t native_wifi_stats[29];
extern "C" volatile uint32_t native_wifi_dump[6 * 18];
extern "C" volatile uint32_t native_wifi_pmic[24 + 2 * 2 * 112];
extern "C" volatile uint32_t native_wifi_ep[16];
extern "C" volatile uint32_t native_wifi_pon[12];
extern "C" volatile uint32_t native_wifi_cfg[32];
extern "C" volatile uint32_t native_wifi_chip[16];
extern "C" volatile uint32_t native_wifi_ev[48];
extern "C" volatile uint32_t native_wifi_ldo[24];
extern "C" volatile uint32_t native_wifi_mhi[16];
extern "C" volatile uint32_t native_wifi_mhi_ms[8];
extern "C" char native_wifi_text[512][112];
extern "C" volatile uint32_t native_wifi_text_n;
extern "C" char native_wifi_note[128][112];
extern "C" volatile uint32_t native_wifi_note_n;
// [10..12] BHI debug words; [13] MHI status register; [14] ms spent; [15] BHIe status.
volatile uint32_t native_wifi_mhi[16];
// Milliseconds since the download started when: [0] the buffers were ready, [1] Data firmware was found, [2] the image was read, [3] the SMMU stream was mapped,
// [4] the boot loader was started, [5] the contexts were programmed, [6] the run ended.
volatile uint32_t native_wifi_mhi_ms[8];
// The WiFi module's messages: a ring of 512
