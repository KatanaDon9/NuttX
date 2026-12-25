// PX4 TREE DESTINATION: PX4-Autopilot/platforms/nuttx/NuttX/nuttx/arch/arm/src/stm32h7/stm32_idle.c
/****************************************************************************
 * arch/arm/src/stm32h7/stm32_idle.c
 *
 *   Copyright (c) 2026 Donald Walck Combat Evolved LLC. All rights reserved.
 *
 * WHY THIS FILE EXISTS: STM32H7 had no chip idle file, so every H7 build
 * linked the generic common/arm_idle.c, whose WFI is dead code behind a
 * bare "#if 0" (arm_idle.c:59-61) with no debug-build guard.  up_idle()
 * returned instantly, the scheduler idle loop (sched/init/nx_start.c:742)
 * spun it forever, and the Cortex-M7 burned full clock while idle -- the
 * H7/ST family "runs hot" defect.  This file gives the H7 a real idle
 * that sleeps, using the in-tree debug-guard pattern of
 * stm32/stm32_idle.c:188 and stm32u5/stm32_idle.c:93.
 * Full investigation: Claude/fixes/CORVONV1_H743_IDLE_WFI.md
 * Apply pack (Make.defs + Kconfig edits): Claude/fixes/APPLY_H743_IDLE_WFI.md
 *
 * Licensed to the Apache Software Foundation (ASF) under one or more
 * contributor license agreements.  See the NOTICE file distributed with
 * this work for additional information regarding copyright ownership.  The
 * ASF licenses this file to you under the Apache License, Version 2.0 (the
 * "License"); you may not use this file except in compliance with the
 * License.  You may obtain a copy of the License at
 *
 *   http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS, WITHOUT
 * WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.  See the
 * License for the specific language governing permissions and limitations
 * under the License.
 *
 ****************************************************************************/

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <nuttx/arch.h>
#include <nuttx/board.h>

#include "arm_internal.h"
#include "stm32_rcc.h"   /* STM32_RCC_AHB1LPENR + RCC_AHB1LPENR_OTGFSULPILPEN */

/****************************************************************************
 * Preprocessor Definitions
 ****************************************************************************/

/* Manage the IDLE LED if the board defines one */

#if defined(CONFIG_ARCH_LEDS) && defined(LED_IDLE)
#  define BEGIN_IDLE() board_autoled_on(LED_IDLE)
#  define END_IDLE()   board_autoled_off(LED_IDLE)
#else
#  define BEGIN_IDLE()
#  define END_IDLE()
#endif

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: up_idle
 *
 * Description:
 *   up_idle() is the logic that will be executed when there is no other
 *   ready-to-run task.  This is processor idle time and will continue until
 *   some interrupt occurs to cause a context switch from the idle task.
 *
 *   Halting the Cortex-M7 with WFI stops it burning ~480 MHz of dynamic
 *   power while doing nothing.  With the periodic 1 kHz SysTick and no
 *   tickless idle, the deepest sleep is one tick (1 ms); any peripheral
 *   IRQ also wakes the core.  DMA (e.g. SDMMC IDMA) runs autonomously in
 *   the bus matrix while the core sleeps, and its completion interrupt is
 *   the wake event, so sleeping with a transfer in flight is safe.
 *
 ****************************************************************************/

void up_idle(void)
{
#if defined(CONFIG_SUPPRESS_INTERRUPTS) || defined(CONFIG_SUPPRESS_TIMER_INTS)
  /* If the system is idle and there are no timer interrupts, then process
   * "fake" timer interrupts.  Hopefully, something will wake up.
   */

  nxsched_process_timer();
#else

  /* ===================================================================
   * CORRECTION 2 (2026-07-22): USB2 OTG_FS dies at the first WFI unless
   * the USB2 ULPI sleep-mode clock is disabled before the core sleeps.
   *
   * WHY: RCC_AHB1LPENR bit 28 (USB2 ULPI clock enable during Sleep) is
   * SET at reset.  USB2 has no ULPI PHY -- it is the FS-only port with
   * the internal PHY, and it is THIS board's USB device port
   * (CONFIG_STM32H7_OTGFS=y, defconfig:190; NuttX OTGFS = USB2 at
   * 0x40080000, hardware/stm32h7x3xx_memorymap.h:150).  With bit 28
   * set, the first core Sleep breaks USB2 clocking -> host reports
   * "USB device not recognized".  Clearing it once before the first
   * WFI is ST's own cure: __HAL_RCC_USB2_OTG_FS_ULPI_CLK_SLEEP_DISABLE.
   *
   * This is default register configuration, NOT a silicon erratum:
   * ES0392 Rev 15 (Sep 2025) read in full 2026-07-22 -- it contains no
   * USB-on-WFI erratum and never mentions RCC_AHB1LPENR.
   *
   * SOURCES (all verified 2026-07-22):
   *   ST community td-p/349477 (ST-support answer): "clear the 28th
   *     bit of the RCC_AHB1LPENR register: USB2OTGHSULPILPEN".
   *   ST CMSIS stm32h743xx.h:16056:
   *     RCC_AHB1LPENR_USB2OTGFSULPILPEN_Pos (28U); alias
   *     USB2OTGHSULPILPEN at :16064.
   *   In-tree bit define added by this fix's companion rcc.h edit
   *     (NuttX names USB2 bits "OTGFS": rcc.h:1020 = bit 27 OTGFSLPEN).
   *
   * HISTORY: the first correction cleared bit 26 (OTGHSULPILPEN =
   * USB1's ULPI path, a peripheral this board does not even enable) --
   * wrong sibling bit, failed on the bench.  Value AND applicability
   * must both be traced.
   * =================================================================== */

  static bool g_usb2_ulpi_lp_cleared = false;
  if (!g_usb2_ulpi_lp_cleared)
    {
      modifyreg32(STM32_RCC_AHB1LPENR, RCC_AHB1LPENR_OTGFSULPILPEN, 0);
      g_usb2_ulpi_lp_cleared = true;
    }

  /* Sleep until an interrupt occurs to save power.
   *
   * On debug builds, optionally skip WFI so an attached SWD/JTAG probe is
   * not dropped when the core halts.  (For a debugger that must survive WFI
   * on a normal build, set DBGMCU_CR DBGSLEEP_D1 during bring-up instead.)
   */

#if !(defined(CONFIG_DEBUG_SYMBOLS) && \
      defined(CONFIG_STM32H7_DISABLE_IDLE_SLEEP_DURING_DEBUG))
  BEGIN_IDLE();
  asm("wfi");
  END_IDLE();
#endif
#endif
}
