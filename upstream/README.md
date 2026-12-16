# Upstream contribution: STM32F1 ADC prescaler

Found while configuring the EPS node's ADC: `apps/eps/boards/ecu_f103.overlay` has to add the `adc_pre` clock itself, otherwise ADC1 runs at 36 MHz. The upstream F1 boards have the same problem.

| Item | Value |
| :--- | :--- |
| Patch | [`0001-boards-stm32f1-set-the-ADC-prescaler-on-boards-enabl.patch`](0001-boards-stm32f1-set-the-ADC-prescaler-on-boards-enabl.patch) |
| Base | Zephyr `main` at `edc0fe4` (2026-12-16) |
| Boards | `nucleo_f103rb`, `stm32_min_dev`, `stm32f103_mini`, `waveshare_open103z` |
| Build check | `tests/drivers/adc/adc_api` built for all four boards (on v4.5.0, same hunks): no warnings. The generated devicetree has `clock-names = "adcx", "adc_pre"` |
| Hardware check | Not done yet. The same setting is in the EPS node (STM32F103C8); add the result of its bench run (`bench/zephyr-bringup-checklist.md`, item 1.3) to the PR |
| Existing issue or PR | None found for this problem (searched for `ADC_PRE`/`adc_pre` with F1). Related: #97725 moved the prescaler into the ADC `clocks` property |

## Before submitting

1. The commit is signed off as `Local Dev <dev@local>`. Zephyr's DCO check needs your real name and email:
   ```powershell
   git -C E:\ecu-ws\upstream\zephyr commit --amend --reset-author -s --no-edit
   ```
   then remove the old `Signed-off-by` line with `git commit --amend`.
2. Fork `zephyrproject-rtos/zephyr`, push the branch `boards-stm32f1-adc-prescaler` from `E:\ecu-ws\upstream\zephyr` to the fork, and open the PR against `main`.
3. Optional, but it makes the review faster: measure a known voltage on one of these boards before and after the patch, and add the result to the PR.

## PR text

**Title:** boards: stm32f1: set the ADC prescaler on boards enabling ADC1

**Description:**

The STM32F1 ADC clock must not exceed 14 MHz (RM0008). It is PCLK2 divided by `RCC_CFGR.ADCPRE`, whose reset value is /2.

`nucleo_f103rb`, `stm32_min_dev`, `stm32f103_mini` and `waveshare_open103z` enable ADC1 with PCLK2 = 72 MHz and leave ADCPRE at /2, so the ADC runs at 36 MHz. `nucleo_f103rb` used to set `adc-prescaler = <2>` on the RCC node, which also gave /2. That property no longer exists since #97725.

This PR adds the `adc_pre` clock with `ADC_PRE_DIV_6` to these boards: 72 MHz / 6 = 12 MHz, the highest ADC clock within the limit.

Tested: `west build -b <board> tests/drivers/adc/adc_api` for the four boards; the generated devicetree has the new clock. <!-- Add the STM32F103C8 bench result here before submitting. -->
