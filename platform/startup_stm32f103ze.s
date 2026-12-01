/**
 * @file    platform/startup_stm32f103ze.s
 * @brief   GCC startup for STM32F103ZE (high-density), 512K Flash / 64K RAM.
 *
 * Equivalent to CORE/startup_stm32f10x_hd.s (MDK-ARM), retargeted for
 * arm-none-eabi-gcc. The Keil project keeps using its own startup file;
 * this one exists only so the firmware can be rebuilt without Keil.
 */

  .syntax unified
  .cpu cortex-m3
  .fpu softvfp
  .thumb

  .global g_pfnVectors
  .global Default_Handler

/* ---- reset handler ---- */
  .section .text.Reset_Handler
  .weak Reset_Handler
  .type Reset_Handler, %function
Reset_Handler:
  ldr   r0, =_sidata
  ldr   r1, =_sdata
  ldr   r2, =_edata

.Lcopy_data:
  cmp   r1, r2
  bcc   .Ldo_copy
  b     .Lzero_bss

.Ldo_copy:
  ldr   r3, [r0], #4
  str   r3, [r1], #4
  b     .Lcopy_data

.Lzero_bss:
  ldr   r1, =_sbss
  ldr   r2, =_ebss
  movs  r3, #0

.Lzero:
  cmp   r1, r2
  bcc   .Ldo_zero
  b     .Lrun

.Ldo_zero:
  str   r3, [r1], #4
  b     .Lzero

.Lrun:
  bl    SystemInit
  bl    __libc_init_array
  bl    main

.Lhang:
  b     .Lhang
  .size Reset_Handler, .-Reset_Handler

/* ---- default handler: any unhandled IRQ lands here ---- */
  .section .text.Default_Handler,"ax",%progbits
  .thumb_func
  .type Default_Handler, %function
Default_Handler:
  b     Default_Handler
  .size Default_Handler, .-Default_Handler

/* ---- vector table ---- */
  .section .isr_vector,"a",%progbits
  .type g_pfnVectors, %object
g_pfnVectors:
  .word _estack
  .word Reset_Handler
  .word NMI_Handler
  .word HardFault_Handler
  .word MemManage_Handler
  .word BusFault_Handler
  .word UsageFault_Handler
  .word 0
  .word 0
  .word 0
  .word 0
  .word SVC_Handler
  .word DebugMon_Handler
  .word 0
  .word PendSV_Handler
  .word SysTick_Handler

  /* external interrupts 0..59 */
  .word WWDG_IRQHandler
  .word PVD_IRQHandler
  .word TAMPER_IRQHandler
  .word RTC_IRQHandler
  .word FLASH_IRQHandler
  .word RCC_IRQHandler
  .word EXTI0_IRQHandler
  .word EXTI1_IRQHandler
  .word EXTI2_IRQHandler
  .word EXTI3_IRQHandler
  .word EXTI4_IRQHandler
  .word DMA1_Channel1_IRQHandler
  .word DMA1_Channel2_IRQHandler
  .word DMA1_Channel3_IRQHandler
  .word DMA1_Channel4_IRQHandler
  .word DMA1_Channel5_IRQHandler
  .word DMA1_Channel6_IRQHandler
  .word DMA1_Channel7_IRQHandler
  .word ADC1_2_IRQHandler
  .word USB_HP_CAN1_TX_IRQHandler
  .word USB_LP_CAN1_RX0_IRQHandler
  .word CAN1_RX1_IRQHandler
  .word CAN1_SCE_IRQHandler
  .word EXTI9_5_IRQHandler
  .word TIM1_BRK_IRQHandler
  .word TIM1_UP_IRQHandler
  .word TIM1_TRG_COM_IRQHandler
  .word TIM1_CC_IRQHandler
  .word TIM2_IRQHandler
  .word TIM3_IRQHandler
  .word TIM4_IRQHandler
  .word I2C1_EV_IRQHandler
  .word I2C1_ER_IRQHandler
  .word I2C2_EV_IRQHandler
  .word I2C2_ER_IRQHandler
  .word SPI1_IRQHandler
  .word SPI2_IRQHandler
  .word USART1_IRQHandler
  .word USART2_IRQHandler
  .word USART3_IRQHandler
  .word EXTI15_10_IRQHandler
  .word RTCAlarm_IRQHandler
  .word USBWakeUp_IRQHandler
  .word TIM8_BRK_IRQHandler
  .word TIM8_UP_IRQHandler
  .word TIM8_TRG_COM_IRQHandler
  .word TIM8_CC_IRQHandler
  .word ADC3_IRQHandler
  .word FSMC_IRQHandler
  .word SDIO_IRQHandler
  .word TIM5_IRQHandler
  .word SPI3_IRQHandler
  .word UART4_IRQHandler
  .word UART5_IRQHandler
  .word TIM6_IRQHandler
  .word TIM7_IRQHandler
  .word DMA2_Channel1_IRQHandler
  .word DMA2_Channel2_IRQHandler
  .word DMA2_Channel3_IRQHandler
  .word DMA2_Channel4_5_IRQHandler
  .size g_pfnVectors, .-g_pfnVectors

/* ---- weak aliases: every handler defaults to a hang loop ---- */
  .macro weak_handler name
  .weak \name
  .thumb_set \name, Default_Handler
  .endm

  weak_handler NMI_Handler
  weak_handler HardFault_Handler
  weak_handler MemManage_Handler
  weak_handler BusFault_Handler
  weak_handler UsageFault_Handler
  weak_handler SVC_Handler
  weak_handler DebugMon_Handler
  weak_handler PendSV_Handler
  weak_handler SysTick_Handler
  weak_handler WWDG_IRQHandler
  weak_handler PVD_IRQHandler
  weak_handler TAMPER_IRQHandler
  weak_handler RTC_IRQHandler
  weak_handler FLASH_IRQHandler
  weak_handler RCC_IRQHandler
  weak_handler EXTI0_IRQHandler
  weak_handler EXTI1_IRQHandler
  weak_handler EXTI2_IRQHandler
  weak_handler EXTI3_IRQHandler
  weak_handler EXTI4_IRQHandler
  weak_handler DMA1_Channel1_IRQHandler
  weak_handler DMA1_Channel2_IRQHandler
  weak_handler DMA1_Channel3_IRQHandler
  weak_handler DMA1_Channel4_IRQHandler
  weak_handler DMA1_Channel5_IRQHandler
  weak_handler DMA1_Channel6_IRQHandler
  weak_handler DMA1_Channel7_IRQHandler
  weak_handler ADC1_2_IRQHandler
  weak_handler USB_HP_CAN1_TX_IRQHandler
  weak_handler USB_LP_CAN1_RX0_IRQHandler
  weak_handler CAN1_RX1_IRQHandler
  weak_handler CAN1_SCE_IRQHandler
  weak_handler EXTI9_5_IRQHandler
  weak_handler TIM1_BRK_IRQHandler
  weak_handler TIM1_UP_IRQHandler
  weak_handler TIM1_TRG_COM_IRQHandler
  weak_handler TIM1_CC_IRQHandler
  weak_handler TIM2_IRQHandler
  weak_handler TIM3_IRQHandler
  weak_handler TIM4_IRQHandler
  weak_handler I2C1_EV_IRQHandler
  weak_handler I2C1_ER_IRQHandler
  weak_handler I2C2_EV_IRQHandler
  weak_handler I2C2_ER_IRQHandler
  weak_handler SPI1_IRQHandler
  weak_handler SPI2_IRQHandler
  weak_handler USART1_IRQHandler
  weak_handler USART2_IRQHandler
  weak_handler USART3_IRQHandler
  weak_handler EXTI15_10_IRQHandler
  weak_handler RTCAlarm_IRQHandler
  weak_handler USBWakeUp_IRQHandler
  weak_handler TIM8_BRK_IRQHandler
  weak_handler TIM8_UP_IRQHandler
  weak_handler TIM8_TRG_COM_IRQHandler
  weak_handler TIM8_CC_IRQHandler
  weak_handler ADC3_IRQHandler
  weak_handler FSMC_IRQHandler
  weak_handler SDIO_IRQHandler
  weak_handler TIM5_IRQHandler
  weak_handler SPI3_IRQHandler
  weak_handler UART4_IRQHandler
  weak_handler UART5_IRQHandler
  weak_handler TIM6_IRQHandler
  weak_handler TIM7_IRQHandler
  weak_handler DMA2_Channel1_IRQHandler
  weak_handler DMA2_Channel2_IRQHandler
  weak_handler DMA2_Channel3_IRQHandler
  weak_handler DMA2_Channel4_5_IRQHandler
