@ Startup for C programs with ST's HAL: the vector table, .data and .bss.
    .syntax unified
    .thumb

    @ A handler that a program does not define stops it.
    .macro handler name
    .weak \name
    .thumb_set \name, unexpected
    .word \name
    .endm

    @ The vectors of `count` interrupts that no program uses.
    .macro others count
    .rept \count
    .word unexpected
    .endr
    .endm

    .section .vectors, "a"
    .word _stack_top
    .word reset
    handler NMI_Handler
    handler HardFault_Handler
    .word 0, 0, 0, 0, 0, 0, 0
    handler SVC_Handler
    .word 0, 0
    handler PendSV_Handler
    handler SysTick_Handler
#if defined(STM32C031xx)
    handler WWDG_IRQHandler                 @ 0
    .word 0
    handler RTC_IRQHandler
    handler FLASH_IRQHandler
    handler RCC_IRQHandler
    handler EXTI0_1_IRQHandler
    handler EXTI2_3_IRQHandler
    handler EXTI4_15_IRQHandler
    .word 0                                 @ 8
    handler DMA1_Channel1_IRQHandler
    handler DMA1_Channel2_3_IRQHandler
    handler DMAMUX1_IRQHandler
    handler ADC1_IRQHandler
    handler TIM1_BRK_UP_TRG_COM_IRQHandler
    handler TIM1_CC_IRQHandler
    .word 0
    handler TIM3_IRQHandler                 @ 16
    .word 0
    .word 0
    handler TIM14_IRQHandler
    .word 0
    handler TIM16_IRQHandler
    handler TIM17_IRQHandler
    handler I2C1_IRQHandler
    .word 0                                 @ 24
    handler SPI1_IRQHandler
    .word 0
    handler USART1_IRQHandler
    handler USART2_IRQHandler
#elif defined(STM32G071xx)
    handler WWDG_IRQHandler                 @ 0
    handler PVD_IRQHandler
    handler RTC_TAMP_IRQHandler
    handler FLASH_IRQHandler
    handler RCC_IRQHandler
    handler EXTI0_1_IRQHandler
    handler EXTI2_3_IRQHandler
    handler EXTI4_15_IRQHandler
    handler UCPD1_2_IRQHandler              @ 8
    handler DMA1_Channel1_IRQHandler
    handler DMA1_Channel2_3_IRQHandler
    handler DMA1_Ch4_7_DMAMUX1_OVR_IRQHandler
    handler ADC1_COMP_IRQHandler
    handler TIM1_BRK_UP_TRG_COM_IRQHandler
    handler TIM1_CC_IRQHandler
    handler TIM2_IRQHandler
    handler TIM3_IRQHandler                 @ 16
    handler TIM6_DAC_LPTIM1_IRQHandler
    handler TIM7_LPTIM2_IRQHandler
    handler TIM14_IRQHandler
    handler TIM15_IRQHandler
    handler TIM16_IRQHandler
    handler TIM17_IRQHandler
    handler I2C1_IRQHandler
    handler I2C2_IRQHandler                 @ 24
    handler SPI1_IRQHandler
    handler SPI2_IRQHandler
    handler USART1_IRQHandler
    handler USART2_IRQHandler
    handler USART3_4_LPUART1_IRQHandler
    handler CEC_IRQHandler
#elif defined(STM32U5)
    others 2
    handler RTC_IRQHandler                  @ 2
    others 8
    handler EXTI0_IRQHandler                @ 11
    others 2
    handler EXTI3_IRQHandler                @ 14
    others 8
    handler EXTI12_IRQHandler               @ 23
    others 6
    handler GPDMA1_Channel1_IRQHandler      @ 30
    handler GPDMA1_Channel2_IRQHandler
    others 23
    handler I2C1_EV_IRQHandler              @ 55
    handler I2C1_ER_IRQHandler
    others 2
    handler SPI1_IRQHandler                 @ 59
    others 1
    handler USART1_IRQHandler               @ 61
    others 8
    handler TIM16_IRQHandler                @ 70
    handler TIM17_IRQHandler
    others 1
#if defined(STM32U545xx)
    handler USB_IRQHandler                  @ 73
#elif defined(STM32U5A5xx) || defined(STM32U5A9xx)
    handler OTG_HS_IRQHandler               @ 73
#else
    handler OTG_FS_IRQHandler               @ 73
#endif
    others 1
    handler FMC_IRQHandler                  @ 75
    others 2
    handler SDMMC1_IRQHandler               @ 78
    others 11
    handler SAI1_IRQHandler                 @ 90
    others 11
    handler MDF1_FLT0_IRQHandler            @ 102
    others 9
    handler ADF1_IRQHandler                 @ 112
    others 5
    handler DMA2D_IRQHandler                @ 118
    handler DCMI_PSSI_IRQHandler
    others 6
#if defined(STM32U5A5xx) || defined(STM32U5A9xx)
    handler USART6_IRQHandler               @ 126
    handler I2C5_ER_IRQHandler
    handler I2C5_EV_IRQHandler
    others 2
#endif
#if defined(STM32U5A9xx)
    others 4
    handler LTDC_IRQHandler                 @ 135
    handler LTDC_ER_IRQHandler
#endif
#endif

    .text
    .thumb_func
    .global reset
reset:
    ldr r0, =_data
    ldr r1, =_data_end
    ldr r2, =_data_image
    b 2f
1:  ldmia r2!, {r3}
    stmia r0!, {r3}
2:  cmp r0, r1
    blo 1b
    ldr r1, =_bss_end
    movs r3, #0
    b 4f
3:  stmia r0!, {r3}
4:  cmp r0, r1
    blo 3b
    bl SystemInit
    bl main
    .thumb_func
unexpected:
    b unexpected
