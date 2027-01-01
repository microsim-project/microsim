@ Startup for C programs with Puya's HAL: the vector table, .data and .bss.
    .syntax unified
    .cpu cortex-m0plus
    .thumb

    @ A handler that a program does not define stops it.
    .macro handler name
    .weak \name
    .thumb_set \name, unexpected
    .word \name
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
#if defined(PY32F040xB) || defined(PY32F040ExB) || defined(PY32F072xB) || defined(PY32F072ExB)
    handler WWDG_IRQHandler                 @ 0
    handler PVD_IRQHandler
    handler RTC_IRQHandler
    handler FLASH_IRQHandler
    handler RCC_IRQHandler
    handler EXTI0_1_IRQHandler
    handler EXTI2_3_IRQHandler
    handler EXTI4_15_IRQHandler
    handler LCD_IRQHandler                  @ 8
    handler DMA1_Channel1_IRQHandler
    handler DMA1_Channel2_3_IRQHandler
    handler DMA1_Channel4_5_6_7_IRQHandler
    handler ADC_COMP_IRQHandler
    handler TIM1_BRK_UP_TRG_COM_IRQHandler
    handler TIM1_CC_IRQHandler
    handler TIM2_IRQHandler
    handler TIM3_IRQHandler                 @ 16
    handler TIM6_LPTIM1_IRQHandler
    handler TIM7_IRQHandler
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
    handler USART3_4_IRQHandler
#if defined(PY32F072xB) || defined(PY32F072ExB)
    handler CAN_IRQHandler
    handler USB_IRQHandler
#else
    .word 0, 0
#endif
#elif defined(PY32F031x8)
    handler WWDG_IRQHandler                 @ 0
    handler PVD_IRQHandler
    handler RTC_IRQHandler
    handler FLASH_IRQHandler
    handler RCC_IRQHandler
    handler EXTI0_1_IRQHandler
    handler EXTI2_3_IRQHandler
    handler EXTI4_15_IRQHandler
    handler LCD_IRQHandler                  @ 8
    handler DMA1_Channel1_IRQHandler
    handler DMA1_Channel2_3_IRQHandler
    .word 0
    handler ADC_COMP_IRQHandler
    handler TIM1_BRK_UP_TRG_COM_IRQHandler
    handler TIM1_CC_IRQHandler
    handler TIM2_IRQHandler
    .word 0                                 @ 16
    handler LPTIM1_IRQHandler
    .word 0
    handler TIM14_IRQHandler
    .word 0
    handler TIM16_IRQHandler
    handler TIM17_IRQHandler
    handler I2C1_IRQHandler
    handler I2C2_IRQHandler                 @ 24
    handler SPI1_IRQHandler
    handler SPI2_IRQHandler
    handler USART1_IRQHandler
    handler USART2_IRQHandler
    handler USART3_IRQHandler
    handler SQRT_IRQHandler
    handler CORDIC_IRQHandler
#elif defined(PY32L090xC)
    handler WWDG_IRQHandler                 @ 0
    handler PVD_IRQHandler
    handler RTC_TAMP_IRQHandler
    handler FLASH_IRQHandler
    handler RCC_IRQHandler
    handler EXTI0_1_IRQHandler
    handler EXTI2_3_IRQHandler
    handler EXTI4_15_IRQHandler
    handler LCD_IRQHandler                  @ 8
    handler DMA_Channel1_IRQHandler
    handler DMA_Channel2_3_IRQHandler
    handler DMA_Channel4_7_IRQHandler
    handler ADC_COMP_IRQHandler
    handler TIM1_BRK_UP_TRG_COM_IRQHandler
    handler TIM1_CC_IRQHandler
    handler TIM2_IRQHandler
    handler TIM3_IRQHandler                 @ 16
    handler TIM6_DAC_LPTIM1_IRQHandler
    handler TIM7_LPTIM2_IRQHandler
    handler PWM_IRQHandler
    handler TIM15_IRQHandler
    handler TIM16_IRQHandler
    handler TIM17_IRQHandler
    handler I2C1_IRQHandler
    handler I2C2_IRQHandler                 @ 24
    handler SPI1_IRQHandler
    handler SPI2_IRQHandler
    handler USART1_IRQHandler
    handler USART2_IRQHandler
    handler UART1_LPUART1_IRQHandler
    handler UART2_LPUART2_IRQHandler
    .word 0
#elif defined(PY32F032x8)
    handler WWDG_IRQHandler                 @ 0
    handler PVD_IRQHandler
    handler RTC_IRQHandler
    handler FLASH_IRQHandler
    handler RCC_IRQHandler
    handler EXTI0_1_IRQHandler
    handler EXTI2_3_IRQHandler
    handler EXTI4_15_IRQHandler
    handler ADC_IRQHandler                  @ 8
    handler DMA1_Channel1_IRQHandler
    handler DMA1_Channel2_IRQHandler
    handler DMA1_Channel3_IRQHandler
    handler COMP1_2_IRQHandler
    handler TIM1_BRK_UP_TRG_COM_IRQHandler
    handler TIM1_CC_IRQHandler
    .word 0
    handler TIM3_IRQHandler                 @ 16
    handler LPTIM1_IRQHandler
    .word 0
    handler TIM14_IRQHandler
    .word 0
    handler TIM16_IRQHandler
    handler TIM17_IRQHandler
    handler I2C1_EV_IRQHandler
    handler I2C1_ER_IRQHandler              @ 24
    handler SPI1_IRQHandler
    handler SPI2_IRQHandler
    handler USART1_IRQHandler
    handler UART1_IRQHandler
    handler LPUART1_IRQHandler
    .word 0, 0
#else
    handler WWDG_IRQHandler                 @ 0
    handler PVD_IRQHandler
    handler RTC_IRQHandler
    handler FLASH_IRQHandler
    handler RCC_IRQHandler
    handler EXTI0_1_IRQHandler
    handler EXTI2_3_IRQHandler
    handler EXTI4_15_IRQHandler
    .word 0                                 @ 8
    handler DMA1_Channel1_IRQHandler
    handler DMA1_Channel2_3_IRQHandler
    .word 0
    handler ADC_COMP_IRQHandler
    handler TIM1_BRK_UP_TRG_COM_IRQHandler
    handler TIM1_CC_IRQHandler
    .word 0
    handler TIM3_IRQHandler                 @ 16
    handler LPTIM1_IRQHandler
    .word 0
    handler TIM14_IRQHandler
    .word 0
    handler TIM16_IRQHandler
    handler TIM17_IRQHandler
    handler I2C1_IRQHandler
    .word 0                                 @ 24
    handler SPI1_IRQHandler
    handler SPI2_IRQHandler
    handler USART1_IRQHandler
    handler USART2_IRQHandler
    .word 0
    handler LED_IRQHandler
    .word 0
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
