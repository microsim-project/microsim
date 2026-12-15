@ Startup for C programs on the STM32C031: the vector table, copying
@ .data, clearing .bss, calling main. Handlers a program does not define
@ go to default_handler, a branch to itself.
    .syntax unified
    .cpu cortex-m0plus
    .thumb

    .section .vectors, "a"
    .word _stack_top
    .word reset
    .word NMI_Handler
    .word HardFault_Handler
    .rept 7
    .word 0
    .endr
    .word SVC_Handler
    .word 0, 0
    .word PendSV_Handler
    .word SysTick_Handler
    @ IRQ 0 to 31, RM0490 rev 6 table 56.
    .word WWDG_IRQHandler
    .word default_handler  @ IRQ 1: nothing on the C031
    .word RTC_IRQHandler
    .word FLASH_IRQHandler
    .word RCC_IRQHandler
    .word EXTI0_1_IRQHandler
    .word EXTI2_3_IRQHandler
    .word EXTI4_15_IRQHandler
    .word default_handler  @ IRQ 8: nothing on the C031
    .word DMA1_Channel1_IRQHandler
    .word DMA1_Channel2_3_IRQHandler
    .word DMA1_Channel4_5_IRQHandler
    .word ADC_IRQHandler
    .word TIM1_BRK_UP_TRG_COM_IRQHandler
    .word TIM1_CC_IRQHandler
    .word default_handler  @ IRQ 15: nothing on the C031
    .word TIM3_IRQHandler
    .word default_handler  @ IRQ 17: nothing on the C031
    .word default_handler  @ IRQ 18: nothing on the C031
    .word TIM14_IRQHandler
    .word default_handler  @ IRQ 20: nothing on the C031
    .word TIM16_IRQHandler
    .word TIM17_IRQHandler
    .word I2C1_IRQHandler
    .word default_handler  @ IRQ 24: nothing on the C031
    .word SPI1_IRQHandler
    .word default_handler  @ IRQ 26: nothing on the C031
    .word USART1_IRQHandler
    .word USART2_IRQHandler
    .word default_handler  @ IRQ 29: nothing on the C031
    .word default_handler  @ IRQ 30: nothing on the C031
    .word default_handler  @ IRQ 31: nothing on the C031

    .macro handler name
    .weak \name
    .thumb_set \name, default_handler
    .endm
    handler NMI_Handler
    handler HardFault_Handler
    handler SVC_Handler
    handler PendSV_Handler
    handler SysTick_Handler
    handler WWDG_IRQHandler
    handler RTC_IRQHandler
    handler FLASH_IRQHandler
    handler RCC_IRQHandler
    handler EXTI0_1_IRQHandler
    handler EXTI2_3_IRQHandler
    handler EXTI4_15_IRQHandler
    handler DMA1_Channel1_IRQHandler
    handler DMA1_Channel2_3_IRQHandler
    handler DMA1_Channel4_5_IRQHandler
    handler ADC_IRQHandler
    handler TIM1_BRK_UP_TRG_COM_IRQHandler
    handler TIM1_CC_IRQHandler
    handler TIM3_IRQHandler
    handler TIM14_IRQHandler
    handler TIM16_IRQHandler
    handler TIM17_IRQHandler
    handler I2C1_IRQHandler
    handler SPI1_IRQHandler
    handler USART1_IRQHandler
    handler USART2_IRQHandler

    .text
    .thumb_func
    .global reset
reset:
    ldr r0, =_data_start
    ldr r1, =_data_end
    ldr r2, =_data_load
1:  cmp r0, r1
    bhs 2f
    ldr r3, [r2]
    str r3, [r0]
    adds r0, #4
    adds r2, #4
    b 1b
2:  ldr r0, =_bss_start
    ldr r1, =_bss_end
    movs r2, #0
3:  cmp r0, r1
    bhs 4f
    str r2, [r0]
    adds r0, #4
    b 3b
4:  bl main
done:
    b done

    .thumb_func
default_handler:
    b default_handler
