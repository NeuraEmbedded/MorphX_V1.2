/*
 * bootloader.c
 *
 *  Created on: Feb 12, 2025
 *      Author: Sugam Patel
 */

#include "FreeRTOS.h"
#include "task.h"
#include "stm32h7xx.h"
#include "bootloader.h"

#define BOOT_ADDR	0x1FF09800	// my MCU boot code base address
#define	MCU_IRQS	160u	// no. of NVIC IRQ inputs

extern volatile uint32_t magic_variable;

struct boot_vectable_ {
    uint32_t Initial_SP;
    void (*Reset_Handler)(void);
};

#define BOOTVTAB	((struct boot_vectable_ *)BOOT_ADDR)

void JumpToBootloader(void)
{


  magic_variable = 0;
  void (*SysMemBootJump)(void);

  /* Set the address of the entry point to bootloader */
     volatile uint32_t BootAddr = 0x1FF09800;

  /* Disable all interrupts */
     __disable_irq();

  /* Disable Systick timer */
     SysTick->CTRL = 0;
     SysTick->LOAD = 0;
     SysTick->VAL = 0;

  /* Set the clock to the default state */
     HAL_RCC_DeInit();

  /* Clear Interrupt Enable Register & Interrupt Pending Register */
     uint8_t cnt = (sizeof(NVIC->ICER) / sizeof(*NVIC->ICER));
       for (int i = 0; i < cnt; i++)
       {
         NVIC->ICER[i] = 0xFFFFFFFF;
         NVIC->ICPR[i] = 0xFFFFFFFF;
       }

  /* Re-enable all interrupts */
     __enable_irq();

  /* Set up the jump to booloader address + 4 */
     SysMemBootJump = (void (*)(void)) (*((uint32_t *) ((BootAddr + 4))));

  /* Set the main stack pointer to the bootloader stack */
     __set_MSP(*(uint32_t *)BootAddr);

  /* Call the function to jump to bootloader location */
     SysMemBootJump();

  /* Jump is done successfully */
     while (1)
     {
      /* Code should never reach this loop */
     }
}
