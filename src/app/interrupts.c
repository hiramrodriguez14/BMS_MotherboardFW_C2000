#include "board.h"
#include "c2000_freertos.h"
#include "FreeRTOS.h"

__interrupt void INT_BQ_NFAULT_XINT_ISR(void)
{
    // TODO: Handle BQ79600 fault condition
    Interrupt_clearACKGroup(INTERRUPT_ACK_GROUP1);
}

__interrupt void INT_SD_CARD_DET_XINT_ISR(void)
{
    // TODO: Handle SD card detection
    Interrupt_clearACKGroup(INTERRUPT_ACK_GROUP1);
}

__interrupt void INT_EV1_CAN_0_ISR(void)
{
    // TODO: Handle CAN interrupt line 0
    Interrupt_clearACKGroup(INTERRUPT_ACK_GROUP9);
}

__interrupt void INT_EV1_CAN_1_ISR(void)
{
    // TODO: Handle CAN interrupt line 1
    Interrupt_clearACKGroup(INTERRUPT_ACK_GROUP9);
}


// Timer1 ISR - Gives semaphore for RED task
//
__interrupt void timer1_ISR( void )
{
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;

    xSemaphoreGiveFromISR( binarySem1Handle, &xHigherPriorityTaskWoken );

    portYIELD_FROM_ISR( xHigherPriorityTaskWoken );
}

