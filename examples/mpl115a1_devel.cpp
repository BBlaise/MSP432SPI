#include "msp.h"
#include "driverlib.h"

#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <math.h>

#include <Timer.h>
#include <UARTMSP.h>
#include <SPIMSP.h>
#include <MPL115A1.h>

// Timer A Configuration
const Timer_A_UpModeConfig upConfig0 =
{
    TIMER_A_CLOCKSOURCE_ACLK,               // ACLK frequency =  32 kHz
    TIMER_A_CLOCKSOURCE_DIVIDER_1,          // 32 kHz / 1 = 32 kHz
    32768,                                  // 32000 * 1 / 32,000 Hz = 1 s (1 Hz) period
    TIMER_A_TAIE_INTERRUPT_DISABLE,         // Disable timer interrupt
    TIMER_A_CCIE_CCR0_INTERRUPT_ENABLE ,    // Enable CCR0 interrupt
    TIMER_A_DO_CLEAR                        // Clear value
};

// Configure UART A0 for 115200 baud with SMCLK = 3 MHz
const eUSCI_UART_Config uartA0Config =
{
    EUSCI_A_UART_CLOCKSOURCE_SMCLK,                     // selectClockSource
    1,                                                 // clockPrescalar
    10,                                                  // firstModReg
    1,                                                 // secondModReg
    EUSCI_A_UART_NO_PARITY,                             // no parity
    EUSCI_A_UART_LSB_FIRST,                             // LSB first
    EUSCI_A_UART_ONE_STOP_BIT,                          // One stop bit
    EUSCI_A_UART_MODE,                                  // UART mode
    EUSCI_A_UART_OVERSAMPLING_BAUDRATE_GENERATION       // Oversampling
};

// SPIB2 Configuration
const eUSCI_SPI_MasterConfig spiB2Config =
{
        EUSCI_B_SPI_CLOCKSOURCE_SMCLK,             // SMCLK Clock Source
        3000000,                                  // SMCLK = 3 MHz
        3000000,                                   // SPICLK = 3 MHz
        EUSCI_B_SPI_MSB_FIRST,                     // MSB First
        EUSCI_A_SPI_PHASE_DATA_CHANGED_ONFIRST_CAPTURED_ON_NEXT,        // for MPL115A1
        EUSCI_B_SPI_CLOCKPOLARITY_INACTIVITY_HIGH,  // High polarity
};

// Global Variables
Timer TA0(TIMER_A0_BASE, TIMER_A_UP_MODE, &upConfig0);
UARTMSP UARTA0(EUSCI_A0_BASE, &uartA0Config);
SPIMSP SPIB2(EUSCI_B2_BASE, &spiB2Config, spi_master);
MPL115A1 force_sensor(SPIB2);

uint16_t Padc;
char Padc_s[10];

int main(void){
	MAP_WDT_A_holdTimer();
	MAP_FPU_enableModule();
	MAP_Interrupt_disableMaster();

    MAP_CS_setDCOFrequency(24.0E+6); // DCO = 24 MHz
    MAP_CS_initClockSignal(CS_SMCLK, CS_DCOCLK_SELECT, CS_CLOCK_DIVIDER_8); // SMCLK = 3 MHz
    MAP_CS_initClockSignal(CS_ACLK, CS_REFOCLK_SELECT, CS_CLOCK_DIVIDER_1);    //ACLK = REFO = 32Khz

    UARTA0.setDelimeter(tab);

    //MPL115A1 Configuration
    int ss[2] = {GPIO_PORT_P1, GPIO_PIN6};
    SPIB2.initSlave(ss);
    force_sensor.ss = ss;
    int shdn[2] = {GPIO_PORT_P3, GPIO_PIN2};
    force_sensor.initSHDN(shdn);
    force_sensor.enable();

	MAP_Interrupt_enableSleepOnIsrExit();
    MAP_Interrupt_enableMaster();

    // Start Timer
    TA0.start();

    while(1){MAP_PCM_gotoLPM0();}
    //while(1){}
}

extern "C" void TA0_0_IRQHandler(void){
    MAP_Timer_A_clearCaptureCompareInterrupt(TIMER_A0_BASE, TIMER_A_CAPTURECOMPARE_REGISTER_0);
    //puts("TA0 ISR \n\r");

    Padc = force_sensor.readPadc();
    sprintf(Padc_s, "%3.0f", (float)Padc);
    UARTA0.write(Padc_s);
}
