#include "msp.h"
#include "driverlib.h"

#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>

#include <SPIMSP.h>
#include <MPL115A1.h>

// Function Prototypes
void setCoefficients(void);
float readMPL115A1(void);
void delay(int n);

// Timer A0 Configuration
const Timer_A_UpModeConfig upConfig0 =
{
    TIMER_A_CLOCKSOURCE_ACLK,               // ACLK frequency =  32 kHz
    TIMER_A_CLOCKSOURCE_DIVIDER_1,          // 32 kHz / 1 = 32 kHz
    32000,                                  // 32000 * 1 / 32,000 Hz = 1 s (1 Hz) period
    TIMER_A_TAIE_INTERRUPT_DISABLE,         // Disable timer interrupt
    TIMER_A_CCIE_CCR0_INTERRUPT_ENABLE ,    // Enable CCR0 interrupt
    TIMER_A_DO_CLEAR                        // Clear value
};

/*
const Timer_A_UpModeConfig upConfig0 =
{
    TIMER_A_CLOCKSOURCE_SMCLK,              // SMCLK frequency = 3 MHz
    TIMER_A_CLOCKSOURCE_DIVIDER_40,         // 3 MHz/ 40 = 75 kHz
    37500,                                  // 37500 * 1 / 75,000 Hz = 0.5 s (2 Hz) period
    TIMER_A_TAIE_INTERRUPT_DISABLE,         // Disable timer interrupt
    TIMER_A_CCIE_CCR0_INTERRUPT_ENABLE ,    // Enable CCR0 interrupt
    TIMER_A_DO_CLEAR                        // Clear value
};
*/

// LS7366R SPI Configuration
const eUSCI_SPI_MasterConfig spiB1Config =
{
        EUSCI_B_SPI_CLOCKSOURCE_SMCLK,             // SMCLK Clock Source
        12000000,                                  // SMCLK = 3 MHz
        3000000,                                   // SPICLK = 3 MHz
        EUSCI_B_SPI_MSB_FIRST,                     // MSB First
        EUSCI_A_SPI_PHASE_DATA_CHANGED_ONFIRST_CAPTURED_ON_NEXT,        // for MPL115A1
        EUSCI_B_SPI_CLOCKPOLARITY_INACTIVITY_HIGH,  // High polarity
};

// Global Variables
SPIMSP SPIB1(EUSCI_B1_BASE, &spiB1Config, spi_master);
static MPL115A1 ForceSensor;

volatile float P = 0;
volatile float T = 0;
volatile uint16_t p_adc = 0;
static uint8_t buffer[4];

int main(void){
	MAP_WDT_A_holdTimer();
	MAP_Interrupt_disableMaster();

    MAP_CS_setDCOFrequency(24.0E+6); // DCO = 24 MHz
    MAP_CS_initClockSignal(CS_SMCLK, CS_DCOCLK_SELECT, CS_CLOCK_DIVIDER_2); // SMCLK = 3 MHz
    MAP_CS_initClockSignal(CS_ACLK, CS_REFOCLK_SELECT, CS_CLOCK_DIVIDER_1);    //ACLK = REFO = 32Khz
    MAP_CS_initClockSignal(CS_HSMCLK, CS_DCOCLK_SELECT, CS_CLOCK_DIVIDER_4); // HSMCLK = 6 MHz
    MAP_GPIO_setAsPeripheralModuleFunctionOutputPin(GPIO_PORT_P4, GPIO_PIN4, GPIO_PRIMARY_MODULE_FUNCTION);

    MAP_Timer_A_configureUpMode(TIMER_A0_BASE, &upConfig0);
    MAP_Interrupt_enableInterrupt(INT_TA0_0);

    int ss[2] = {GPIO_PORT_P1, GPIO_PIN6};

    SPIB1.initSlave(ss);
    //SPIB1.testSPI();

    // MPL115A1 Initialization
    ForceSensor.setSlave(ss);

    // Read Coefficients
    setCoefficients();

    //printf("%i\t %i\t %i\t %i\n", ForceSensor.geta0(), ForceSensor.getb1(), ForceSensor.getb2(), ForceSensor.getc12());

	MAP_Interrupt_enableSleepOnIsrExit();
    MAP_Interrupt_enableMaster();
    MAP_Timer_A_startCounter(TIMER_A0_BASE, TIMER_A_UP_MODE);
	while(1){}
}

extern "C" void TA0_0_IRQHandler(void){
    MAP_Timer_A_clearCaptureCompareInterrupt(TIMER_A0_BASE, TIMER_A_CAPTURECOMPARE_REGISTER_0);
    //puts("TA0 ISR \n\r");

    T = ForceSensor.Tadc;
    p_adc = ForceSensor.Padc;
    P = readMPL115A1();
}

float readMPL115A1(void){
    //puts("reading MPL115A1");
    //P = 0;
    uint8_t start[] = {start_conversions};
    SPIB1.write(ForceSensor.ss, start, 1);
    delay(100);

    uint8_t msg1[] = {
        read_Padc_MSB,
        read_Padc_LSB,
        read_Tadc_MSB,
        read_Tadc_LSB
    };
    SPIB1.exchange(ForceSensor.ss, msg1, buffer, 2);
    SPIB1.exchange(ForceSensor.ss, msg1, buffer, 4);
    ForceSensor.Padc = ForceSensor.readPadc(buffer[0], buffer[1]);
    //ForceSensor.Tadc = ForceSensor.readTadc(buffer[2], buffer[3]);

    /*
    delay(100);
    uint8_t msg2[] = {
        read_Tadc_MSB,
        read_Tadc_LSB
    };
    SPIB1.exchange(ForceSensor.ss, msg2, buffer, 2);
    ForceSensor.temperature = buffer[0] << 8 | buffer[1];
    */

    //ForceSensor.Padc = ForceSensor.readPadc(0x67, 0xC0);
    //ForceSensor.Tadc = ForceSensor.readTadc(0x80, 0x40);

    return ForceSensor.readPressure();
}

void setCoefficients(void){
    uint8_t msg[8] = {
        read_a0_MSB,
        read_a0_LSB,
        read_b1_MSB,
        read_b1_LSB,
        read_b2_MSB,
        read_b2_LSB,
        read_c12_LSB,
        read_c12_MSB
    };
    uint8_t buffer[8];

    SPIB1.exchange(ForceSensor.ss, msg, buffer, 8);

    //ForceSensor.seta0(buffer[0] << 8, buffer[1]);
    //ForceSensor.setb1(buffer[2], buffer[3]);
    //ForceSensor.setb2(buffer[4], buffer[5]);
    //ForceSensor.setc12(buffer[6], buffer[7]);

    ForceSensor.seta0(0x41, 0xDF);
    ForceSensor.setb1(0xB0, 0x28);
    ForceSensor.setb2(0xBE, 0xAD);
    ForceSensor.setc12(0x38, 0xCC);
}

void delay(int n){
    // ** figure out speed of CPU clock to make this accurate in ms
    //float ms = 0.001;           // 1 ms
    int i = 0;
    int j = 0;

    for (j = 0;j < n;j++) {
        for (i = 250; i > 0; i--);
    }
}
