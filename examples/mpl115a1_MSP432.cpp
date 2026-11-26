// Read the MPL115A1 raw pressure ADC once per second into P_ADC for debugger inspection.
// Wire active-low chip select to P4.6 and keep the sensor's SHDN input high.
#include <stdint.h>
#include "MSP432SPI.h"

template <typename spiPtr>
class MPL115A1 {
public:
    // Bind the SPI transport, chip-select descriptor, and board delay function.
    MPL115A1(spiPtr p_spi_, int* p_slave_select_, void (*delay_ms_)(uint32_t))
        : p_spi(p_spi_), p_slave_select(p_slave_select_), delay_ms(delay_ms_) {}

    // Start a conversion, then read and combine the two pressure ADC register bytes.
    uint16_t readPadc() {
        constexpr uint8_t read_Padc_MSB = 0x80;
        constexpr uint8_t read_Padc_LSB = 0x82;
        constexpr uint8_t start_conversions = 0x24;

        uint8_t start[] = {start_conversions, 0x00, 0x00};
        p_spi->spiWrite(p_slave_select, start, sizeof(start));
        delay_ms(10);  // Allow the conversion to finish before reading the registers.

        uint8_t tx_msg[] = {read_Padc_MSB, read_Padc_LSB};
        uint8_t rx_msg[2] = {};
        p_spi->spiAlternate(p_slave_select, tx_msg, rx_msg, sizeof(rx_msg));

        // The 10-bit result uses all of the first byte and the top two bits of the second.
        return (rx_msg[0] << 2) | (rx_msg[1] >> 6);
    }

private:
    spiPtr p_spi;
    int* p_slave_select;
    void (*delay_ms)(uint32_t);
};

// Configure the MSP432 bus and its {port, pin mask} chip select.
int slave_select[] = {GPIO_PORT_P4, GPIO_PIN6};
using SpiBus = MSP432SPI;
SpiBus spi0(EUSCI_B0_BASE);
constexpr uint32_t clock_hz = 12000000;

const eUSCI_SPI_MasterConfig spi0_config = {
    EUSCI_SPI_CLOCKSOURCE_SMCLK,
    clock_hz,
    300000,
    EUSCI_SPI_MSB_FIRST,
    EUSCI_SPI_PHASE_DATA_CAPTURED_ONFIRST_CHANGED_ON_NEXT,
    EUSCI_SPI_CLOCKPOLARITY_INACTIVITY_LOW,
    EUSCI_SPI_3PIN
};

// Set up eUSCI_B0 on P1.5 (SCLK), P1.6 (MOSI), and P1.7 (MISO).
bool setupSpi() {
    MAP_WDT_A_holdTimer();
    MAP_CS_setDCOCenteredFrequency(CS_DCO_FREQUENCY_12);
    MAP_CS_initClockSignal(CS_MCLK, CS_DCOCLK_SELECT, CS_CLOCK_DIVIDER_1);
    MAP_CS_initClockSignal(CS_SMCLK, CS_DCOCLK_SELECT, CS_CLOCK_DIVIDER_1);

    spi0.initOutputPin(slave_select);
    MAP_GPIO_setAsPeripheralModuleFunctionOutputPin(GPIO_PORT_P1, GPIO_PIN5 | GPIO_PIN6,
                                                   GPIO_PRIMARY_MODULE_FUNCTION);
    MAP_GPIO_setAsPeripheralModuleFunctionInputPin(GPIO_PORT_P1, GPIO_PIN7,
                                                  GPIO_PRIMARY_MODULE_FUNCTION);
    return spi0.begin(&spi0_config);
}


// Wait for the requested number of SysTick periods at 1 kHz.
void delayMs(uint32_t delay_ms) {
    SysTick->VAL = 0;  // Restart the current period and clear any previous wrap.
    for (uint32_t ii = 0; ii < delay_ms; ii++) {
        while (!(SysTick->CTRL & SysTick_CTRL_COUNTFLAG_Msk)) {}
    }
}

MPL115A1<SpiBus*> sensor(&spi0, slave_select, delayMs);
volatile uint16_t P_ADC = 0;

// Set up SPI and a polling delay, then sample the raw pressure ADC.
int main() {
    if (!setupSpi()) {
        while (true) {}
    }

    SysTick->LOAD = (clock_hz / 1000) - 1;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_ENABLE_Msk;

    while (true) {
        P_ADC = sensor.readPadc();
        delayMs(990);  // The conversion delay accounts for the other 10 ms.
    }
}
