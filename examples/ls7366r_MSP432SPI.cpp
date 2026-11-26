// Configure an LS7366R quadrature counter and read back MDR0 and MDR1.
// Wire active-low chip select to P4.6 and supply a 3 MHz clock to FCKI.
// Inspect MDR0_readback and MDR1_readback in the debugger (expected 0x03 and 0x02).
#include <stdint.h>
#include "MSP432SPI.h"

struct ls7366r_options {
    uint8_t write_MDR0 = 0x88;
    uint8_t read_MDR0 = 0x48;
    uint8_t write_MDR1 = 0x90;
    uint8_t read_MDR1 = 0x50;
    uint8_t four_count = 0b11;
    uint8_t free_running = 0b00;
    uint8_t two_byte = 0b10;
};

const ls7366r_options ls7366r{};

template <typename spi_ptr>
class LS7366R {
public:
    // Bind the SPI transport and its chip-select descriptor.
    LS7366R(spi_ptr p_spi_, int* slave_select_)
        : p_spi(p_spi_), slave_select(slave_select_) {}

    // Set the quadrature mode and counting mode.
    void writeMDR0(uint8_t quad_counts, uint8_t count_mode) {
        // Bits 3:2 contain the count mode and bits 1:0 contain the quadrature mode.
        const uint8_t MDR0 = (count_mode << 2) | quad_counts;
        uint8_t tx_bytes[2] = {ls7366r.write_MDR0, MDR0};
        p_spi->spiWrite(slave_select, tx_bytes, 2);
    }

    // Set the counter width and whether counting is enabled.
    void writeMDR1(uint8_t CNTR_len, bool counting_en) {
        const uint8_t MDR1 = CNTR_len | (counting_en ? 0x00 : 0x04);  // Bit 2 disables counting.
        uint8_t tx_bytes[2] = {ls7366r.write_MDR1, MDR1};
        p_spi->spiWrite(slave_select, tx_bytes, 2);
    }

    // Read the quadrature and counting mode register.
    uint8_t readMDR0() {
        return readMDR(ls7366r.read_MDR0);
    }

    // Read the counter width and enable register.
    uint8_t readMDR1() {
        return readMDR(ls7366r.read_MDR1);
    }

private:
    spi_ptr p_spi;
    int* slave_select;

    // Send a read opcode and clock out the register byte under the same chip select.
    uint8_t readMDR(uint8_t read_cmd) {
        uint8_t tx_bytes[1] = {read_cmd};
        uint8_t rx_bytes[1] = {};
        p_spi->spiWriteThenRead(slave_select, tx_bytes, 1, rx_bytes, 1);
        return rx_bytes[0];
    }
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
    EUSCI_SPI_PHASE_DATA_CHANGED_ONFIRST_CAPTURED_ON_NEXT,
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

LS7366R<SpiBus*> counter(&spi0, slave_select);
volatile uint8_t MDR0_readback = 0;
volatile uint8_t MDR1_readback = 0;

// Configure the counter and capture the two mode registers.
int main() {
    if (!setupSpi()) {
        while (true) {}
    }

    counter.writeMDR0(ls7366r.four_count, ls7366r.free_running);
    counter.writeMDR1(ls7366r.two_byte, true);
    MDR0_readback = counter.readMDR0();
    MDR1_readback = counter.readMDR1();

    while (true) {}
}
