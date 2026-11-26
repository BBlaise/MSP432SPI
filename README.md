# MSP432SPI

MSP432SPI is a header-only C++ SPI master adapter for the MSP432. It mirrors the transaction methods in [TeensySPI](https://github.com/BBlaise/TeensySPI), so a templated IC driver can use the same register commands and transaction logic on either MCU. The application passes a pointer to the board's SPI adapter and supplies the board-specific pin configuration.

## Install

Add `src/` to the C++ include path of an MSP432 project with TI DriverLib and the MSP432 device headers. Include `MSP432SPI.h`.

## Usage

Configure the MSP432 clock and SPI pin mux, initialize the chip-select GPIO with `initOutputPin()`, and call `begin()` with an `eUSCI_SPI_MasterConfig`. The examples use eUSCI_B0 with SCLK on P1.5, MOSI on P1.6, MISO on P1.7, and active-low chip select on P4.6.

After successful initialization, pass the bus pointer and chip-select descriptor to the IC driver, as in `LS7366R<MSP432SPI*> counter(&spi0, slave_select);`. The MSP432 descriptor contains the GPIO port and pin mask.

## Examples

Build each example as a separate program. Each file includes its own IC commands and minimal driver logic.

- [LS7366R mode registers](examples/ls7366r_MSP432SPI.cpp) — Configures the quadrature counter and reads back `MDR0_readback` (`0x03`) and `MDR1_readback` (`0x02`) in the debugger. Supply a 3 MHz clock to `FCKI`.
- [MPL115A1 raw pressure ADC](examples/mpl115a1_MSP432SPI.cpp) — Starts a conversion and updates `P_ADC` about once per second. Keep `SHDN` high.
