// MSP432 SPI master adapter for IC drivers that take a pointer to an SPI object.
#ifndef MSP432SPI_H_
#define MSP432SPI_H_

#include <stdint.h>

#include "msp.h"
#include "driverlib.h"

class MSP432SPI {
public:
	MSP432SPI(uint32_t base_);
	bool begin(const eUSCI_SPI_MasterConfig* p_config);
	void initOutputPin(int* p_pin);

	void pinHigh(int* p_pin);
	void pinLow(int* p_pin);
	void spiWriteRegister(int* slave_select, uint8_t address, uint8_t tx_byte);
	void spiWriteRegister(int* slave_select, uint8_t address, uint16_t tx_bytes);
	void spiWriteRegister(int* slave_select, uint16_t address, uint16_t tx_bytes);
	void spiWriteRegister(int* slave_select, uint8_t address, uint8_t* tx_bytes, int n_tx_bytes);
	void spiWriteRegister(int* slave_select, uint16_t address, uint8_t* tx_bytes, int n_tx_bytes);
	uint8_t spiReadRegister(int* slave_select, uint8_t address);
	void spiReadRegister(int* slave_select, uint8_t address, uint8_t* rx_bytes, int n_rx_bytes);
	void spiWrite(int* slave_select, uint8_t tx_byte);
	void spiWrite(int* slave_select, uint8_t* tx_bytes, int n_bytes);
	uint8_t spiRead(int* slave_select);
	void spiRead(int* slave_select, uint8_t* rx_bytes, int n_bytes);
	void spiExchange(int* slave_select, uint8_t* tx_bytes, uint8_t* rx_bytes, int n_bytes);
	void spiAlternate(int* slave_select, uint8_t* tx_bytes, uint8_t* rx_bytes, int n_bytes);
	void spiWriteThenRead(int* slave_select, uint8_t* tx_bytes, int n_tx_bytes, uint8_t* rx_bytes, int n_rx_bytes);

private:
	uint32_t base;
	bool msb_first;

	uint8_t transfer(uint8_t tx_byte);
	void transfer16(uint16_t tx_bytes);
};

// Store the eUSCI module base. The caller initializes clocks and pin muxing.
inline MSP432SPI::MSP432SPI(uint32_t base_) : base(base_), msb_first(true){}

// Configure and enable the eUSCI as an SPI master with GPIO chip select.
inline bool MSP432SPI::begin(const eUSCI_SPI_MasterConfig* p_config){
	// Require software chip select and a clock divider that fits the 16-bit register.
	if(p_config == nullptr || p_config->spiMode != EUSCI_SPI_3PIN ||
		p_config->desiredSpiClock == 0 ||
		p_config->clockSourceFrequency < p_config->desiredSpiClock ||
		p_config->clockSourceFrequency / p_config->desiredSpiClock > UINT16_MAX){
		return false;
	}

	if(!MAP_SPI_initMaster(base, p_config)){
		return false;
	}

	msb_first = (p_config->msbFirst == EUSCI_SPI_MSB_FIRST);
	// Transfers poll the hardware flags, so leave their interrupt sources disabled.
	MAP_SPI_disableInterrupt(base, EUSCI_SPI_TRANSMIT_INTERRUPT | EUSCI_SPI_RECEIVE_INTERRUPT);
	MAP_SPI_enableModule(base);
	return true;
}

// Initialize a GPIO output, such as chip select, with its idle level high.
inline void MSP432SPI::initOutputPin(int* p_pin){
	// Set the output latch before enabling output to keep chip select idle high.
	pinHigh(p_pin);
	MAP_GPIO_setAsOutputPin(p_pin[0], p_pin[1]);
}

// Drive the GPIO described by {port, pin mask} high.
inline void MSP432SPI::pinHigh(int* p_pin){
	MAP_GPIO_setOutputHighOnPin(p_pin[0], p_pin[1]);
}

// Drive the GPIO described by {port, pin mask} low.
inline void MSP432SPI::pinLow(int* p_pin){
	MAP_GPIO_setOutputLowOnPin(p_pin[0], p_pin[1]);
}

// Exchange one byte and leave the receive buffer empty for the next transfer.
inline uint8_t MSP432SPI::transfer(uint8_t tx_byte){
	// Wait for room in the transmit buffer before writing the next byte.
	while(!(MAP_SPI_getInterruptStatus(base, EUSCI_SPI_TRANSMIT_INTERRUPT))){}
	MAP_SPI_transmitData(base, tx_byte);
	while(!(MAP_SPI_getInterruptStatus(base, EUSCI_SPI_RECEIVE_INTERRUPT))){}
	// Read every response to clear the receive flag, even for a write-only operation.
	uint8_t rx_byte = MAP_SPI_receiveData(base);
	// Wait for the last clock edge before the caller can release chip select.
	while(MAP_SPI_isBusy(base)){}
	return rx_byte;
}

// Send a 16-bit value as two bytes in the order selected for the eUSCI.
inline void MSP432SPI::transfer16(uint16_t tx_bytes){
	uint8_t high_byte = static_cast<uint8_t>(tx_bytes >> 8);
	uint8_t low_byte = static_cast<uint8_t>(tx_bytes);
	if(msb_first){
		transfer(high_byte);
		transfer(low_byte);
	}else{
		transfer(low_byte);
		transfer(high_byte);
	}
}

// Transfer 1 byte of data to a 1 byte address
inline void MSP432SPI::spiWriteRegister(int* slave_select, uint8_t address, uint8_t tx_byte){
	pinLow(slave_select);

	transfer(address);
	transfer(tx_byte);

	pinHigh(slave_select);
}

// Transfer 2 bytes of data to a 1 byte address
inline void MSP432SPI::spiWriteRegister(int* slave_select, uint8_t address, uint16_t tx_bytes){
	pinLow(slave_select);

	transfer(address);
	transfer16(tx_bytes);

	pinHigh(slave_select);
}

// Transfer 2 bytes of data to a 2 byte address
inline void MSP432SPI::spiWriteRegister(int* slave_select, uint16_t address, uint16_t tx_bytes){
	pinLow(slave_select);

	transfer16(address);
	transfer16(tx_bytes);

	pinHigh(slave_select);
}

// Transfer n bytes of data to a 1 byte address
inline void MSP432SPI::spiWriteRegister(int* slave_select, uint8_t address, uint8_t* tx_bytes, int n_tx_bytes){
	pinLow(slave_select);

	transfer(address);
	for(int ii = 0; ii < n_tx_bytes; ii++){
		transfer(tx_bytes[ii]);
	}

	pinHigh(slave_select);
}

// Transfer n bytes of data to a 2 byte address
inline void MSP432SPI::spiWriteRegister(int* slave_select, uint16_t address, uint8_t* tx_bytes, int n_tx_bytes){
	pinLow(slave_select);

	transfer16(address);
	for(int ii = 0; ii < n_tx_bytes; ii++){
		transfer(tx_bytes[ii]);
	}

	pinHigh(slave_select);
}

// Send an 8-bit register address and clock in one byte.
inline uint8_t MSP432SPI::spiReadRegister(int* slave_select, uint8_t address){
	uint8_t blank_tx = 0x00;  // SPI needs a transmitted byte to clock in a received byte.
	pinLow(slave_select);

	transfer(address);
	uint8_t rx_byte = transfer(blank_tx);

	pinHigh(slave_select);
	return rx_byte;
}

// Send an 8-bit register address and clock in a buffer under the same chip select.
inline void MSP432SPI::spiReadRegister(int* slave_select, uint8_t address, uint8_t* rx_bytes, int n_rx_bytes){
	uint8_t blank_tx = 0x00;  // SPI needs a transmitted byte to clock in a received byte.
	pinLow(slave_select);

	transfer(address);
	for(int ii = 0; ii < n_rx_bytes; ii++){
		rx_bytes[ii] = transfer(blank_tx);
	}
	pinHigh(slave_select);
}

// Send a single byte under one chip-select assertion.
inline void MSP432SPI::spiWrite(int* slave_select, uint8_t tx_byte){
	pinLow(slave_select);

	transfer(tx_byte);

	pinHigh(slave_select);
}

// Send a buffer under one chip-select assertion.
inline void MSP432SPI::spiWrite(int* slave_select, uint8_t* tx_bytes, int n_bytes){
	pinLow(slave_select);

	for(int ii = 0; ii < n_bytes; ii++){
		transfer(tx_bytes[ii]);
	}
	pinHigh(slave_select);
}

// Clock in one byte by transmitting a dummy zero.
inline uint8_t MSP432SPI::spiRead(int* slave_select){
	uint8_t blank_tx = 0x00;  // SPI needs a transmitted byte to clock in a received byte.
	pinLow(slave_select);

	uint8_t rx_byte = transfer(blank_tx);

	pinHigh(slave_select);
	return rx_byte;
}

// Clock in a buffer by transmitting one dummy zero per byte.
inline void MSP432SPI::spiRead(int* slave_select, uint8_t* rx_bytes, int n_bytes){
	uint8_t blank_tx = 0x00;  // SPI needs a transmitted byte to clock in a received byte.
	pinLow(slave_select);
	for(int ii = 0; ii < n_bytes; ii++){
		rx_bytes[ii] = transfer(blank_tx);
	}
	pinHigh(slave_select);
}

// Send and receive one byte in parallel on each transfer.
inline void MSP432SPI::spiExchange(int* slave_select, uint8_t* tx_bytes, uint8_t* rx_bytes, int n_bytes){
	pinLow(slave_select);
	for(int ii = 0; ii < n_bytes; ii++){
		rx_bytes[ii] = transfer(tx_bytes[ii]);
	}
	pinHigh(slave_select);
}

// Alternate each outgoing byte with a separate transfer to receive its response.
inline void MSP432SPI::spiAlternate(int* slave_select, uint8_t* tx_bytes, uint8_t* rx_bytes, int n_bytes){
	uint8_t blank_tx = 0x00;  // SPI needs a transmitted byte to clock in a received byte.
	pinLow(slave_select);
	for(int ii = 0; ii < n_bytes; ii++){
		transfer(tx_bytes[ii]);
		rx_bytes[ii] = transfer(blank_tx);
	}
	pinHigh(slave_select);
}

// Send the command bytes, then clock in the response while chip select stays low.
inline void MSP432SPI::spiWriteThenRead(int* slave_select, uint8_t* tx_bytes, int n_tx_bytes, uint8_t* rx_bytes, int n_rx_bytes){
	uint8_t blank_tx = 0x00;  // SPI needs a transmitted byte to clock in a received byte.
	pinLow(slave_select);

	for(int ii = 0; ii < n_tx_bytes; ii++){
		transfer(tx_bytes[ii]);
	}

	for(int ii = 0; ii < n_rx_bytes; ii++){
		rx_bytes[ii] = transfer(blank_tx);
	}

	pinHigh(slave_select);

}

#endif /* MSP432SPI_H_ */
