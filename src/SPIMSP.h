/*
 * SPIMSP.h
 *
 *  Created on: Feb 28, 2019
 *      Author: bryan
 */

#ifndef SPIMSP_H_
#define SPIMSP_H_

#include "msp.h"
#include "driverlib.h"

#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>

extern const bool spi_master;
extern const bool spi_slave;
extern uint8_t read_command;

// TODO add repetitive read with a stop condition as a function input

class SPIMSP
{
public:
    SPIMSP();
    SPIMSP(uint32_t base_, const eUSCI_SPI_MasterConfig* config_, bool mode_);
    ~SPIMSP();

    // Function Prototypes
    void testSPI(void);
    void initSlave(int* ss);
    void write(int* ss, uint8_t* tx_msg, int msg_len);
    void read(int* ss, uint8_t* rx_msg, int rx_len);
    void exchange(int* ss, uint8_t* tx_msg, uint8_t* rx_msg, int msg_len);
    void writeThenRead(int* ss, uint8_t* tx_msg, int tx_len, uint8_t* rx_msg, int rx_len);
    void writeThenExchange(int* ss, uint8_t* tx_msg, int tx_len, uint8_t* rx_msg, int rx_len, int rx_after);
private:
    uint32_t base;
    bool mode;
    eUSCI_SPI_MasterConfig config;
    uint8_t tx_interrupt;
    uint8_t rx_interrupt;

    int CLK[2];
    int MOSI[2];
    int MISO[2];
    uint8_t blank_tx;              // to read data while not sending
};

#endif /* SPIMSP_H_ */
