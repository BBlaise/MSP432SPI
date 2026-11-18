/*
 * SPIMSP.cpp
 *
 *  Created on: Feb 28, 2019
 *      Author: bryan
 */

#include <SPIMSP.h>

#include "msp.h"
#include "driverlib.h"

#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>

extern const bool spi_master = true;
extern const bool spi_slave = false;
extern uint8_t read_command = 0x00;

SPIMSP::SPIMSP(){}
SPIMSP::SPIMSP(uint32_t base_, const eUSCI_SPI_MasterConfig* config_, bool mode_){
    SPIMSP::base = base_;
    SPIMSP::mode = mode_;
    SPIMSP::config = *config_;
    SPIMSP::blank_tx = 0x00;

    switch(base){
    case EUSCI_B0_BASE:
        SPIMSP::CLK[0] = {GPIO_PORT_P1}; SPIMSP::CLK[1] = {GPIO_PIN5};
        SPIMSP::MOSI[0] = {GPIO_PORT_P1}; SPIMSP::MOSI[1] = {GPIO_PIN6};
        SPIMSP::MISO[0] = {GPIO_PORT_P1}; SPIMSP::MISO[1] = {GPIO_PIN7};
        SPIMSP::tx_interrupt = EUSCI_B_SPI_TRANSMIT_INTERRUPT;
        SPIMSP::rx_interrupt = EUSCI_B_SPI_RECEIVE_INTERRUPT;
        break;
    case EUSCI_B1_BASE:
        SPIMSP::CLK[0]= {GPIO_PORT_P6}; SPIMSP::CLK[1] = {GPIO_PIN3};
        SPIMSP::MOSI[0] = {GPIO_PORT_P6}; SPIMSP::MOSI[1] = {GPIO_PIN4};
        SPIMSP::MISO[0] = {GPIO_PORT_P6}; SPIMSP::MISO[1] = {GPIO_PIN5};
        SPIMSP::tx_interrupt = EUSCI_B_SPI_TRANSMIT_INTERRUPT;
        SPIMSP::rx_interrupt = EUSCI_B_SPI_RECEIVE_INTERRUPT;
        break;
    case EUSCI_B2_BASE:
        SPIMSP::CLK[0]= {GPIO_PORT_P3}; SPIMSP::CLK[1] = {GPIO_PIN5};
        SPIMSP::MOSI[0] = {GPIO_PORT_P3}; SPIMSP::MOSI[1] = {GPIO_PIN6};
        SPIMSP::MISO[0] = {GPIO_PORT_P3}; SPIMSP::MISO[1] = {GPIO_PIN7};
        SPIMSP::tx_interrupt = EUSCI_B_SPI_TRANSMIT_INTERRUPT;
        SPIMSP::rx_interrupt = EUSCI_B_SPI_RECEIVE_INTERRUPT;
        break;
    case EUSCI_B3_BASE:
        SPIMSP::CLK[0]= {GPIO_PORT_P10}; SPIMSP::CLK[1] = {GPIO_PIN1};
        SPIMSP::MOSI[0] = {GPIO_PORT_P10}; SPIMSP::MOSI[1] = {GPIO_PIN2};
        SPIMSP::MISO[0] = {GPIO_PORT_P10}; SPIMSP::MISO[1] = {GPIO_PIN3};
        SPIMSP::tx_interrupt = EUSCI_B_SPI_TRANSMIT_INTERRUPT;
        SPIMSP::rx_interrupt = EUSCI_B_SPI_RECEIVE_INTERRUPT;
        break;
    default:
        puts("ERROR: Invalid EUSCI BASE specification");
        break;
    }

    MAP_GPIO_setAsPeripheralModuleFunctionOutputPin(CLK[0], CLK[1], GPIO_PRIMARY_MODULE_FUNCTION);
    MAP_GPIO_setAsPeripheralModuleFunctionOutputPin(MOSI[0], MOSI[1], GPIO_PRIMARY_MODULE_FUNCTION);
    MAP_GPIO_setAsPeripheralModuleFunctionInputPin(MISO[0], MISO[1], GPIO_PRIMARY_MODULE_FUNCTION);

    /*
    MAP_EUSCI_A_SPI_clearInterruptFlag(base, tx_interrupt);
    MAP_EUSCI_A_SPI_clearInterruptFlag(base, rx_interrupt);
    MAP_EUSCI_B_SPI_clearInterruptFlag(base, tx_interrupt);
    MAP_EUSCI_B_SPI_clearInterruptFlag(base, rx_interrupt);
*/
    MAP_SPI_initMaster(base, &config);
    MAP_SPI_enableModule(base);
}

SPIMSP::~SPIMSP(){}

void SPIMSP::testSPI(void){
    // Use this function to test if the SPI peripheral was correctly configured.
    // Connect MOSI to MISO and run.

    int sent_msg[3] = {0xAB, 0xCD, 0xEF};

    while (!(MAP_SPI_getInterruptStatus(base, tx_interrupt)));
    MAP_SPI_transmitData(base, sent_msg[0]);
    while(MAP_SPI_isBusy(base));
    while (!(MAP_SPI_getInterruptStatus(base, rx_interrupt)));
    uint8_t byte_1 = MAP_SPI_receiveData(base);
    while(MAP_SPI_isBusy(base));

    while (!(MAP_SPI_getInterruptStatus(base, tx_interrupt)));
    MAP_SPI_transmitData(base, sent_msg[1]);
    while(MAP_SPI_isBusy(base));
    while (!(MAP_SPI_getInterruptStatus(base, rx_interrupt)));
    uint8_t byte_2 = MAP_SPI_receiveData(base);
    while(MAP_SPI_isBusy(base));

    while (!(MAP_SPI_getInterruptStatus(base, tx_interrupt)));
    MAP_SPI_transmitData(base, sent_msg[2]);
    while(MAP_SPI_isBusy(base));
    while (!(MAP_SPI_getInterruptStatus(base, rx_interrupt)));
    uint8_t byte_3 = MAP_SPI_receiveData(base);
    while(MAP_SPI_isBusy(base));

    int received_msg = ((uint16_t)byte_1 << 16) | (uint16_t)byte_2 << 8 | byte_3;
    if(received_msg == 11259375) puts("SPI configuration successful!");
    else{puts("ERROR: SPI configuration unsuccessful!");}
}

void SPIMSP::initSlave(int* ss){
    MAP_GPIO_setAsOutputPin(ss[0], ss[1]);
    //MAP_GPIO_setOutputLowOnPin(ss[0], ss[1]);
    MAP_GPIO_setOutputHighOnPin(ss[0], ss[1]);
}

void SPIMSP::write(int* ss, uint8_t* tx_msg, int msg_len){
    // TODO: Overload function to allow single byte without array
    MAP_GPIO_setOutputLowOnPin(ss[0], ss[1]);

    int ii;
    for(ii = 0; ii < msg_len; ii++){
        while(!(MAP_SPI_getInterruptStatus(base, tx_interrupt)));
        MAP_SPI_transmitData(base, tx_msg[ii]);
        while(MAP_SPI_isBusy(base));
    }

    MAP_GPIO_setOutputHighOnPin(ss[0], ss[1]);
}

void SPIMSP::read(int* ss, uint8_t* rx_msg, int rx_len){
    MAP_GPIO_setOutputLowOnPin(ss[0], ss[1]);

    int ii;
    for(ii = 0; ii < rx_len; ii++){
        while(!(MAP_SPI_getInterruptStatus(base, tx_interrupt)));
        MAP_SPI_transmitData(base, blank_tx);
        while(MAP_SPI_isBusy(base));
        while(!(MAP_SPI_getInterruptStatus(base, rx_interrupt)));
        rx_msg[ii] = MAP_SPI_receiveData(base);
        while(MAP_SPI_isBusy(base));
    }

    MAP_GPIO_setOutputHighOnPin(ss[0], ss[1]);
}

void SPIMSP::exchange(int* ss, uint8_t* tx_msg, uint8_t* rx_msg, int msg_len){
    MAP_GPIO_setOutputLowOnPin(ss[0], ss[1]);
    //uint8_t temp;

    int ii;
    for(ii = 0; ii < msg_len; ii++){
            while(!(MAP_SPI_getInterruptStatus(base, tx_interrupt)));
            MAP_SPI_transmitData(base, tx_msg[ii]);
            while(MAP_SPI_isBusy(base));

            /*
            while(!(MAP_SPI_getInterruptStatus(base, rx_interrupt)));
            temp = MAP_SPI_receiveData(base);
            while(MAP_SPI_isBusy(base));
            */

            while(!(MAP_SPI_getInterruptStatus(base, tx_interrupt)));
            MAP_SPI_transmitData(base, blank_tx);
            while(MAP_SPI_isBusy(base));
            while(!(MAP_SPI_getInterruptStatus(base, rx_interrupt)));
            rx_msg[ii] = MAP_SPI_receiveData(base);
            while(MAP_SPI_isBusy(base));
    }

    MAP_GPIO_setOutputHighOnPin(ss[0], ss[1]);
}

void SPIMSP::writeThenRead(int* ss, uint8_t* tx_msg, int tx_len, uint8_t* rx_msg, int rx_len){
    MAP_GPIO_setOutputLowOnPin(ss[0], ss[1]);

    int ii = 0;         // tx_count
    for(ii = 0; ii < tx_len; ii++){
        while (!(MAP_SPI_getInterruptStatus(base, tx_interrupt)));
        MAP_SPI_transmitData(base, tx_msg[ii]);
        while(MAP_SPI_isBusy(base));
    }
    int jj = 0;         // rx_count
    for(jj = 0; jj < rx_len; jj++){
        while (!(MAP_SPI_getInterruptStatus(base, tx_interrupt)));
        MAP_SPI_transmitData(base, blank_tx);
        while(MAP_SPI_isBusy(base));
        while (!(MAP_SPI_getInterruptStatus(base, rx_interrupt)));
        rx_msg[jj] = MAP_SPI_receiveData(base);
        while(MAP_SPI_isBusy(base));
    }

    MAP_GPIO_setOutputHighOnPin(ss[0], ss[1]);
}

void SPIMSP::writeThenExchange(int* ss, uint8_t* tx_msg, int tx_len, uint8_t* rx_msg, int rx_len, int rx_after){
    MAP_GPIO_setOutputLowOnPin(ss[0], ss[1]);

    int ex_len = 0;                 // total msgs
    if(tx_len - rx_after + rx_len < tx_len)
        ex_len = tx_len;
    else
        ex_len = tx_len - rx_after + rx_len;

    int kk = 0;                 // msg count
    int ii = 0;                 // tx count
    int jj = 0;                 // rx count
    for(kk = 0; kk < ex_len; kk++){
        if(ii < tx_len){
            while (!(MAP_SPI_getInterruptStatus(base, tx_interrupt)));
            MAP_SPI_transmitData(base, tx_msg[ii]);
            while(MAP_SPI_isBusy(base));
            ii++;
        }else{
            while (!(MAP_SPI_getInterruptStatus(base, tx_interrupt)));
            MAP_SPI_transmitData(base, blank_tx);
            while(MAP_SPI_isBusy(base));
        }

        if(jj < rx_len && kk >= rx_after){
            while (!(MAP_SPI_getInterruptStatus(base, rx_interrupt)));
            rx_msg[ii] = MAP_SPI_receiveData(base);
            while(MAP_SPI_isBusy(base));
        }
    }

    MAP_GPIO_setOutputHighOnPin(ss[0], ss[1]);
}
