/*
 * MPL115A1A1.cpp
 *
 *  Created on: Mar 3, 2019
 *      Author: bryan
 */

#include <msp.h>
#include <driverlib.h>
#include <MPL115A1.h>

#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>

#include <SPIMSP.h>

void delay2(int n){
    // TODO figure out speed of CPU clock to make this accurate in ms
    //float ms = 0.001;           // 1 ms
    int ii, jj;

    for(ii = 0; ii < n; ii++){
        for(jj = 250; jj > 0; jj--);
    }
}

// addresses
extern const uint8_t device_address = 0b1100000;
extern const uint8_t device_address_write = 0b1100000;
extern const uint8_t device_address_read = 0b1100001;
extern const uint8_t Padc_MSB = 0x00;
extern const uint8_t Padc_LSB = 0x01;
extern const uint8_t Tadc_MSB = 0x02;
extern const uint8_t Tadc_LSB = 0x03;
extern const uint8_t a0_MSB = 0x04;
extern const uint8_t a0_LSB = 0x05;
extern const uint8_t b1_MSB = 0x06;
extern const uint8_t b1_LSB = 0x07;
extern const uint8_t b2_MSB = 0x08;
extern const uint8_t b2_LSB = 0x09;
extern const uint8_t c12_mSB = 0x0A;
extern const uint8_t c12_LSB = 0x0B;

// commands
//extern const uint8_t start_conversions = 0b00100100;        // 0x24;
extern const uint8_t start_conversions = 0x24;
extern const uint8_t read_Padc_MSB = 0x80;
extern const uint8_t read_Padc_LSB = 0x82;
extern const uint8_t read_Tadc_MSB = 0x84;
extern const uint8_t read_Tadc_LSB = 0x86;
extern const uint8_t read_a0_MSB = 0x88;
extern const uint8_t read_a0_LSB = 0x8A;
extern const uint8_t read_b1_MSB = 0x8C;
extern const uint8_t read_b1_LSB = 0x8E;
extern const uint8_t read_b2_MSB = 0x90;
extern const uint8_t read_b2_LSB = 0x92;
extern const uint8_t read_c12_MSB = 0x94;
extern const uint8_t read_c12_LSB = 0x96;

// Values
extern const float Pmin = 50;            // kPa
extern const float Pmax = 115;           // kPa

MPL115A1::MPL115A1(SPIMSP& SPIx_) : SPIx(SPIx_){
    pressure = 0;
    temperature = 0;
    Padc = 0;
    Tadc = 500;
    a0 = 2107.875;
    b1 = -2.49512;
    b2 = -1.02069;
    c12 = 0.00086665;
}

MPL115A1::MPL115A1(){
    pressure = 0;
    temperature = 0;
    Padc = 0;
    Tadc = 500;
    a0 = 2107.875;
    b1 = -2.49512;
    b2 = -1.02069;
    c12 = 0.00086665;
}

MPL115A1::~MPL115A1(){}

// Methods
void MPL115A1::initSHDN(int* shdn_){
    shdn = shdn_;
    MAP_GPIO_setAsOutputPin(shdn[0], shdn[1]);
    MAP_GPIO_setOutputLowOnPin(shdn[0], shdn[1]);
}

void MPL115A1::enable(void){
    MAP_GPIO_setOutputHighOnPin(shdn[0], shdn[1]);
}

void MPL115A1::disable(void){
    MAP_GPIO_setOutputLowOnPin(shdn[0], shdn[1]);
}

void MPL115A1::readCoefficients(void){
    //puts("reading coefficients");
    uint8_t rx_msg[8];
    uint8_t tx_msg[8] = {
        read_a0_MSB,
        read_a0_LSB,
        read_b1_MSB,
        read_b1_LSB,
        read_b2_MSB,
        read_b2_LSB,
        read_c12_MSB,
        read_c12_LSB
    };

    SPIx.exchange(ss, tx_msg, rx_msg, 8);

    seta0(rx_msg[0], rx_msg[1]);
    setb1(rx_msg[2], rx_msg[3]);
    setb2(rx_msg[4], rx_msg[5]);
    setc12(rx_msg[6], rx_msg[7]);
}

uint16_t MPL115A1::readPadc(void){
    //puts("reading Padc");
    uint8_t rx_msg[2] = {};
    uint8_t start[2] = {start_conversions, 0x00};
    SPIx.exchange(ss, start, rx_msg, 2);
    delay2(10);

    uint8_t tx_msg[] = {
        read_Padc_MSB,
        read_Padc_LSB
    };
    SPIx.exchange(ss, tx_msg, rx_msg, 2);
    Padc = (rx_msg[0] << 2) | (rx_msg[1] >> 6);

    return Padc;
}


uint16_t MPL115A1::readTadc(void){
    //puts("reading Tadc");
    uint8_t rx_msg[2] = {};
    uint8_t start[] = {start_conversions, 0x00};
    SPIx.exchange(ss, start, rx_msg, 2);
    delay2(10);

    uint8_t tx_msg[] = {
        read_Tadc_MSB,
        read_Tadc_LSB
    };
    SPIx.exchange(ss, tx_msg, rx_msg, 2);
    Tadc = (rx_msg[0] << 2) | (rx_msg[1] >> 6);

    return Tadc;
}

float MPL115A1::readPressure(void){
    //puts("reading pressure");
    uint8_t rx_msg[4] = {};
    uint8_t start[2] = {start_conversions, 0x00};
    SPIx.exchange(ss, start, rx_msg, 2);
    delay2(10);

    uint8_t tx_msg[4] = {
        read_Padc_MSB,
        read_Padc_LSB,
        read_Tadc_MSB,
        read_Tadc_LSB
    };

    SPIx.exchange(ss, tx_msg, rx_msg, 4);
    Padc = (rx_msg[0] << 2) | (rx_msg[1] >> 6);
    Tadc = (rx_msg[2] << 2) | (rx_msg[3] >> 6);

    Pcomp = a0 + (b1 + c12*Tadc) * Padc + b2*Tadc;
    pressure = Pcomp*(Pmax-Pmin)/1023 + Pmin;

    return pressure;
}

void MPL115A1::seta0(uint8_t msb, uint8_t lsb){
    //TODO add fractional component
    a0 = shift(msb, -5, lsb, 3);
}
void MPL115A1::setb1(uint8_t msb, uint8_t lsb){
    //TODO add fractional component
    b1 = shift(msb, 6, lsb, 8);
}
void MPL115A1::setb2(uint8_t msb, uint8_t lsb){
    //TODO add fractional component
    b2 = shift(msb, 7, lsb, 8);
}
void MPL115A1::setc12(uint8_t msb, uint8_t lsb){
    //TODO
    c12 = 0.00086665;
    //c12 = shift(msb, 8, lsb, 8);
}

int MPL115A1::shift(uint8_t msb, int msb_shift, uint8_t lsb, int lsb_shift){
    int16_t result;
    uint16_t temp1;
    uint16_t temp2;

    if(msb_shift < 0) temp1 = msb << abs(msb_shift);
    else if(msb_shift > 0){
        if((msb >> 7) == 1) temp1 = ((int8_t)msb) >> abs(msb_shift);
        else if((msb >> 7) == 0) temp1 = msb >> abs(msb_shift);
    }

    if(lsb_shift < 0) temp2 = lsb << abs(lsb_shift);
    else if(lsb_shift > 0) temp2 = lsb >> abs(lsb_shift);

    result = temp1 | temp2;
    return result;
}

// Accessors
float MPL115A1::geta0(void){return a0;}
float MPL115A1::getb1(void){return b1;}
float MPL115A1::getb2(void){return b2;}
float MPL115A1::getc12(void){return c12;}
