/*
 * MPL115A1.h
 *
 *  Created on: Mar 3, 2019
 *      Author: bryan
 */

#ifndef MPL115A1_H_
#define MPL115A1_H_

#include <msp.h>
#include <driverlib.h>

#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>

#include <SPIMSP.h>

// Addresses
extern const uint8_t device_address;
extern const uint8_t device_address_write;
extern const uint8_t device_address_read;
extern const uint8_t Padc_MSB;             // 0x00;
extern const uint8_t Padc_LSB;             // 0x01;
extern const uint8_t Tadc_MSB;             // 0x02;
extern const uint8_t Tadc_LSB;             // 0x03;
extern const uint8_t a0_MSB;               // 0x04;
extern const uint8_t a0_LSB;               // 0x05;
extern const uint8_t b1_MSB;               // 0x06;
extern const uint8_t b1_LSB;               // 0x07;
extern const uint8_t b2_MSB;               // 0x08;
extern const uint8_t b2_LSB;               // 0x09;
extern const uint8_t c12_mSB;              // 0x0A;
extern const uint8_t c12_LSB;              // 0x0B;

// Commands
extern const uint8_t start_conversions;         // 0x24;
extern const uint8_t read_Padc_MSB;             // 0x80;
extern const uint8_t read_Padc_LSB;             // 0x82;
extern const uint8_t read_Tadc_MSB;             // 0x84;
extern const uint8_t read_Tadc_LSB;             // 0x86;
extern const uint8_t read_a0_MSB;               // 0x88;
extern const uint8_t read_a0_LSB;               // 0x05;
extern const uint8_t read_b1_MSB;               // 0x06;
extern const uint8_t read_b1_LSB;               // 0x07;
extern const uint8_t read_b2_MSB;               // 0x08;
extern const uint8_t read_b2_LSB;               // 0x09;
extern const uint8_t read_c12_MSB;              // 0x0A;
extern const uint8_t read_c12_LSB;              // 0x0B;

// Values
extern const float Pmin;            // kPa
extern const float Pmax;           // kPa

class MPL115A1{
public:
    // Constructor and Deconstructor
    MPL115A1();
    MPL115A1(SPIMSP& SPIx_);
    ~MPL115A1();

    // Methods
    void initSHDN(int* shdn);
    void enable(void);
    void disable(void);
    void readCoefficients(void);
    uint16_t readPadc(void);
    uint16_t readTadc(void);
    float readPressure(void);
    int shift(uint8_t msb, int msb_shift, uint8_t lsb, int lsb_shift);

    void seta0(uint8_t msb, uint8_t lsb);
    void setb1(uint8_t msb, uint8_t lsb);
    void setb2(uint8_t msb, uint8_t lsb);
    void setc12(uint8_t msb, uint8_t lsb);

    // Accessors
    float geta0(void);
    float getb1(void);
    float getb2(void);
    float getc12(void);

    // Members
    int* ss;            // slave select pin
    int* shdn;          // shutdown/enable pin
    float pressure;
    float temperature;
    volatile uint16_t Padc;
    volatile uint16_t Tadc;
    float Pcomp;
    uint16_t Padc_min;
    uint16_t Padc_max;
private:
    SPIMSP SPIx;
    float a0;
    float b1;
    float b2;
    float c12;
};

#endif /* MPL115A1_H_ */
