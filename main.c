/* main.c -- ATmega32 UART command handler + ADC
 * F_CPU = 8 MHz, UART = 9600, 8N1
 *
 * Commands accepted (case-sensitive):
 *  "LED ON"   -> turns PB0 ON, reply "ACK"
 *  "LED OFF"  -> turns PB0 OFF, reply "ACK"
 *  "TOGGLE"   -> toggles PB0, reply "STATE:ON" or "STATE:OFF"
 *  "REQ"      -> read ADC0, reply "CUR:<value>"
 *
 * Also ignores framing/parity/overrun error bytes and reports them.
 */

#ifndef F_CPU
#define F_CPU 8000000UL
#endif

#include <avr/io.h>
#include <util/delay.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <stdbool.h>

/* UART setup for 8MHz @ 9600 normal speed -> UBRR = 51 */
#define BAUD_UBRR 51

void UART_init(void) {
    uint16_t ubrr = BAUD_UBRR;
    UBRRH = (uint8_t)(ubrr >> 8);
    UBRRL = (uint8_t)(ubrr & 0xFF);
    UCSRA = 0; /* normal speed */
    UCSRB = (1<<RXEN) | (1<<TXEN);
    UCSRC = (1<<URSEL) | (1<<UCSZ1) | (1<<UCSZ0); /* 8N1 */
}

void UART_send_char(char c) {
    while (!(UCSRA & (1<<UDRE)));
    UDR = c;
}

void UART_send_str(const char *s) {
    while (*s) UART_send_char(*s++);
}

int UART_recv_safe(void) {
    for (;;) {
        while (!(UCSRA & (1<<RXC)));
        uint8_t sra = UCSRA;
        uint8_t d = UDR; /* read clears flags for that char */
        if (sra & (1<<FE))  { UART_send_str("FRAME_ERR\n"); continue; }
        if (sra & (1<<DOR)) { UART_send_str("OVR_ERR\n"); continue; }
        if (sra & (1<<PE))  { UART_send_str("PARITY_ERR\n"); continue; }
        return (int)d;
    }
}

/* ADC */
void ADC_init(void) {
    ADMUX = (1<<REFS0); /* AVcc reference, ADC0 */
    ADCSRA = (1<<ADEN) | (1<<ADPS2) | (1<<ADPS1) | (1<<ADPS0); /* prescaler 128 */
}

uint16_t ADC_read(uint8_t ch) {
    ADMUX = (ADMUX & 0xF0) | (ch & 0x0F);
    ADCSRA |= (1<<ADSC);
    while (ADCSRA & (1<<ADSC));
    return ADCW;
}

int main(void) {
    /* LED on PB0 */
    DDRB |= (1<<PB0);
    PORTB &= ~(1<<PB0);

    UART_init();
    ADC_init();

    _delay_ms(200);
    UART_send_str("HELLO 8MHz\r\n");

    char buf[48];
    uint8_t idx = 0;
    bool led_state = false;

    while (1) {
        int r = UART_recv_safe();
        char c = (char)r;

        if (c == '\n' || c == '\r') {
            if (idx == 0) continue;
            buf[idx] = '\0';

            if (strcmp(buf, "LED ON") == 0) {
                PORTB |= (1<<PB0);
                led_state = true;
                UART_send_str("ACK\n");

            } else if (strcmp(buf, "LED OFF") == 0) {
                PORTB &= ~(1<<PB0);
                led_state = false;
                UART_send_str("ACK\n");

            } else if (strcmp(buf, "TOGGLE") == 0) {
                led_state = !led_state;
                if (led_state) PORTB |= (1<<PB0); else PORTB &= ~(1<<PB0);
                if (led_state) UART_send_str("STATE:ON\n"); else UART_send_str("STATE:OFF\n");

            } else if (strcmp(buf, "REQ") == 0) {
                uint16_t v = ADC_read(0);
                char msg[32];
                snprintf(msg, sizeof(msg), "CUR:%u\n", (unsigned)v);
                UART_send_str(msg);

            } else {
                UART_send_str("ERR\n");
            }

            idx = 0;
        } else {
            if (idx < sizeof(buf)-1) buf[idx++] = c;
            else idx = 0;
        }
    }

    return 0;
}
