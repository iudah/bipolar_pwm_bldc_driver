#ifndef __AVR_ATmega328P__
#define __AVR_ATmega328P__
#endif

#include <avr/interrupt.h>
#include <avr/io.h>
#include <inttypes.h>
#include <util/atomic.h>
#include <util/delay.h>

#define A_IR2104_SD (1 << PB4)
#define B_IR2104_SD (1 << PB6)
#define C_IR2104_SD (1 << PB7)

#define A_IR2104_SD_PORT PORTB
#define B_IR2104_SD_PORT PORTB
#define C_IR2104_SD_PORT PORTB

#define A_IR2104_SD_DDR DDRB
#define B_IR2104_SD_DDR DDRB
#define C_IR2104_SD_DDR DDRB

#define A_PORT PORTB
#define B_PORT PORTB
#define C_PORT PORTB

#define OC2B PD3
#define OC0B PD5
#define OC2A PB3

#define A_PWM OC2B
#define B_PWM OC0B
#define C_PWM OC2A

#define A_PWM_DDR DDRD
#define B_PWM_DDR DDRD
#define C_PWM_DDR DDRB

#define A_OCR OCR2B
#define B_OCR OCR0B
#define C_OCR OCR2A

#define A_COM1 COM2B1
#define B_COM1 COM0B1
#define C_COM1 COM2A1

#define A_COM0 COM2B0
#define B_COM0 COM0B0
#define C_COM0 COM2A0

#define A_WGM0 WGM20
#define B_WGM0 WGM00
#define C_WGM0 WGM20

#define A_TCCRA TCCR2A
#define B_TCCRA TCCR0A
#define C_TCCRA TCCR2A

#define A_TCCRB TCCR2B
#define B_TCCRB TCCR0B
#define C_TCCRB TCCR2B

#define A_BEMF PC0
#define B_BEMF PC1
#define C_BEMF PC2

#define A_MUX 0b00000000
#define B_MUX 0b00000001
#define C_MUX 0b00000010

#define A_BEMF_DDR DDRC
#define B_BEMF_DDR DDRC
#define C_BEMF_DDR DDRC

#define A_BEMF_PORT PORTC
#define B_BEMF_PORT PORTC
#define C_BEMF_PORT PORTC

#define BLDC_DUTY_CYCLE_GAP 3
#define BLDC_DUTY_CYCLE 125
#define BLDC_DUTY_CYCLE_HI (BLDC_DUTY_CYCLE - BLDC_DUTY_CYCLE_GAP)
#define BLDC_DUTY_CYCLE_LO (255 - BLDC_DUTY_CYCLE_HI)

#ifdef NO_PRESCALE
#define PRE_SCALAR 1
#else
#define PRE_SCALAR 8
#endif

#define TIMER1_COMPARE_MATCH_A (F_CPU / 8 / 1000 - 1) // For 1ms @ prescaler 8

// Subject to motor
#define POLES 8

volatile char a_is_low;
volatile char b_is_low;
volatile char c_is_low;

volatile uint32_t last_debounce = 0;
volatile uint8_t analog_comp_triggered = 0;

volatile uint8_t closed_loop = 0;

volatile uint8_t step = 0;
volatile uint32_t milli_seconds = 0;

volatile uint32_t last_bemf_time = 0;
volatile uint16_t phase_delay_ticks = 100;
volatile uint32_t current_rpm = 0;

void a_bemf_sense();
void b_bemf_sense();
void c_bemf_sense();

void set_data_direction()
{
    A_IR2104_SD_DDR |= A_IR2104_SD;
    B_IR2104_SD_DDR |= B_IR2104_SD;
    C_IR2104_SD_DDR |= C_IR2104_SD;

    A_PWM_DDR |= (1 << A_PWM);
    B_PWM_DDR |= (1 << B_PWM);
    C_PWM_DDR |= (1 << C_PWM);

    DDRD &= ~(1 << PD6); // Analog comparator input pin

    A_BEMF_DDR &= ~(1 << A_BEMF);
    B_BEMF_DDR &= ~(1 << B_BEMF);
    C_BEMF_DDR &= ~(1 << C_BEMF);
}

static inline void sd_off()
{
    if (!a_is_low)
        A_IR2104_SD_PORT &= ~A_IR2104_SD;
    if (!b_is_low)
        B_IR2104_SD_PORT &= ~B_IR2104_SD;
    if (!c_is_low)
        C_IR2104_SD_PORT &= ~C_IR2104_SD;

    // _delay_us(1);
}

void a_high()
{
    sd_off();

    A_OCR = BLDC_DUTY_CYCLE_HI;
    A_TCCRA = (A_TCCRA & ~(1 << A_COM0)) | (1 << A_COM1) |
              (1 << A_WGM0); // Phase correct PWM non-inverting
    A_IR2104_SD_PORT |= A_IR2104_SD;
    a_is_low = 0;
}

void b_high()
{
    sd_off();

    B_OCR = BLDC_DUTY_CYCLE_HI;
    B_TCCRA = (B_TCCRA & ~(1 << B_COM0)) | (1 << B_COM1) |
              (1 << B_WGM0); // Phase correct PWM non-inverting
    B_IR2104_SD_PORT |= B_IR2104_SD;
    b_is_low = 0;
}

void c_high()
{
    sd_off();

    C_OCR = BLDC_DUTY_CYCLE_HI;
    C_TCCRA = (C_TCCRA & ~(1 << C_COM0)) | (1 << C_COM1) |
              (1 << C_WGM0); // Phase correct PWM non-inverting
    C_IR2104_SD_PORT |= C_IR2104_SD;
    c_is_low = 0;
}

// Low cycle uses PWM too to achieve Bipolar PWM
void a_low()
{

    A_OCR = BLDC_DUTY_CYCLE_LO;
    A_TCCRA |= (1 << A_COM1) | (1 << A_COM0) | (1 << A_WGM0);
    A_IR2104_SD_PORT |= A_IR2104_SD;
    a_is_low = 1;
}

void b_low()
{

    B_OCR = BLDC_DUTY_CYCLE_LO;
    B_TCCRA |= (1 << B_COM1) | (1 << B_COM0) | (1 << B_WGM0);
    B_IR2104_SD_PORT |= B_IR2104_SD;
    b_is_low = 1;
}

void c_low()
{

    C_OCR = BLDC_DUTY_CYCLE_LO;
    C_TCCRA |= (1 << C_COM1) | (1 << C_COM0) | (1 << C_WGM0);
    C_IR2104_SD_PORT |= C_IR2104_SD;
    c_is_low = 1;
}

void a_float()
{
    A_TCCRA &= ~((1 << A_COM1) | (1 << A_COM0));
    A_IR2104_SD_PORT &= ~A_IR2104_SD;
    if (closed_loop)
        a_bemf_sense();
}

void b_float()
{
    B_TCCRA &= ~((1 << B_COM1) | (1 << B_COM0));
    B_IR2104_SD_PORT &= ~B_IR2104_SD;
    if (closed_loop)
        b_bemf_sense();
}

void c_float()
{
    C_TCCRA &= ~((1 << C_COM1) | (1 << C_COM0));
    C_IR2104_SD_PORT &= ~C_IR2104_SD;
    if (closed_loop)
        c_bemf_sense();
}

void apply_clk_prescaler()
{
#ifdef NO_PRESCALE
    A_TCCRB = (1 << CS20); // 31k
    B_TCCRB = (1 << CS00); // 31k
    C_TCCRB = (1 << CS20); // 31k
#else
    A_TCCRB = (1 << CS21); // 3.9k
    B_TCCRB = (1 << CS01); // 3.9k
    C_TCCRB = (1 << CS21); // 3.9k
#endif
}

void configure_analog_comparator_interrupt_mode(char is_rising)
{
    // Disable ANALOG_COMP interrupt
    ACSR &= ~(1 << ACIE);
    if (is_rising)
        ACSR |= (1 << ACIS1) | (1 << ACIS0);
    else
    {
        ACSR = (ACSR & ~(1 << ACIS0)) | (1 << ACIS1);
    }
    // Enable ANALOG_COMP interrupt
    ACSR |= (1 << ACIE);
}

void a_bemf_sense()
{
    char is_rising = a_is_low;
    ADCSRB |= (1 << ACME);                  // Enable ADC mux for comparator
    ADCSRA &= ~(1 << ADEN);                 // Disable ADC
    ADMUX = (ADMUX & 0b11110000) | (A_MUX); // Select phase
    configure_analog_comparator_interrupt_mode(is_rising);
}

void b_bemf_sense()
{
    char is_rising = b_is_low;
    ADCSRB |= (1 << ACME);                  // Enable ADC mux for comparator
    ADCSRA &= ~(1 << ADEN);                 // Disable ADC
    ADMUX = (ADMUX & 0b11110000) | (B_MUX); // Select phase
    configure_analog_comparator_interrupt_mode(is_rising);
}

void c_bemf_sense()
{
    char is_rising = c_is_low;
    ADCSRB |= (1 << ACME);                  // Enable ADC mux for comparator
    ADCSRA &= ~(1 << ADEN);                 // Disable ADC
    ADMUX = (ADMUX & 0b11110000) | (C_MUX); // Select phase
    configure_analog_comparator_interrupt_mode(is_rising);
}

void bldc_drive(int8_t step)
{
    int tmp = closed_loop;
    closed_loop = 0;
    a_float();
    b_float();
    c_float();

    _delay_us(20);

    closed_loop = tmp;

    switch (step)
    {
    case 0:
        c_float();
        b_low();
        a_high();
        break;
    case 1:
        b_float();
        c_low();
        a_high();
        break;
    case 2:
        a_float();
        c_low();
        b_high();
        break;
    case 3:
        c_float();
        a_low();
        b_high();
        break;
    case 4:
        b_float();
        a_low();
        c_high();
        break;
    case 5:
        a_float();
        b_low();
        c_high();
        break;
    default:
        break;
    }
}

void step_bldc_drive()
{
    if (!closed_loop)
    {
        bldc_drive(step);
        step = (step + 1) % 6;
    }
    else
    {
        if (analog_comp_triggered)
        {
            bldc_drive(step);
            step = (step + 1) % 6;
            analog_comp_triggered = 0;
        }
    }
}

void open_loop_drive()
{
    uint32_t wait_time = 10000;
    while (wait_time > 150)
    {
        _delay_us(wait_time);
        step_bldc_drive();
        wait_time = (uint32_t)(wait_time * (995ULL)) / 1000; // decay by 0.005
    }
}

uint32_t millisec()
{

#ifndef __WIN32
    uint8_t sreg_state = SREG;
    cli();
#endif
    uint32_t ms;
    ATOMIC_BLOCK(ATOMIC_FORCEON) { ms = milli_seconds; }
#ifndef __WIN32
    SREG = sreg_state;
    //   SREG = sreg_state; restores interrupt
    // sei();
#endif
    return ms;
}

ISR(TIMER1_COMPA_vect)
{
    // TIFR1|=(1<<OCF1A);
    milli_seconds++;
}

ISR(ANALOG_COMP_vect)
{
    ACSR |= (1 << ACI); // clear interrupt

    uint32_t now = millisec();
    uint32_t debounce = now - last_debounce;
    if (debounce > 8)
    {
        // Calculate time between BEMF pulses (120deg rotation)
        uint32_t time_per_bemf_event = now - last_bemf_time;
        last_bemf_time = now;

        if (time_per_bemf_event > 0)
        {
            // For an N-pole motor:
            // Each electrical revolution has 6 BEMF zero-crossing events.
            // A mechanical revolution contains N/2 electrical revolutions.
            // Therefore, one mechanical revolution = 6 × N/2 = 3N zero-crossings.
            //
            // Given: time_per_bemf_event = time between consecutive zero-crossings
            // Then: zero_crossings_per_ms = 1 / time_per_bemf_event
            //
            // Electrical revolutions per ms = zero_crossings_per_ms / 6
            // Mechanical revolutions per ms = electrical_rev_per_ms / (N / 2)
            //                               = (1 / time_per_bemf_event) / (6 × N / 2)
            //                               = 2 / (time_per_bemf_event × 6 × N)

            current_rpm = (60 * 1000UL) / (3 * POLES * time_per_bemf_event);
        }

        // For an N-pole motor:
        // Each electrical revolution consists of 12 electrical cycles and 6 BEMF
        // zero-crossing events. Therefore, a BEMF zero-crossing occurs every 2
        // electrical cycles.
        //
        // Given:
        //   time_per_bemf_event = time between consecutive BEMF zero-crossings
        // Then:
        //   time_per_electrical_cycle = time_per_bemf_event / 2
        //
        // Electrical cycles per millisecond = 1 / time_per_electrical_cycle
        //
        // The next expected electrical cycle occurs after
        // `time_per_electrical_cycle`.
        // Number of timer ticks to next cycle =
        // electrical_cycles_per_ms * 1000 (ms/s) * (F_CPU / Prescaler)
        phase_delay_ticks =
            (2 * 1000UL * F_CPU) / (time_per_bemf_event * PRE_SCALAR);
        phase_delay_ticks =
            (phase_delay_ticks > 500) ? 500 : phase_delay_ticks; // Clamp

        // Start timer for 30deg delay (adjust based on RPM)
        TCNT1 = 0;
        // Enable timer interrupt for phase shift
        OCR1B = phase_delay_ticks;
        TIMSK1 |= (1 << OCIE1B);
        last_debounce = millisec();
    }
}

ISR(TIMER1_COMPB_vect)
{
    // Disable interrupt
    TIMSK1 &= ~(1 << OCIE1B);

    if (closed_loop)
    {
        // Boycott step_bldc_drive(); to service ISR in <5us

        uint8_t next_step = (step + 1) % 6; // Advance step
        bldc_drive(next_step);              // Commutate
        step = next_step;
    }
}

#if 0
void delay_us(uint16_t us)
{
    uint32_t original_TCCR2B = TCCR2B;

    TCCR2B = (1 << CS20); // Prescaler 1 (1us per tick @16MHz)
    while (us--)
    {
        TCNT2 = 0;
        while (TCNT2 < 1)
            ; // Wait for 1us
    }

    TCCR2B = original_TCCR2B; // Stop timer
}
#endif

void closed_loop_drive()
{
    uint32_t timeout = millisec() + 1000; // 1-second timeout
    while (!analog_comp_triggered && millisec() < timeout)
    {
        // Wait for BEMF or timeout
    }

    if (analog_comp_triggered)
    {
        ADCSRB |= (1 << ACME);
        ADCSRA &= ~(1 << ADEN);
        closed_loop = 1;
        step_bldc_drive();
    }
    else
    {
        open_loop_drive(); // Revert to open-loop
    }
}

void start_timer1()
{
#ifndef __WIN32
    uint8_t sreg_state = SREG;
    cli();
#endif
    TCCR1B |= WGM12;
    OCR1A = TIMER1_COMPARE_MATCH_A;
    OCR1B = 100; // Initial phase delay (adjust dynamically)
    TIMSK1 |= (1 << OCIE1A);
    TCCR1B |= (1 << CS11);
#ifndef __WIN32
    SREG = sreg_state;
    //   SREG = sreg_state; restores interrupt
    // sei();
#endif
}

int main()
{
    start_timer1();
    set_data_direction();
    apply_clk_prescaler();
    _delay_ms(10);
#ifndef __WIN32
    sei();
#endif
    open_loop_drive();
    closed_loop_drive();
    while (1)
    {
        if (analog_comp_triggered)
        {
            step_bldc_drive();
            analog_comp_triggered = 0;
        }
    }
}
