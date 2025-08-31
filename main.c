#include <inttypes.h>
#include <stdbool.h>
#include <avr/io.h>
#include <avr/interrupt.h>
#include <avr/sleep.h>
#include <util/delay.h>
#include <util/atomic.h>

#define USE_PHASE_CORRECT_PWM 1
#define F_DESIRED 1000UL

#ifdef USE_PHASE_CORRECT_PWM
// use phase correct PWM to reduce EMI
#define SCALE 510UL
#else
// use fast PWM to get higher frequency
#define SCALE 256UL
#endif

#define N (F_CPU / (F_DESIRED * SCALE))

#if N <= 1
#define PWM_PRESCALER 1
#elif N <= 8
#define PWM_PRESCALER 8
#elif N <= 64
#define PWM_PRESCALER 64
#elif N <= 256
#define PWM_PRESCALER 256
#elif N <= 1024
#define PWM_PRESCALER 1024
#else
#error "Cannot achieve desired frequency"
#endif

#define ACHIEVED_FREQ (F_CPU / PWM_PRESCALER / SCALE)

#define TIMER_PRESCALER 8
#define COMMUTATION_PRE_SCALAR TIMER_PRESCALER
#define TIMER_FREQ 1000UL // ~1ms

#define MAX_INTEGRAL 10000UL

#define INITIAL_DUTY_CYCLE 64
#define MIN_WAIT_TIME 500UL
#define MAX_WAIT_TIME 20000UL

volatile bool closed_loop = false;
volatile uint8_t step = 0;
volatile uint16_t analog_comp_triggered = 0;
volatile uint16_t analog_comp_interrupted = 0;
volatile uint16_t delay_ticked = 0;
volatile bool a_is_low = false;
volatile bool b_is_low = false;
volatile bool c_is_low = false;

void analog_comp_isr_handler();

void open_loop_drive(uint16_t wait_time);
bool closed_loop_drive();

static inline void set_duty_cycle(uint8_t duty);
static inline uint8_t get_duty_cycle();
void configure_analog_comparator_interrupt_mode(bool is_rising);
void setup_analog_comparator_for_closed_loop();
void step_bldc_drive();

typedef struct motor_pin
{
    volatile uint8_t *shutdown_port;
    volatile uint8_t *pwm_switch_port;
    volatile uint8_t *bemf_port;

    uint8_t shutdown_pin;
    uint8_t pwm_switch_pin;
    uint8_t bemf_pin;
    uint8_t bemf_mux;

    volatile uint32_t f;
} motor_pin;

void init_motor_sd_pin(motor_pin *mpin, volatile uint8_t *ddr, volatile uint8_t *port, uint8_t pin)
{
    *ddr |= 1 << pin;

    mpin->shutdown_pin = pin;
    mpin->shutdown_port = port;
}

void init_motor_ctrl_pin(motor_pin *mpin, volatile uint8_t *ddr, volatile uint8_t *port, uint8_t pin)
{
    *ddr |= 1 << pin;

    mpin->pwm_switch_pin = pin;
    mpin->pwm_switch_port = port;
}

void init_motor_bemf_pin(motor_pin *mpin, volatile uint8_t *ddr, volatile uint8_t *port, uint8_t pin, uint8_t mux)
{
    *ddr &= ~(1 << pin);

    mpin->bemf_pin = pin;
    mpin->bemf_port = port;
    mpin->bemf_mux = mux;
}

void init_esc_bemf_ref_pin(volatile uint8_t *ddr, volatile uint8_t *port, uint8_t pin)
{
    *ddr &= ~(1 << pin);
}

static inline void high_pwm(motor_pin *pin)
{
    *pin->shutdown_port |= (1 << pin->shutdown_pin);
    *pin->pwm_switch_port |= (1 << pin->pwm_switch_pin);
}

static inline void low_pwm(motor_pin *pin)
{
    *pin->shutdown_port |= (1 << pin->shutdown_pin);
    *pin->pwm_switch_port &= ~(1 << pin->pwm_switch_pin);
}

static inline void float_pwm(motor_pin *pin)
{
    *pin->shutdown_port &= ~(1 << pin->shutdown_pin);
    *pin->pwm_switch_port &= ~(1 << pin->pwm_switch_pin);
}

static inline void set_duty_cycle(uint8_t duty)
{
    if (duty > 250)
        duty = 250;

    OCR2B = duty;
}

static inline uint8_t get_duty_cycle()
{
    return OCR2B;
}

static void setup_pwm_timer()
{
    DDRD |= (1 << PD3);

    // Timer2
    // PWM non-inverting
    TCCR2A = (TCCR2A & ~(1 << COM2B0)) | (1 << COM2B1);

#ifdef USE_PHASE_CORRECT_PWM
    // Phase Correct PWM, TOP=0xFF
    TCCR2A = (TCCR2A & ~(1 << WGM21)) | (1 << WGM20);
    TCCR2B = TCCR2B & ~(1 << WGM22);

#else
    // Fast PWM, TOP=0xFF
    TCCR2A = TCCR2A | (1 << WGM21) | (1 << WGM20);
    TCCR2B = TCCR2B & ~(1 << WGM22);

#endif

    TCCR2B &= ~((1 << CS22) | (1 << CS21) | (1 << CS20));
#if N <= 1
    // No prescaling
    TCCR2B = (TCCR2B & ~(1 << CS21)) | (1 << CS20);
#elif N <= 8
    // Prescaler = 8
    TCCR2B = (TCCR2B & ~(1 << CS20)) | (1 << CS21);
#elif N <= 64
    // Prescaler = 64
    TCCR2B = TCCR2B | (1 << CS21) | (1 << CS20);
#elif N <= 256
    // Prescaler = 256
    TCCR2B = (TCCR2B & ~(1 << CS21) & ~(1 << CS20)) | (1 << CS22);
#elif N <= 1024
    // Prescaler = 1024
    TCCR2B = (TCCR2B & ~(1 << CS21)) | (1 << CS22) | (1 << CS20);
#else
#error "Cannot achieve desired frequency"
#endif
}

static volatile uint16_t achieved_freq = (uint16_t)ACHIEVED_FREQ;

volatile uint32_t milli_seconds = 0;

uint32_t millisec()
{
    uint32_t ms;
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { ms = milli_seconds; }
    return ms;
}

bool led_switch = false;

ISR(TIMER1_COMPA_vect)
{
    DDRB |= (1 << PB5);
    if (led_switch)
    {
        PORTB |= (1 << PB5);
    }
    else
    {
        PORTB &= ~(1 << PB5);
    }
    milli_seconds++;
}

void set_phase_delay_ticks(uint16_t ticks)
{
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
    {
        // Set OCR1B for phase delay
        OCR1B = (uint16_t)(ticks + TCNT1);
    }
}

void start_ms_and_delay_timer()
{
    uint8_t sreg_state = SREG;
    cli();
    TCCR1A = 0;
    TCCR1B = (TCCR1B & ~(1 << WGM13)) | (1 << WGM12); // CTC mode
    OCR1A = F_CPU / (TIMER_PRESCALER * TIMER_FREQ) - 1;
    TCCR1B = (TCCR1B & ~(1 << CS12) & ~(1 << CS10)) | (1 << CS11); // Prescaler 8
    TIMSK1 |= (1 << OCIE1A);

    SREG = sreg_state;
    sei();
}

static inline uint16_t compute_wait_from_pwm(uint16_t freq, uint8_t n_cycles)
{
    if (freq == 0)
    {
        return MAX_WAIT_TIME;
    }

    uint32_t period_us = (1000000UL + freq) / freq;
    uint32_t time = period_us * (uint32_t)n_cycles;

    if (time < MIN_WAIT_TIME)
        return MIN_WAIT_TIME;
    if (time > MAX_WAIT_TIME)
        return MAX_WAIT_TIME;
    return (uint16_t)time;
}

motor_pin A, B, C;

void setup_analog_comparator_for_closed_loop()
{
    // Disable digital input buffer on AIN0 (PD6) to reduce power consumption
    DIDR1 |= (1 << AIN0D);

    // Select AIN0 (PD6) as positive input
    ACSR &= ~(1 << ACBG);

    ADCSRB |= (1 << ACME);  // Enable Analog Comparator
    ADCSRA &= ~(1 << ADEN); // Disable ADC
    ACSR |= (1 << ACIE);    // Enable Analog Comparator interrupt

    configure_analog_comparator_interrupt_mode(true);
}

static inline void a_high()
{
    high_pwm(&A);
    a_is_low = false;
}

static inline void b_high()
{
    high_pwm(&B);
    b_is_low = false;
}

static inline void c_high()
{
    high_pwm(&C);
    c_is_low = false;
}

// Low cycle uses PWM too to achieve Bipolar PWM
static inline void a_low()
{
    low_pwm(&A);
    a_is_low = true;
}

static inline void b_low()
{
    low_pwm(&B);
    b_is_low = true;
}

static inline void c_low()
{
    low_pwm(&C);
    c_is_low = true;
}

void configure_analog_comparator_interrupt_mode(bool is_rising)
{
    // Disable ANALOG_COMP interrupt
    ACSR &= ~(1 << ACIE);
    if (is_rising)
    {
        ACSR |= (1 << ACIS1) | (1 << ACIS0);
    }
    else
    {
        ACSR = (ACSR & ~(1 << ACIS0)) | (1 << ACIS1);
    }
    // Letting analog front-end settle
    _delay_us(10);
    // Enable ANALOG_COMP interrupt
    ACSR |= (1 << ACIE);
}

void a_bemf_sense()
{
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
    {
        ADMUX = (ADMUX & 0b11110000) | (A.bemf_mux & 0b00001111); // Select phase
        configure_analog_comparator_interrupt_mode(a_is_low);
    }
}

void b_bemf_sense()
{
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
    {
        ADMUX = (ADMUX & 0b11110000) | (B.bemf_mux & 0b00001111); // Select phase
        configure_analog_comparator_interrupt_mode(b_is_low);
    }
}

void c_bemf_sense()
{
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
    {
        ADMUX = (ADMUX & 0b11110000) | (C.bemf_mux & 0b00001111); // Select phase
        configure_analog_comparator_interrupt_mode(c_is_low);
    }
}

static inline void a_float()
{
    float_pwm(&A);
    if (closed_loop)
    {
        a_bemf_sense();
    }
}

static inline void b_float()
{
    float_pwm(&B);
    if (closed_loop)
    {
        b_bemf_sense();
    }
}

static inline void c_float()
{
    float_pwm(&C);
    if (closed_loop)
    {
        c_bemf_sense();
    }
}

static inline void bldc_drive(int8_t step)
{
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
    if (!closed_loop || (closed_loop && (analog_comp_triggered || delay_ticked)))
    {
        bldc_drive(step);
        step = (step + 1) % 6;
    }
    // if (analog_comp_triggered)
    // {
    //     analog_comp_triggered = false;
    // }
    // if (delay_ticked)
    // {
    //     delay_ticked = false;
    // }
}

#define M(m) ((m * SCALE * PWM_PRESCALER + 5) / (SCALE * PWM_PRESCALER))

void open_loop_drive(uint16_t wait_time)
{
    while (wait_time > 300)
    {
        _delay_us(wait_time);
        step_bldc_drive();
        if (wait_time > 2000)
        {
            wait_time = (uint32_t)(wait_time * M(99UL));
        }
        else if (wait_time > 1500)
        {
            wait_time = (uint32_t)(wait_time * M(97UL));
        }
        else if (wait_time > 800)
        {
            wait_time = (uint32_t)(wait_time * M(95UL));
        }
        else
        {
            wait_time = (uint32_t)(wait_time * M(92UL));
        }
    }
}

static volatile uint16_t target_erpm = 300;
void update_duty_cycle(uint32_t current_erpm)
{
    static const uint32_t Kp = 2;
    static const uint32_t Ki = 1;
    static const uint32_t Kd = 1;

    static volatile int32_t integral_erpm = 0;
    static volatile int32_t derivative_erpm = 0;
    static volatile int32_t last_error_erpm = 0;

    int32_t duty_cycle = (int32_t)get_duty_cycle();

    int32_t error_erpm = (int32_t)target_erpm - (int32_t)current_erpm;

    integral_erpm += error_erpm;
    if (integral_erpm > MAX_INTEGRAL)
    {
        integral_erpm = MAX_INTEGRAL;
    }
    if (integral_erpm < -MAX_INTEGRAL)
    {
        integral_erpm = -MAX_INTEGRAL;
    }

    derivative_erpm = error_erpm - last_error_erpm;
    last_error_erpm = error_erpm;

    int32_t update = Kp * error_erpm + Ki * integral_erpm + Kd * derivative_erpm;
    duty_cycle += update;

    set_duty_cycle((duty_cycle > 255) ? 255 : (duty_cycle < 0) ? 0
                                                               : duty_cycle);
}

ISR(ANALOG_COMP_vect)
{
    ++analog_comp_interrupted;
}

/**
 * @brief Analog Comparator interrupt service routine (BEMF zero-crossing).
 *
 * This ISR is triggered on a back-EMF zero-crossing event from the motor.
 * It performs the following:
 *
 * - Debounces the signal to avoid noise-triggered interrupts.
 * - Measures the time between BEMF events (120° electrical rotation).
 * - Computes the motor speed in RPM :
 *   - 1 zero-crossing takes `time_per_bemf_event` ms.
 *   - Each electrical revolution = 6 zero-crossings.
 *   - Electrical RPM = eRPM = (60 * 1000) / (6 * time_per_bemf_event).
 * - Calculates phase delay ticks for commutation advance:
 *   - Each BEMF event spans 2 electrical cycles.
 *   - Time to next expected electrical cycle = time_per_electrical_cycle = time_per_bemf_event / 2.
 *   - Number of timer ticks to next cycle =
 *         electrical_cycles_per_ms * 1000 (ms/s) * (F_CPU / Prescaler)phase_delay_ticks =
 *         (2 / (time_per_bemf_event(ms) * 10^-3)) * (F_CPU / PRE_SCALAR).
 *   - Value is clamped to a maximum of 500 ticks.
 * - Programs Timer1 compare match B for the commutation delay.
 *
 * @note Uses `millisec()` for timing and relies on global PRE_SCALAR.
 */
void analog_comp_isr_handler()
{
    static volatile uint32_t last_debounce = 0;
    static volatile uint32_t last_bemf_time = 0;
    static volatile uint16_t phase_delay_ticks = 100;
    static volatile uint32_t current_erpm = 0;
    static volatile uint32_t time_per_bemf_event = 0;

    ATOMIC_BLOCK(ATOMIC_FORCEON)
    {
        uint32_t now = millisec();
        uint32_t debounce = now - last_debounce;

        if (debounce > time_per_bemf_event / 10)
        {
            // Time since last zero-crossing
            time_per_bemf_event = now - last_bemf_time;
            last_bemf_time = now;

            if (time_per_bemf_event > 0)
            {
                // Calculate motor speed (mechanical RPM)
                current_erpm = (60 * 1000UL) / (6 * time_per_bemf_event);
            }

            update_duty_cycle(current_erpm);

            // Calculate phase delay ticks for commutation
            phase_delay_ticks = (uint16_t)(((uint64_t)F_CPU * time_per_bemf_event) / (COMMUTATION_PRE_SCALAR * 2 * 1000));

            // Start timer for phase-shifted commutation
            set_phase_delay_ticks(phase_delay_ticks);
            TIMSK1 |= (1 << OCIE1B);

            last_debounce = millisec();
            ++analog_comp_triggered;
        }
        --analog_comp_interrupted;
    }
}

ISR(TIMER1_COMPB_vect)
{
    ++delay_ticked;
}

bool closed_loop_drive()
{
    uint32_t timeout = millisec() + 1000; // 1-second timeout
    while (!analog_comp_triggered && millisec() < timeout)
    {
        // Wait for BEMF or timeout
    }

    if (analog_comp_triggered)
    {
        closed_loop = true;

        set_phase_delay_ticks(100);
        // Enable timer interrupt for phase shift
        TIMSK1 |= (1 << OCIE1B);

        step_bldc_drive();
    }
    return true;
}

int main()
{
    A.f = achieved_freq;

    init_motor_sd_pin(&A, &DDRB, &PORTB, PB0);
    init_motor_sd_pin(&B, &DDRC, &PORTC, PC3);
    init_motor_sd_pin(&C, &DDRC, &PORTC, PC5);

    init_motor_ctrl_pin(&A, &DDRB, &PORTB, PB1);
    init_motor_ctrl_pin(&B, &DDRC, &PORTC, PC4);
    init_motor_ctrl_pin(&C, &DDRD, &PORTD, PD4);

    init_motor_bemf_pin(&A, &DDRC, &PORTC, PC0, 0b000);
    init_motor_bemf_pin(&B, &DDRC, &PORTC, PC1, 0b001);
    init_motor_bemf_pin(&C, &DDRC, &PORTC, PC2, 0b011);

    init_esc_bemf_ref_pin(&DDRD, &PORTD, PD6);

    setup_pwm_timer();
    start_ms_and_delay_timer();

    setup_analog_comparator_for_closed_loop();

    set_duty_cycle(INITIAL_DUTY_CYCLE);

    open_loop_drive(compute_wait_from_pwm(ACHIEVED_FREQ, 20));

    while (!closed_loop_drive())
    {
        set_duty_cycle(get_duty_cycle() + 5);
    }

    while (1)
    {
        if (analog_comp_triggered)
        {
            ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
            {
                analog_comp_isr_handler();
                --analog_comp_triggered;
            }
        }
        if (delay_ticked)
        {
            ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
            {
                step_bldc_drive();
                --delay_ticked;
            }
        }
    }

    return 0;
}
