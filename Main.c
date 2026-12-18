#include <stdint.h>
#include <stdbool.h>

// =========================================================================
// 1. MINIMAL STM32F407 REGISTER DEFINITIONS (NO stm32f407xx.h NEEDED)
// =========================================================================
#define __NOP() __asm volatile("nop")

typedef struct {
    volatile uint32_t CR, PLLCFGR, CFGR, CIR, AHB1RSTR, AHB2RSTR, AHB3RSTR, RESERVED0;
    volatile uint32_t APB1RSTR, APB2RSTR, RESERVED1[2], AHB1ENR, AHB2ENR, AHB3ENR, RESERVED2;
    volatile uint32_t APB1ENR, APB2ENR;
} RCC_TypeDef;

typedef struct {
    volatile uint32_t MODER, OTYPER, OSPEEDR, PUPDR, IDR, ODR, BSRR, LCKR, AFR[2];
} GPIO_TypeDef;

typedef struct {
    volatile uint32_t CR1, CR2, OAR1, OAR2, DR, SR1, SR2, CCR, TRISE, FLTR;
} I2C_TypeDef;

typedef struct {
    volatile uint32_t SR, DR, BRR, CR1, CR2, CR3, GTPR;
} USART_TypeDef;

typedef struct {
    volatile uint32_t SR, CR1, CR2, SMPR1, SMPR2, JOFR1, JOFR2, JOFR3, JOFR4;
    volatile uint32_t HTR, LTR, SQR1, SQR2, SQR3, JSQR, JDR1, JDR2, JDR3, JDR4, DR;
} ADC_TypeDef;

#define RCC    ((RCC_TypeDef *)  0x40023800UL)
#define GPIOA  ((GPIO_TypeDef *) 0x40020000UL)
#define GPIOB  ((GPIO_TypeDef *) 0x40020400UL)
#define GPIOC  ((GPIO_TypeDef *) 0x40020800UL)
#define GPIOD  ((GPIO_TypeDef *) 0x40020C00UL)
#define I2C1   ((I2C_TypeDef *)  0x40005400UL)
#define USART3 ((USART_TypeDef *)0x40004800UL)
#define ADC1   ((ADC_TypeDef *)  0x40012000UL)

// Clock enable bits
#define RCC_AHB1ENR_GPIOAEN (1U << 0)
#define RCC_AHB1ENR_GPIOBEN (1U << 1)
#define RCC_AHB1ENR_GPIOCEN (1U << 2)
#define RCC_AHB1ENR_GPIODEN (1U << 3)
#define RCC_APB1ENR_USART3EN (1U << 18)
#define RCC_APB1ENR_I2C1EN   (1U << 21)
#define RCC_APB2ENR_ADC1EN   (1U << 8)

// I2C1 bits
#define I2C_CR1_PE    (1U << 0)
#define I2C_CR1_START (1U << 8)
#define I2C_CR1_STOP  (1U << 9)
#define I2C_CR1_ACK   (1U << 10)
#define I2C_CR1_SWRST (1U << 15)
#define I2C_SR1_SB    (1U << 0)
#define I2C_SR1_ADDR  (1U << 1)
#define I2C_SR1_BTF   (1U << 2)
#define I2C_SR1_RXNE  (1U << 6)
#define I2C_SR1_TXE   (1U << 7)
#define I2C_SR1_AF    (1U << 10)
#define I2C_SR2_BUSY  (1U << 1)

// =========================================================================
// 2. CONFIGURATION & THRESHOLDS
// =========================================================================
#define MPU_HEAD_ADDR     0x68  // AD0 -> GND
#define MPU_VEH_ADDR      0x69  // AD0 -> 3.3V
#define BH1750_ADDR       0x23  // ADDR -> GND
#define OLED_ADDR         0x3C  // SSD1306 128x64

#define MPU_REG_ACCEL_X   0x3B
#define MPU_REG_PWR_MGMT1 0x6B
#define MPU_REG_WHO_AM_I  0x75

#define EYE_CLOSED_LEVEL  0     // Change to 1 if your IR sensor outputs HIGH when eye is closed

#define LOOP_MS           100   // Main loop period (100 ms)
#define HEAD_TILT_THRESH  3500  // Raw delta from baseline (tune after testing)
#define VEH_BUMP_THRESH   4500  // High vibration delta suppresses false head tilt
#define EYE_WARN_MS       800   // Eye closed >= 0.8s -> WARNING
#define EYE_DROWSY_MS     1500  // Eye closed >= 1.5s -> DROWSY
#define EYE_CRIT_MS       3000  // Eye closed >= 3.0s -> CRITICAL
#define HEAD_WARN_MS      1000  // Head nod >= 1.0s -> WARNING
#define HEAD_DROWSY_MS    2000  // Head nod >= 2.0s -> DROWSY

typedef enum {
    STATE_NORMAL = 0,
    STATE_WARNING,
    STATE_DROWSY,
    STATE_CRITICAL
} DrowsyState_t;

// Sensor health flags
typedef struct {
    bool head_mpu_ok;
    bool veh_mpu_ok;
    bool bh1750_ok;
    bool oled_ok;
    uint8_t head_id;
    uint8_t veh_id;
} Health_t;

static Health_t g_health = {0};

// =========================================================================
// 3. DELAY & TINY STRING HELPERS
// =========================================================================
static void delay_ms(volatile uint32_t ms) {
    // Approx @ 16 MHz HSI
    for (volatile uint32_t i = 0; i < ms * 1600U; i++) {
        __NOP();
    }
}

static int32_t iabs32(int32_t x) { return (x < 0) ? -x : x; }

static char *app_str(char *p, const char *s) {
    while (*s) *p++ = *s++;
    return p;
}

static char *app_hex8(char *p, uint8_t v) {
    const char hex[] = "0123456789ABCDEF";
    *p++ = hex[(v >> 4) & 0x0F];
    *p++ = hex[v & 0x0F];
    return p;
}

static char *app_int32(char *p, int32_t v) {
    char tmp[12];
    uint8_t i = 0;
    if (v < 0) { *p++ = '-'; v = -v; }
    if (v == 0) { *p++ = '0'; return p; }
    while (v > 0) { tmp[i++] = (char)('0' + (v % 10)); v /= 10; }
    while (i > 0) *p++ = tmp[--i];
    return p;
}

// =========================================================================
// 4. GPIO (LEDs, BUZZER, IR EYE SENSOR)
// =========================================================================
static void gpio_init(void) {
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_GPIOBEN |
                    RCC_AHB1ENR_GPIOCEN | RCC_AHB1ENR_GPIODEN;

    // Onboard LEDs: PD12(G), PD13(O), PD14(R), PD15(B) -> Output
    GPIOD->MODER &= ~((3U << 24) | (3U << 26) | (3U << 28) | (3U << 30));
    GPIOD->MODER |=  ((1U << 24) | (1U << 26) | (1U << 28) | (1U << 30));
    GPIOD->ODR   &= ~((1U << 12) | (1U << 13) | (1U << 14) | (1U << 15));

    // IR Eye Sensor: PC0 -> Input with Pull-Up
    GPIOC->MODER &= ~(3U << 0);
    GPIOC->PUPDR &= ~(3U << 0);
    GPIOC->PUPDR |=  (1U << 0);

    // Buzzer Driver: PC1 -> Output (LOW initially)
    GPIOC->MODER &= ~(3U << 2);
    GPIOC->MODER |=  (1U << 2);
    GPIOC->ODR   &= ~(1U << 1);
}

static inline void buzzer_set(bool on) {
    if (on) GPIOC->ODR |= (1U << 1);
    else    GPIOC->ODR &= ~(1U << 1);
}

static inline bool is_eye_closed(void) {
    uint8_t pin = (uint8_t)(GPIOC->IDR & 1U);
    return (pin == EYE_CLOSED_LEVEL);
}

static void leds_set_state(DrowsyState_t st) {
    GPIOD->ODR &= ~((1U << 12) | (1U << 13) | (1U << 14) | (1U << 15));
    switch (st) {
        case STATE_NORMAL:   GPIOD->ODR |= (1U << 12); break;
        case STATE_WARNING:  GPIOD->ODR |= (1U << 13); break;
        case STATE_DROWSY:   GPIOD->ODR |= (1U << 14); break;
        case STATE_CRITICAL: GPIOD->ODR |= (1U << 15); break;
    }
}

// =========================================================================
// 5. USART3 FOR HC-05 BLUETOOTH (PB10=TX, PB11=RX @ 9600 BAUD)
// =========================================================================
static void bt_init(void) {
    RCC->APB1ENR |= RCC_APB1ENR_USART3EN;

    // PB10 (TX) & PB11 (RX) -> AF7
    GPIOB->MODER &= ~((3U << 20) | (3U << 22));
    GPIOB->MODER |=  ((2U << 20) | (2U << 22));
    GPIOB->AFR[1] &= ~((0xFU << 8) | (0xFU << 12));
    GPIOB->AFR[1] |=  ((7U   << 8) | (7U   << 12));

    // 9600 baud @ 16 MHz APB1: BRR = 16000000 / 9600 = 1667 (0x0683)
    USART3->BRR = 1667;
    USART3->CR1 = (1U << 13) | (1U << 3) | (1U << 2); // UE | TE | RE
}

static void bt_tx(char c) {
    uint32_t t = 50000;
    while (!(USART3->SR & (1U << 7)) && --t);
    USART3->DR = (uint8_t)c;
}

static void bt_print(const char *s) {
    while (*s) bt_tx(*s++);
}

static void bt_println(const char *s) {
    bt_print(s);
    bt_print("\r\n");
}

// =========================================================================
// 6. ADC1 FOR LDR ANALOG SENSOR (PA1 = ADC1_IN1)
// =========================================================================
static void adc1_init(void) {
    RCC->APB2ENR |= RCC_APB2ENR_ADC1EN;

    // PA1 -> Analog mode
    GPIOA->MODER |= (3U << 2);

    ADC1->SQR3 = 1;           // Channel 1
    ADC1->SMPR2 |= (7U << 3); // Max sample time for stability
    ADC1->CR2 |= (1U << 0);   // ADON
    delay_ms(5);
}

static uint16_t adc1_read(void) {
    ADC1->CR2 |= (1U << 30); // SWSTART
    uint32_t t = 50000;
    while (!(ADC1->SR & (1U << 1)) && --t); // Wait EOC
    return (uint16_t)ADC1->DR;
}

// =========================================================================
// 7. I2C1 BARE-METAL (PB6=SCL, PB9=SDA @ 100 kHz)
// =========================================================================
static void i2c1_init(void) {
    RCC->APB1ENR |= RCC_APB1ENR_I2C1EN;

    // PB6 & PB9 -> AF4, Open-Drain, High Speed, Pull-Up
    GPIOB->MODER &= ~((3U << 12) | (3U << 18));
    GPIOB->MODER |=  ((2U << 12) | (2U << 18));
    GPIOB->OTYPER |= (1U << 6) | (1U << 9);
    GPIOB->OSPEEDR |= (3U << 12) | (3U << 18);
    GPIOB->PUPDR &= ~((3U << 12) | (3U << 18));
    GPIOB->PUPDR |=  ((1U << 12) | (1U << 18));

    GPIOB->AFR[0] &= ~(0xFU << 24);
    GPIOB->AFR[0] |=  (4U   << 24);
    GPIOB->AFR[1] &= ~(0xFU << 4);
    GPIOB->AFR[1] |=  (4U   << 4);

    I2C1->CR1 |= I2C_CR1_SWRST;
    I2C1->CR1 &= ~I2C_CR1_SWRST;

    // 100 kHz @ 16 MHz APB1
    I2C1->CR2   = 16;
    I2C1->CCR   = 80;
    I2C1->TRISE = 17;
    I2C1->CR1  |= I2C_CR1_PE;
}

static bool i2c_wait(volatile uint32_t *reg, uint32_t mask, bool set) {
    uint32_t t = 80000;
    while ((((*reg) & mask) != 0) != set) {
        if (--t == 0) return false;
    }
    return true;
}

static void i2c_stop_clear(void) {
    I2C1->SR1 &= ~I2C_SR1_AF;
    I2C1->CR1 |= I2C_CR1_STOP;
}

static bool i2c_write_raw(uint8_t addr, const uint8_t *buf, uint16_t len) {
    if (!i2c_wait(&I2C1->SR2, I2C_SR2_BUSY, false)) return false;
    I2C1->CR1 |= I2C_CR1_START;
    if (!i2c_wait(&I2C1->SR1, I2C_SR1_SB, true)) return false;
    I2C1->DR = (uint32_t)(addr << 1);
    if (!i2c_wait(&I2C1->SR1, I2C_SR1_ADDR, true)) { i2c_stop_clear(); return false; }
    (void)I2C1->SR1; (void)I2C1->SR2;

    for (uint16_t i = 0; i < len; i++) {
        if (!i2c_wait(&I2C1->SR1, I2C_SR1_TXE, true)) { i2c_stop_clear(); return false; }
        I2C1->DR = buf[i];
    }
    if (!i2c_wait(&I2C1->SR1, I2C_SR1_BTF, true)) { i2c_stop_clear(); return false; }
    I2C1->CR1 |= I2C_CR1_STOP;
    return true;
}

static bool i2c_write_reg(uint8_t addr, uint8_t reg, uint8_t val) {
    uint8_t pkt[2] = { reg, val };
    return i2c_write_raw(addr, pkt, 2);
}

static bool i2c_read_raw(uint8_t addr, uint8_t *buf, uint8_t len) {
    if (!i2c_wait(&I2C1->SR2, I2C_SR2_BUSY, false)) return false;
    I2C1->CR1 |= I2C_CR1_START;
    if (!i2c_wait(&I2C1->SR1, I2C_SR1_SB, true)) return false;
    I2C1->DR = (uint32_t)((addr << 1) | 1);
    if (!i2c_wait(&I2C1->SR1, I2C_SR1_ADDR, true)) { i2c_stop_clear(); return false; }

    if (len == 1) {
        I2C1->CR1 &= ~I2C_CR1_ACK;
        (void)I2C1->SR1; (void)I2C1->SR2;
        I2C1->CR1 |= I2C_CR1_STOP;
        if (!i2c_wait(&I2C1->SR1, I2C_SR1_RXNE, true)) return false;
        buf[0] = (uint8_t)I2C1->DR;
    } else {
        I2C1->CR1 |= I2C_CR1_ACK;
        (void)I2C1->SR1; (void)I2C1->SR2;
        for (uint8_t i = 0; i < len; i++) {
            if (i == (len - 1)) {
                I2C1->CR1 &= ~I2C_CR1_ACK;
                I2C1->CR1 |= I2C_CR1_STOP;
            }
            if (!i2c_wait(&I2C1->SR1, I2C_SR1_RXNE, true)) return false;
            buf[i] = (uint8_t)I2C1->DR;
        }
    }
    I2C1->CR1 |= I2C_CR1_ACK;
    return true;
}

static bool i2c_read_reg(uint8_t addr, uint8_t reg, uint8_t *buf, uint8_t len) {
    if (!i2c_write_raw(addr, &reg, 1)) return false;
    return i2c_read_raw(addr, buf, len);
}

// =========================================================================
// 8. MPU-6050 & BH1750 DRIVERS
// =========================================================================
static bool mpu_init(uint8_t addr, uint8_t *out_id) {
    uint8_t id = 0;
    if (!i2c_read_reg(addr, MPU_REG_WHO_AM_I, &id, 1)) return false;
    *out_id = id;
    return i2c_write_reg(addr, MPU_REG_PWR_MGMT1, 0x00); // Wake up
}

static bool mpu_read_accel(uint8_t addr, int16_t *ax, int16_t *ay, int16_t *az) {
    uint8_t raw[6];
    if (!i2c_read_reg(addr, MPU_REG_ACCEL_X, raw, 6)) return false;
    *ax = (int16_t)((raw[0] << 8) | raw[1]);
    *ay = (int16_t)((raw[2] << 8) | raw[3]);
    *az = (int16_t)((raw[4] << 8) | raw[5]);
    return true;
}

static bool bh1750_init(void) {
    uint8_t cmd_on = 0x01;   // Power On
    uint8_t cmd_cont = 0x10; // Continuous High-Res Mode (1 lx)
    if (!i2c_write_raw(BH1750_ADDR, &cmd_on, 1)) return false;
    return i2c_write_raw(BH1750_ADDR, &cmd_cont, 1);
}

static bool bh1750_read_lux(uint16_t *lux) {
    uint8_t raw[2];
    if (!i2c_read_raw(BH1750_ADDR, raw, 2)) return false;
    uint16_t val = (uint16_t)((raw[0] << 8) | raw[1]);
    *lux = (uint16_t)((val * 10U) / 12U); // Approx val / 1.2
    return true;
}

// =========================================================================
// 9. SSD1306 OLED DRIVER (0x3C, 128x64)
// =========================================================================
static uint8_t oled_buf[128 * 8];

static const uint8_t font5x7[][5] = {
    {0x00,0x00,0x00,0x00,0x00},{0x00,0x00,0x5F,0x00,0x00},{0x00,0x07,0x00,0x07,0x00},
    {0x14,0x7F,0x14,0x7F,0x14},{0x24,0x2A,0x7F,0x2A,0x12},{0x23,0x13,0x08,0x64,0x62},
    {0x36,0x49,0x55,0x22,0x50},{0x00,0x05,0x03,0x00,0x00},{0x00,0x1C,0x22,0x41,0x00},
    {0x00,0x41,0x22,0x1C,0x00},{0x14,0x08,0x3E,0x08,0x14},{0x08,0x08,0x3E,0x08,0x08},
    {0x00,0x50,0x30,0x00,0x00},{0x08,0x08,0x08,0x08,0x08},{0x00,0x60,0x60,0x00,0x00},
    {0x20,0x10,0x08,0x04,0x02},{0x3E,0x51,0x49,0x45,0x3E},{0x00,0x42,0x7F,0x40,0x00},
    {0x42,0x61,0x51,0x49,0x46},{0x21,0x41,0x45,0x4B,0x31},{0x18,0x14,0x12,0x7F,0x10},
    {0x27,0x45,0x45,0x45,0x39},{0x3C,0x4A,0x49,0x49,0x30},{0x01,0x71,0x09,0x05,0x03},
    {0x36,0x49,0x49,0x49,0x36},{0x06,0x49,0x49,0x29,0x1E},{0x00,0x36,0x36,0x00,0x00},
    {0x00,0x56,0x36,0x00,0x00},{0x08,0x14,0x22,0x41,0x00},{0x14,0x14,0x14,0x14,0x14},
    {0x00,0x41,0x22,0x14,0x08},{0x02,0x01,0x51,0x09,0x06},{0x32,0x49,0x79,0x41,0x3E},
    {0x7E,0x11,0x11,0x11,0x7E},{0x7F,0x49,0x49,0x49,0x36},{0x3E,0x41,0x41,0x41,0x22},
    {0x7F,0x41,0x41,0x22,0x1C},{0x7F,0x49,0x49,0x49,0x41},{0x7F,0x09,0x09,0x09,0x01},
    {0x3E,0x41,0x49,0x49,0x7A},{0x7F,0x08,0x08,0x08,0x7F},{0x00,0x41,0x7F,0x41,0x00},
    {0x20,0x40,0x41,0x3F,0x01},{0x7F,0x08,0x14,0x22,0x41},{0x7F,0x40,0x40,0x40,0x40},
    {0x7F,0x02,0x0C,0x02,0x7F},{0x7F,0x04,0x08,0x10,0x7F},{0x3E,0x41,0x41,0x41,0x3E},
    {0x7F,0x09,0x09,0x09,0x06},{0x3E,0x41,0x51,0x21,0x5E},{0x7F,0x09,0x19,0x29,0x46},
    {0x46,0x49,0x49,0x49,0x31},{0x01,0x01,0x7F,0x01,0x01},{0x3F,0x40,0x40,0x40,0x3F},
    {0x1F,0x20,0x40,0x20,0x1F},{0x3F,0x40,0x38,0x40,0x3F},{0x63,0x14,0x08,0x14,0x63},
    {0x07,0x08,0x70,0x08,0x07},{0x61,0x51,0x49,0x45,0x43}
};

static bool oled_cmd(uint8_t cmd) {
    return i2c_write_reg(OLED_ADDR, 0x00, cmd);
}

static bool oled_init(void) {
    const uint8_t seq[] = {
        0xAE, 0x20, 0x00, 0xB0, 0xC8, 0x00, 0x10, 0x40,
        0x81, 0xFF, 0xA1, 0xA6, 0xA8, 0x3F, 0xA4, 0xD3,
        0x00, 0xD5, 0xF0, 0xD9, 0x22, 0xDA, 0x12, 0xDB,
        0x20, 0x8D, 0x14, 0xAF
    };
    for (uint8_t i = 0; i < sizeof(seq); i++) {
        if (!oled_cmd(seq[i])) return false;
    }
    return true;
}

static void oled_clear(void) {
    for (uint16_t i = 0; i < sizeof(oled_buf); i++) oled_buf[i] = 0;
}

static void oled_update(void) {
    if (!g_health.oled_ok) return;
    uint8_t pkt[129];
    pkt[0] = 0x40; // Data control byte
    for (uint8_t page = 0; page < 8; page++) {
        oled_cmd((uint8_t)(0xB0 + page));
        oled_cmd(0x00);
        oled_cmd(0x10);
        for (uint8_t i = 0; i < 128; i++) {
            pkt[i + 1] = oled_buf[page * 128 + i];
        }
        i2c_write_raw(OLED_ADDR, pkt, 129);
    }
}

static void oled_draw_char(uint8_t col, uint8_t page, char c) {
    if (c >= 'a' && c <= 'z') c = (char)(c - 32);
    if (c < 32 || c > 90) c = ' ';
    if (page > 7 || col > 122) return;
    const uint8_t *glyph = font5x7[c - 32];
    for (uint8_t i = 0; i < 5; i++) {
        oled_buf[page * 128 + col + i] = glyph[i];
    }
    oled_buf[page * 128 + col + 5] = 0x00;
}

static void oled_print(uint8_t page, uint8_t col, const char *str) {
    while (*str && col <= 122) {
        oled_draw_char(col, page, *str++);
        col += 6;
    }
}

// =========================================================================
// 10. MAIN APPLICATION & DROWSINESS STATE MACHINE
// =========================================================================
static const char *state_to_str(DrowsyState_t st) {
    switch (st) {
        case STATE_NORMAL:   return "NORMAL";
        case STATE_WARNING:  return "WARNING";
        case STATE_DROWSY:   return "DROWSY";
        case STATE_CRITICAL: return "CRITICAL";
        default:             return "UNKNOWN";
    }
}

int main(void) {
    gpio_init();
    bt_init();
    adc1_init();
    i2c1_init();
    delay_ms(200);

    bt_println("\r\n=== DRIVER DROWSINESS SYSTEM BOOT ===");

    // 1. Initialize & probe all I2C devices
    g_health.oled_ok     = oled_init();
    g_health.head_mpu_ok = mpu_init(MPU_HEAD_ADDR, &g_health.head_id);
    g_health.veh_mpu_ok  = mpu_init(MPU_VEH_ADDR,  &g_health.veh_id);
    g_health.bh1750_ok   = bh1750_init();

    // Print startup diagnostics over Bluetooth
    char buf[96];
    char *p;

    p = buf;
    p = app_str(p, "OLED(0x3C):"); p = app_str(p, g_health.oled_ok ? "OK" : "FAIL");
    p = app_str(p, " BH1750(0x23):"); p = app_str(p, g_health.bh1750_ok ? "OK" : "FAIL");
    *p = '\0';
    bt_println(buf);

    p = buf;
    p = app_str(p, "HEAD(0x68):"); p = app_str(p, g_health.head_mpu_ok ? "OK ID=" : "FAIL");
    if (g_health.head_mpu_ok) p = app_hex8(p, g_health.head_id);
    p = app_str(p, " VEH(0x69):"); p = app_str(p, g_health.veh_mpu_ok ? "OK ID=" : "FAIL");
    if (g_health.veh_mpu_ok) p = app_hex8(p, g_health.veh_id);
    *p = '\0';
    bt_println(buf);

    if (g_health.oled_ok) {
        oled_clear();
        oled_print(0, 0, "DROWSY GUARD");
        oled_print(2, 0, g_health.head_mpu_ok ? "HEAD MPU: OK" : "HEAD MPU: ERR");
        oled_print(3, 0, g_health.veh_mpu_ok  ? "VEH  MPU: OK" : "VEH  MPU: ERR");
        oled_print(4, 0, g_health.bh1750_ok   ? "BH1750  : OK" : "BH1750  : ERR");
        oled_print(6, 0, "CALIBRATING...");
        oled_update();
    }

    // 2. Calibrate Head & Vehicle baseline (keep still for ~2 seconds)
    int32_t sum_hx = 0, sum_hy = 0, sum_hz = 0;
    int32_t sum_vx = 0, sum_vy = 0, sum_vz = 0;
    int16_t hx = 0, hy = 0, hz = 0;
    int16_t vx = 0, vy = 0, vz = 0;
    uint8_t cal_h = 0, cal_v = 0;

    for (uint8_t i = 0; i < 20; i++) {
        if (g_health.head_mpu_ok && mpu_read_accel(MPU_HEAD_ADDR, &hx, &hy, &hz)) {
            sum_hx += hx; sum_hy += hy; sum_hz += hz;
            cal_h++;
        }
        if (g_health.veh_mpu_ok && mpu_read_accel(MPU_VEH_ADDR, &vx, &vy, &vz)) {
            sum_vx += vx; sum_vy += vy; sum_vz += vz;
            cal_v++;
        }
        delay_ms(100);
    }

    int32_t base_hx = cal_h ? (sum_hx / cal_h) : 0;
    int32_t base_hy = cal_h ? (sum_hy / cal_h) : 0;
    int32_t base_hz = cal_h ? (sum_hz / cal_h) : 0;
    int32_t base_vx = cal_v ? (sum_vx / cal_v) : 0;
    int32_t base_vy = cal_v ? (sum_vy / cal_v) : 0;
    int32_t base_vz = cal_v ? (sum_vz / cal_v) : 0;

    bt_println("CALIBRATION DONE. MONITORING STARTED.");

    // 3. Main monitoring loop
    uint32_t eye_closed_ms = 0;
    uint32_t head_nod_ms   = 0;
    uint16_t lux = 0;
    uint16_t ldr_raw = 0;
    uint8_t tick = 0;
    DrowsyState_t prev_state = STATE_NORMAL;

    while (1) {
        bool eye_closed = is_eye_closed();
        bool h_read = g_health.head_mpu_ok && mpu_read_accel(MPU_HEAD_ADDR, &hx, &hy, &hz);
        bool v_read = g_health.veh_mpu_ok  && mpu_read_accel(MPU_VEH_ADDR,  &vx, &vy, &vz);
        bool l_read = g_health.bh1750_ok   && bh1750_read_lux(&lux);
        ldr_raw = adc1_read();

        // Calculate deltas from baseline
        int32_t head_delta = 0;
        if (h_read) {
            head_delta = iabs32(hx - base_hx) + iabs32(hy - base_hy) + iabs32(hz - base_hz);
        }

        int32_t veh_delta = 0;
        if (v_read) {
            veh_delta = iabs32(vx - base_vx) + iabs32(vy - base_vy) + iabs32(vz - base_vz);
        }

        bool veh_bump = (v_read && veh_delta > VEH_BUMP_THRESH);
        bool head_tilted = (h_read && head_delta > HEAD_TILT_THRESH && !veh_bump);

       
