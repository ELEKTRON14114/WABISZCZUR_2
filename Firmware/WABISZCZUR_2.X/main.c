////////////////////////////////////////////////////////////////////////////////
//          04.12.2026 by ELEKTRON  https://www.youtube.com/@ELEKTRON1        //
//                        WABISZCZUR_2 v1.0.0.0                               //
// Odtwarzacz muzyki wysokiej jako?ci z p?yty indukcyjnej: WAV, MP3           //
//                                                                            //
//                 !!!!!!!!!UWAGA! Wersja PROTOTYPOWA!!!!!!!!!                //
//                                                                            //
// Odtwarzane pliki: ../TEST.WAV (16 bit signed PCM 48000Hz stereo)           //
// Urz?dzenie bez karty SD FAT32 (nawet pustej) NIE URUCHOMI SI?!             //
// Pobór energii: ~ 100mA @ 6V przy s?uchaniu muzyki.                         //
//             ToDo: Obs?uga mp3, Keyboard, SystemPlików@SD                   //
////////////////////////////////////////////////////////////////////////////////

#define FCY 36864000UL
#include <xc.h>
#include <libpic30.h>
#include <stdint.h>
#include <string.h>

#pragma config FNOSC = FRC
#pragma config POSCMD = EC
#pragma config OSCIOFNC = ON
#pragma config FCKSM = CSECMD
#pragma config FWDTEN = OFF
#pragma config ICS = PGD1
#pragma config JTAGEN = OFF

// ============================================================================
// 1. DEFINICJE PINÓW (Audio, Karta SD, Wy?wietlacz LCD ST7565R)
// ============================================================================
#define DAC_MC_TRIS    TRISCbits.TRISC14   // Pin 48 (RC14)
#define DAC_MC_LAT     LATCbits.LATC14
#define DAC_MD_TRIS    TRISDbits.TRISD2    // Pin 50 (RD2)
#define DAC_MD_LAT     LATDbits.LATD2
#define DAC_ML_TRIS    TRISCbits.TRISC13   // Pin 47 (RC13)
#define DAC_ML_LAT     LATCbits.LATC13
#define AMP_MUTE_TRIS  TRISDbits.TRISD7    // Pin 55 (RD7)
#define AMP_MUTE_LAT   LATDbits.LATD7

#define SPI1_SCK_TRIS  TRISFbits.TRISF6    // Pin 35 (RF6)
#define SPI1_SCK_LAT   LATFbits.LATF6
#define SPI1_MOSI_TRIS TRISFbits.TRISF3    // Pin 33 (RF3)
#define SPI1_MOSI_LAT  LATFbits.LATF3
#define SPI1_MISO_TRIS TRISFbits.TRISF2    // Pin 34 (RF2)
#define SPI1_MISO_PORT PORTFbits.RF2

#define SD_CS_TRIS     TRISGbits.TRISG9    // Pin 8 (RG9)
#define SD_CS_LAT      LATGbits.LATG9

#define LCD_CS_TRIS    TRISDbits.TRISD3    // Pin 51 (RD3)
#define LCD_CS_LAT     LATDbits.LATD3
#define LCD_A0_TRIS    TRISDbits.TRISD4    // Pin 52 (RD4)
#define LCD_A0_LAT     LATDbits.LATD4
#define LCD_RST_TRIS   TRISDbits.TRISD5    // Pin 53 (RD5)
#define LCD_RST_LAT    LATDbits.LATD5
#define LCD_BL_TRIS    TRISDbits.TRISD6    // Pin 54 (RD6)
#define LCD_BL_LAT     LATDbits.LATD6

// ============================================================================
// 2. BUFORY AUDIO, EKRANU LCD ORAZ ZMIENNE CZASU (Timer1)
// ============================================================================
#define SECTOR_SIZE       512
#define DMA_WORDS_PER_BUF 508
#define RING_BUF_WORDS    4096
#define RING_BUF_MASK     (RING_BUF_WORDS - 1)
#define LCD_BUF_SIZE      1024

volatile uint16_t dma_buf_A[DMA_WORDS_PER_BUF] __attribute__((space(dma)));
volatile uint16_t dma_buf_B[DMA_WORDS_PER_BUF] __attribute__((space(dma)));
volatile uint16_t spi2_dummy_rx __attribute__((space(dma)));

volatile uint16_t ring_buf[RING_BUF_WORDS];
volatile uint16_t ring_head = 0;
volatile uint16_t ring_tail = 0;

uint8_t lcd_buffer[LCD_BUF_SIZE];
uint8_t sector_buf[SECTOR_SIZE];
volatile uint8_t spi1_slow_mode = 1;

uint32_t fat_start_lba = 0;
uint32_t data_start_lba = 0;
uint32_t root_cluster = 2;
uint8_t  sectors_per_cluster = 0;

// Zegar odtwarzania (aktualizowany co 250 ms przez Timer1)
volatile uint16_t play_ticks_250ms = 0; // 4 ticki = 1 sekunda
volatile uint16_t play_seconds = 0;
volatile uint8_t  ui_refresh_needed = 1;

// ============================================================================
// 3. ZEGAR PLL (36.864 MIPS) & SPRZ?TOWY STOPER Timer1 (250 ms)
// ============================================================================
void Clock_Init(void) {
    __builtin_write_OSCCONL(OSCCON & ~0x02);
    CLKDIVbits.PLLPRE = 2;      // N1 = 4 -> 6.144 MHz
    PLLFBD = 22;                // M  = 24 -> 147.456 MHz
    CLKDIVbits.PLLPOST = 0;     // N2 = 2 -> Fcy = 36.864 MHz
    __builtin_write_OSCCONH(0x03);
    __builtin_write_OSCCONL(OSCCON | 0x01);
    while (OSCCONbits.COSC != 0b011 || OSCCONbits.LOCK != 1);
}

void Timer1_UI_Init(void) {
    // Fcy = 36.864 MHz, Prescaler 1:256 -> 144 000 Hz
    // 144 000 / 4 = 36 000 cykli na dok?adnie 250 ms (0.25 s)!
    T1CON = 0;
    T1CONbits.TCKPS = 0b11;     // Prescaler 1:256
    PR1 = 36000 - 1;            // Okres = 250 ms
    TMR1 = 0;
    IFS0bits.T1IF = 0;
    IEC0bits.T1IE = 1;
    IPC0bits.T1IP = 2;          // Niski priorytet, by nie przeszkadza? audio
    T1CONbits.TON = 1;
}

void __attribute__((__interrupt__, no_auto_psv)) _T1Interrupt(void) {
    IFS0bits.T1IF = 0;
    play_ticks_250ms++;
    if ((play_ticks_250ms & 0x03) == 0) {
        play_seconds++;
    }
    ui_refresh_needed = 1;
}
// ============================================================================
// 4. STEROWNIK PCM1742KE & I2S + DMA0/DMA1
// ============================================================================
void PCM1742_WriteReg(uint8_t reg_addr, uint8_t data) {
    uint16_t frame = ((uint16_t)(reg_addr & 0x7F) << 8) | data;
    DAC_ML_LAT = 1; DAC_MC_LAT = 0;
    __delay32(20);
    DAC_ML_LAT = 0;
    for (int i = 15; i >= 0; i--) {
        DAC_MC_LAT = 0;
        DAC_MD_LAT = (frame >> i) & 0x01;
        __delay32(20);
        DAC_MC_LAT = 1;
        __delay32(20);
    }
    DAC_MC_LAT = 0; DAC_ML_LAT = 1;
    __delay32(20);
}

void PCM1742_Init(void) {
    DAC_MC_TRIS = 0; DAC_MD_TRIS = 0; DAC_ML_TRIS = 0;
    DAC_ML_LAT = 1; DAC_MC_LAT = 0;
    __delay32(2000000);

    PCM1742_WriteReg(16, 0xE8);
    PCM1742_WriteReg(17, 0xE8);
    PCM1742_WriteReg(18, 0x04);
    PCM1742_WriteReg(19, 0x00);
}

static inline void Fill_DMA_Buffer(volatile uint16_t *target_buf) {
    uint16_t tail = ring_tail;
    uint16_t head = ring_head;
    uint16_t available = (head - tail) & RING_BUF_MASK;

    if (available >= 254) {
        for (uint16_t i = 0; i < DMA_WORDS_PER_BUF; i += 4) {
            target_buf[i]     = ring_buf[tail];
            target_buf[i + 1] = 0x0000;
            tail = (tail + 1) & RING_BUF_MASK;

            target_buf[i + 2] = ring_buf[tail];
            target_buf[i + 3] = 0x0000;
            tail = (tail + 1) & RING_BUF_MASK;
        }
        ring_tail = tail;
    } else {
        for (uint16_t i = 0; i < DMA_WORDS_PER_BUF; i++) {
            target_buf[i] = 0x0000;
        }
    }
}

void I2S_DMA_Init(void) {
    TRISDbits.TRISD0 = 0; TRISDbits.TRISD1 = 0;
    TRISGbits.TRISG6 = 1; TRISGbits.TRISG8 = 0;

    SPI2STATbits.SPIEN = 0; SPI2STATbits.SPIROV = 0;
    SPI2CON1 = 0; SPI2CON1bits.MODE16 = 1; SPI2CON1bits.MSTEN = 0;
    SPI2CON1bits.CKP = 0; SPI2CON1bits.CKE = 0; SPI2CON1bits.SSEN = 0;
    SPI2CON2 = 0;

    DMA0CON = 0; DMA0CONbits.SIZE = 0; DMA0CONbits.DIR = 1;
    DMA0CONbits.AMODE = 0; DMA0CONbits.MODE = 2;
    DMA0REQ = 0x0021; DMA0PAD = (volatile unsigned int)&SPI2BUF;
    DMA0CNT = DMA_WORDS_PER_BUF - 1;
    DMA0STA = __builtin_dmaoffset(dma_buf_A);
    DMA0STB = __builtin_dmaoffset(dma_buf_B);

    DMA1CON = 0; DMA1CONbits.SIZE = 0; DMA1CONbits.DIR = 0;
    DMA1CONbits.AMODE = 1; DMA1CONbits.MODE = 0;
    DMA1REQ = 0x0021; DMA1PAD = (volatile unsigned int)&SPI2BUF;
    DMA1CNT = 0; DMA1STA = __builtin_dmaoffset(&spi2_dummy_rx);

    IFS0bits.DMA0IF = 0; IEC0bits.DMA0IE = 1; IPC1bits.DMA0IP = 5;

    T2CON = 0; PR2 = 11;
    OC1CON = 0; OC1CONbits.OCTSEL = 0; OC1R = 0; OC1RS = 6; OC1CONbits.OCM = 0b110;

    T3CON = 0; PR3 = 767;
    OC2CON = 0; OC2CONbits.OCTSEL = 1; OC2R = 0; OC2RS = 384; OC2CONbits.OCM = 0b110;

    TMR2 = 0; TMR3 = 768 - 13;

    Fill_DMA_Buffer(dma_buf_A);
    Fill_DMA_Buffer(dma_buf_B);

    DMA1CONbits.CHEN = 1; DMA0CONbits.CHEN = 1;
    SPI2STATbits.SPIEN = 1; DMA0REQbits.FORCE = 1;
    T2CONbits.TON = 1; T3CONbits.TON = 1;
}

void __attribute__((__interrupt__, no_auto_psv)) _DMA0Interrupt(void) {
    IFS0bits.DMA0IF = 0;
    if (DMACS1bits.PPST == 0) Fill_DMA_Buffer(dma_buf_B);
    else Fill_DMA_Buffer(dma_buf_A);
}

// ============================================================================
// 5. CZCIONKA ASCII TERMINAL 8x8 (Znaki 32..122 w RAM), ABSOLUTNY PO?ERACZ RAM!
// ============================================================================
const uint8_t font_ascii_8x8[91][8] = {
    {0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00}, // 32 ' '
    {0x00,0x00,0x00,0x5F,0x00,0x00,0x00,0x00}, // 33 '!'
    {0x00,0x00,0x07,0x00,0x07,0x00,0x00,0x00}, // 34 '"'
    {0x14,0x7F,0x14,0x7F,0x14,0x00,0x00,0x00}, // 35 '#'
    {0x24,0x2A,0x7F,0x2A,0x12,0x00,0x00,0x00}, // 36 '$'
    {0x23,0x13,0x08,0x64,0x62,0x00,0x00,0x00}, // 37 '%'
    {0x36,0x49,0x55,0x22,0x50,0x00,0x00,0x00}, // 38 '&'
    {0x00,0x00,0x05,0x03,0x00,0x00,0x00,0x00}, // 39 '''
    {0x00,0x1C,0x22,0x41,0x00,0x00,0x00,0x00}, // 40 '('
    {0x00,0x41,0x22,0x1C,0x00,0x00,0x00,0x00}, // 41 ')'
    {0x14,0x08,0x3E,0x08,0x14,0x00,0x00,0x00}, // 42 '*'
    {0x08,0x08,0x3E,0x08,0x08,0x00,0x00,0x00}, // 43 '+'
    {0x00,0x50,0x30,0x00,0x00,0x00,0x00,0x00}, // 44 ','
    {0x08,0x08,0x08,0x08,0x08,0x00,0x00,0x00}, // 45 '-'
    {0x00,0x60,0x60,0x00,0x00,0x00,0x00,0x00}, // 46 '.'
    {0x20,0x10,0x08,0x04,0x02,0x00,0x00,0x00}, // 47 '/'
    {0x3E,0x51,0x49,0x45,0x3E,0x00,0x00,0x00}, // 48 '0'
    {0x00,0x42,0x7F,0x40,0x00,0x00,0x00,0x00}, // 49 '1'
    {0x42,0x61,0x51,0x49,0x46,0x00,0x00,0x00}, // 50 '2'
    {0x21,0x41,0x45,0x4B,0x31,0x00,0x00,0x00}, // 51 '3'
    {0x18,0x14,0x12,0x7F,0x10,0x00,0x00,0x00}, // 52 '4'
    {0x27,0x45,0x45,0x45,0x39,0x00,0x00,0x00}, // 53 '5'
    {0x3C,0x4A,0x49,0x49,0x30,0x00,0x00,0x00}, // 54 '6'
    {0x01,0x71,0x09,0x05,0x03,0x00,0x00,0x00}, // 55 '7'
    {0x36,0x49,0x49,0x49,0x36,0x00,0x00,0x00}, // 56 '8'
    {0x06,0x49,0x49,0x29,0x1E,0x00,0x00,0x00}, // 57 '9'
    {0x00,0x36,0x36,0x00,0x00,0x00,0x00,0x00}, // 58 ':'
    {0x00,0x56,0x36,0x00,0x00,0x00,0x00,0x00}, // 59 ';'
    {0x08,0x14,0x22,0x41,0x00,0x00,0x00,0x00}, // 60 '<'
    {0x14,0x14,0x14,0x14,0x14,0x00,0x00,0x00}, // 61 '='
    {0x00,0x41,0x22,0x14,0x08,0x00,0x00,0x00}, // 62 '>'
    {0x02,0x01,0x51,0x09,0x06,0x00,0x00,0x00}, // 63 '?'
    {0x32,0x49,0x79,0x41,0x3E,0x00,0x00,0x00}, // 64 '@'
    {0x7E,0x11,0x11,0x11,0x7E,0x00,0x00,0x00}, // 65 'A'
    {0x7F,0x49,0x49,0x49,0x36,0x00,0x00,0x00}, // 66 'B'
    {0x3E,0x41,0x41,0x41,0x22,0x00,0x00,0x00}, // 67 'C'
    {0x7F,0x41,0x41,0x22,0x1C,0x00,0x00,0x00}, // 68 'D'
    {0x7F,0x49,0x49,0x49,0x41,0x00,0x00,0x00}, // 69 'E'
    {0x7F,0x09,0x09,0x09,0x01,0x00,0x00,0x00}, // 70 'F'
    {0x3E,0x41,0x49,0x49,0x7A,0x00,0x00,0x00}, // 71 'G'
    {0x7F,0x08,0x08,0x08,0x7F,0x00,0x00,0x00}, // 72 'H'
    {0x00,0x41,0x7F,0x41,0x00,0x00,0x00,0x00}, // 73 'I'
    {0x20,0x40,0x41,0x3F,0x01,0x00,0x00,0x00}, // 74 'J'
    {0x7F,0x08,0x14,0x22,0x41,0x00,0x00,0x00}, // 75 'K'
    {0x7F,0x40,0x40,0x40,0x40,0x00,0x00,0x00}, // 76 'L'
    {0x7F,0x02,0x0C,0x02,0x7F,0x00,0x00,0x00}, // 77 'M'
    {0x7F,0x04,0x08,0x10,0x7F,0x00,0x00,0x00}, // 78 'N'
    {0x3E,0x41,0x41,0x41,0x3E,0x00,0x00,0x00}, // 79 'O'
    {0x7F,0x09,0x09,0x09,0x06,0x00,0x00,0x00}, // 80 'P'
    {0x3E,0x41,0x51,0x21,0x5E,0x00,0x00,0x00}, // 81 'Q'
    {0x7F,0x09,0x19,0x29,0x46,0x00,0x00,0x00}, // 82 'R'
    {0x46,0x49,0x49,0x49,0x31,0x00,0x00,0x00}, // 83 'S'
    {0x01,0x01,0x7F,0x01,0x01,0x00,0x00,0x00}, // 84 'T'
    {0x3F,0x40,0x40,0x40,0x3F,0x00,0x00,0x00}, // 85 'U'
    {0x1F,0x20,0x40,0x20,0x1F,0x00,0x00,0x00}, // 86 'V'
    {0x3F,0x40,0x38,0x40,0x3F,0x00,0x00,0x00}, // 87 'W'
    {0x63,0x14,0x08,0x14,0x63,0x00,0x00,0x00}, // 88 'X'
    {0x07,0x08,0x70,0x08,0x07,0x00,0x00,0x00}, // 89 'Y'
    {0x61,0x51,0x49,0x45,0x43,0x00,0x00,0x00}, // 90 'Z'
    {0x00,0x7F,0x41,0x41,0x00,0x00,0x00,0x00}, // 91 '['
    {0x02,0x04,0x08,0x10,0x20,0x00,0x00,0x00}, // 92 '\'
    {0x00,0x41,0x41,0x7F,0x00,0x00,0x00,0x00}, // 93 ']'
    {0x04,0x02,0x01,0x02,0x04,0x00,0x00,0x00}, // 94 '^'
    {0x40,0x40,0x40,0x40,0x40,0x00,0x00,0x00}, // 95 '_'
    {0x00,0x01,0x02,0x04,0x00,0x00,0x00,0x00}, // 96 '`'
    {0x20,0x54,0x54,0x54,0x78,0x00,0x00,0x00}, // 97 'a'
    {0x7F,0x48,0x44,0x44,0x38,0x00,0x00,0x00}, // 98 'b'
    {0x38,0x44,0x44,0x44,0x20,0x00,0x00,0x00}, // 99 'c'
    {0x38,0x44,0x44,0x48,0x7F,0x00,0x00,0x00}, // 100 'd'
    {0x38,0x54,0x54,0x54,0x18,0x00,0x00,0x00}, // 101 'e'
    {0x08,0x7E,0x09,0x01,0x02,0x00,0x00,0x00}, // 102 'f'
    {0x0C,0x52,0x52,0x52,0x3E,0x00,0x00,0x00}, // 103 'g'
    {0x7F,0x08,0x04,0x04,0x78,0x00,0x00,0x00}, // 104 'h'
    {0x00,0x44,0x7D,0x40,0x00,0x00,0x00,0x00}, // 105 'i'
    {0x20,0x40,0x44,0x3D,0x00,0x00,0x00,0x00}, // 106 'j'
    {0x7F,0x10,0x28,0x44,0x00,0x00,0x00,0x00}, // 107 'k'
    {0x00,0x41,0x7F,0x40,0x00,0x00,0x00,0x00}, // 108 'l'
    {0x7C,0x04,0x18,0x04,0x78,0x00,0x00,0x00}, // 109 'm'
    {0x7C,0x08,0x04,0x04,0x78,0x00,0x00,0x00}, // 110 'n'
    {0x38,0x44,0x44,0x44,0x38,0x00,0x00,0x00}, // 111 'o'
    {0x7C,0x14,0x14,0x14,0x08,0x00,0x00,0x00}, // 112 'p'
    {0x08,0x14,0x14,0x18,0x7C,0x00,0x00,0x00}, // 113 'q'
    {0x7C,0x08,0x04,0x04,0x08,0x00,0x00,0x00}, // 114 'r'
    {0x48,0x54,0x54,0x54,0x20,0x00,0x00,0x00}, // 115 's'
    {0x04,0x3F,0x44,0x40,0x20,0x00,0x00,0x00}, // 116 't'
    {0x3C,0x40,0x40,0x20,0x7C,0x00,0x00,0x00}, // 117 'u'
    {0x1C,0x20,0x40,0x20,0x1C,0x00,0x00,0x00}, // 118 'v'
    {0x3C,0x40,0x30,0x40,0x3C,0x00,0x00,0x00}, // 119 'w'
    {0x44,0x28,0x10,0x28,0x44,0x00,0x00,0x00}, // 120 'x'
    {0x0C,0x50,0x50,0x50,0x3C,0x00,0x00,0x00}, // 121 'y'
    {0x44,0x64,0x54,0x4C,0x44,0x00,0x00,0x00}  // 122 'z'
};

static inline void LCD_SPI_Byte(uint8_t data) {
    SPI1_MOSI_LAT = (data & 0x80) ? 1 : 0; SPI1_SCK_LAT = 1; __asm__("nop"); SPI1_SCK_LAT = 0;
    SPI1_MOSI_LAT = (data & 0x40) ? 1 : 0; SPI1_SCK_LAT = 1; __asm__("nop"); SPI1_SCK_LAT = 0;
    SPI1_MOSI_LAT = (data & 0x20) ? 1 : 0; SPI1_SCK_LAT = 1; __asm__("nop"); SPI1_SCK_LAT = 0;
    SPI1_MOSI_LAT = (data & 0x10) ? 1 : 0; SPI1_SCK_LAT = 1; __asm__("nop"); SPI1_SCK_LAT = 0;
    SPI1_MOSI_LAT = (data & 0x08) ? 1 : 0; SPI1_SCK_LAT = 1; __asm__("nop"); SPI1_SCK_LAT = 0;
    SPI1_MOSI_LAT = (data & 0x04) ? 1 : 0; SPI1_SCK_LAT = 1; __asm__("nop"); SPI1_SCK_LAT = 0;
    SPI1_MOSI_LAT = (data & 0x02) ? 1 : 0; SPI1_SCK_LAT = 1; __asm__("nop"); SPI1_SCK_LAT = 0;
    SPI1_MOSI_LAT = (data & 0x01) ? 1 : 0; SPI1_SCK_LAT = 1; __asm__("nop"); SPI1_SCK_LAT = 0;
}

void LCD_SendCmd(uint8_t cmd) {
    SD_CS_LAT = 1;
    LCD_A0_LAT = 0;
    LCD_CS_LAT = 0;
    LCD_SPI_Byte(cmd);
    LCD_CS_LAT = 1;
}

void LCD_Init(void) {
    LCD_CS_TRIS = 0; LCD_CS_LAT = 1;
    LCD_A0_TRIS = 0; LCD_A0_LAT = 0;
    LCD_RST_TRIS = 0; LCD_RST_LAT = 1;
    LCD_BL_TRIS = 0; LCD_BL_LAT = 0;

    LCD_RST_LAT = 0; __delay32(400000);
    LCD_RST_LAT = 1; __delay32(400000);

    LCD_SendCmd(0xE2); __delay32(200000);
    LCD_SendCmd(0xA2);
    LCD_SendCmd(0xA0);
    LCD_SendCmd(0xC8);
    LCD_SendCmd(0x2F); __delay32(200000);
    LCD_SendCmd(0x25); // Dzielnik rezystorowy
    LCD_SendCmd(0x81);
    LCD_SendCmd(0x1C); // Kontrast
    LCD_SendCmd(0x40);
    LCD_SendCmd(0xA6);
    LCD_SendCmd(0xAF);
    // w razie potrzeby LEKKO manipuluj warto?ci? dzielnika (+/-1)

    memset(lcd_buffer, 0x00, LCD_BUF_SIZE);
    LCD_BL_LAT = 1;
}

void LCD_SetPixel(int16_t x, int16_t y, uint8_t color) {
    if (x < 0 || x >= 128 || y < 0 || y >= 64) return;
    uint16_t idx = (uint16_t)(y >> 3) * 128 + x;
    if (color) lcd_buffer[idx] |= (1 << (y & 7));
    else       lcd_buffer[idx] &= ~(1 << (y & 7));
}

void LCD_DrawChar(int16_t x, int16_t y, char c, uint8_t scale) {
    if (c < 32 || c > 122) c = ' ';
    uint8_t idx = (uint8_t)(c - 32);
    for (uint8_t col = 0; col < 6; col++) {
        uint8_t line = font_ascii_8x8[idx][col];
        for (uint8_t row = 0; row < 8; row++) {
            if (line & (1 << row)) {
                for (uint8_t dx = 0; dx < scale; dx++) {
                    for (uint8_t dy = 0; dy < scale; dy++) {
                        LCD_SetPixel(x + col * scale + dx, y + row * scale + dy, 1);
                    }
                }
            }
        }
    }
}

void LCD_DrawString(int16_t x, int16_t y, const char *str, uint8_t scale) {
    while (*str) {
        LCD_DrawChar(x, y, *str++, scale);
        x += 6 * scale;
    }
}

void LCD_Update(void) {
    SD_CS_LAT = 1;
    for (uint8_t page = 0; page < 8; page++) {
        LCD_SendCmd(0xB0 | page);
        LCD_SendCmd(0x10);
        LCD_SendCmd(0x00);

        LCD_A0_LAT = 1;
        LCD_CS_LAT = 0;
        uint16_t offset = (uint16_t)page * 128;
        for (uint8_t col = 0; col < 128; col++) {
            LCD_SPI_Byte(lcd_buffer[offset + col]);
        }
        LCD_CS_LAT = 1;
    }
}
// ============================================================================
// 6. STEROWNIK KARTY SDHC & PARSER FAT32
// ============================================================================
void SPI1_Init_Slow(void) {
    LCD_CS_TRIS = 0; LCD_CS_LAT = 1;
    SD_CS_TRIS = 0;  SD_CS_LAT = 1;
    SPI1_SCK_TRIS = 0; SPI1_SCK_LAT = 0;
    SPI1_MOSI_TRIS = 0; SPI1_MOSI_LAT = 1;
    SPI1_MISO_TRIS = 1;
    spi1_slow_mode = 1;
}

uint8_t SPI1_Transfer(uint8_t data) {
    uint8_t rx = 0;
    if (spi1_slow_mode) {
        for (uint8_t bit = 0x80; bit > 0; bit >>= 1) {
            SPI1_MOSI_LAT = (data & bit) ? 1 : 0;
            __delay32(100);
            SPI1_SCK_LAT = 1;
            rx <<= 1;
            if (SPI1_MISO_PORT) rx |= 1;
            __delay32(100);
            SPI1_SCK_LAT = 0;
        }
    } else {
        for (uint8_t bit = 0x80; bit > 0; bit >>= 1) {
            SPI1_MOSI_LAT = (data & bit) ? 1 : 0;
            __asm__("nop"); __asm__("nop"); __asm__("nop");
            SPI1_SCK_LAT = 1;
            __asm__("nop"); __asm__("nop"); __asm__("nop");
            rx <<= 1;
            if (SPI1_MISO_PORT) rx |= 1;
            SPI1_SCK_LAT = 0;
        }
    }
    return rx;
}

uint8_t SD_SendCmd(uint8_t cmd, uint32_t arg, uint8_t crc) {
    uint8_t res;
    SPI1_Transfer(0xFF);
    SPI1_Transfer(0x40 | cmd);
    SPI1_Transfer((uint8_t)(arg >> 24));
    SPI1_Transfer((uint8_t)(arg >> 16));
    SPI1_Transfer((uint8_t)(arg >> 8));
    SPI1_Transfer((uint8_t)arg);
    SPI1_Transfer(crc);
    for (uint8_t i = 0; i < 16; i++) {
        res = SPI1_Transfer(0xFF);
        if ((res & 0x80) == 0) return res;
    }
    return 0xFF;
}

uint8_t SD_Init(void) {
    uint8_t res = 0xFF;
    uint16_t retry;
    SPI1_Init_Slow();
    for (uint8_t i = 0; i < 16; i++) SPI1_Transfer(0xFF);

    for (uint8_t attempt = 0; attempt < 50; attempt++) {
        SD_CS_LAT = 0;
        res = SD_SendCmd(0, 0, 0x95);
        SD_CS_LAT = 1;
        SPI1_Transfer(0xFF);
        if (res == 0x01) break;
    }
    if (res != 0x01) return 0;

    SD_CS_LAT = 0;
    res = SD_SendCmd(8, 0x000001AA, 0x87);
    for (uint8_t i = 0; i < 4; i++) SPI1_Transfer(0xFF);
    SD_CS_LAT = 1;
    SPI1_Transfer(0xFF);
    if (res != 0x01) return 0;

    retry = 3000;
    do {
        SD_CS_LAT = 0; SD_SendCmd(55, 0, 0x65); SD_CS_LAT = 1; SPI1_Transfer(0xFF);
        SD_CS_LAT = 0; res = SD_SendCmd(41, 0x40000000, 0x77); SD_CS_LAT = 1; SPI1_Transfer(0xFF);
        retry--;
    } while (res != 0x00 && retry > 0);
    if (retry == 0) return 0;

    spi1_slow_mode = 0;
    return 1;
}

uint8_t SD_ReadSector(uint32_t sector, uint8_t *buff) {
    uint8_t token;
    uint16_t retry = 10000;
    SD_CS_LAT = 0;
    if (SD_SendCmd(17, sector, 0xFF) != 0x00) { SD_CS_LAT = 1; return 0; }
    do { token = SPI1_Transfer(0xFF); retry--; } while (token == 0xFF && retry > 0);
    if (token != 0xFE) { SD_CS_LAT = 1; return 0; }

    SPI1_MOSI_LAT = 1;
    for (uint16_t i = 0; i < SECTOR_SIZE; i++) {
        uint8_t rx = 0;
        SPI1_SCK_LAT = 1; __asm__("nop"); __asm__("nop"); __asm__("nop"); if (SPI1_MISO_PORT) rx |= 0x80; SPI1_SCK_LAT = 0;
        SPI1_SCK_LAT = 1; __asm__("nop"); __asm__("nop"); __asm__("nop"); if (SPI1_MISO_PORT) rx |= 0x40; SPI1_SCK_LAT = 0;
        SPI1_SCK_LAT = 1; __asm__("nop"); __asm__("nop"); __asm__("nop"); if (SPI1_MISO_PORT) rx |= 0x20; SPI1_SCK_LAT = 0;
        SPI1_SCK_LAT = 1; __asm__("nop"); __asm__("nop"); __asm__("nop"); if (SPI1_MISO_PORT) rx |= 0x10; SPI1_SCK_LAT = 0;
        SPI1_SCK_LAT = 1; __asm__("nop"); __asm__("nop"); __asm__("nop"); if (SPI1_MISO_PORT) rx |= 0x08; SPI1_SCK_LAT = 0;
        SPI1_SCK_LAT = 1; __asm__("nop"); __asm__("nop"); __asm__("nop"); if (SPI1_MISO_PORT) rx |= 0x04; SPI1_SCK_LAT = 0;
        SPI1_SCK_LAT = 1; __asm__("nop"); __asm__("nop"); __asm__("nop"); if (SPI1_MISO_PORT) rx |= 0x02; SPI1_SCK_LAT = 0;
        SPI1_SCK_LAT = 1; __asm__("nop"); __asm__("nop"); __asm__("nop"); if (SPI1_MISO_PORT) rx |= 0x01; SPI1_SCK_LAT = 0;
        *(buff + i) = rx;
    }

    SPI1_Transfer(0xFF); SPI1_Transfer(0xFF);
    SD_CS_LAT = 1;
    SPI1_Transfer(0xFF);
    return 1;
}

uint16_t Read16(const uint8_t *p) { return (uint16_t)(*p) | ((uint16_t)(*(p + 1)) << 8); }
uint32_t Read32(const uint8_t *p) { return (uint32_t)(*p) | ((uint32_t)(*(p + 1)) << 8) | ((uint32_t)(*(p + 2)) << 16) | ((uint32_t)(*(p + 3)) << 24); }

uint8_t FAT32_Mount(void) {
    if (!SD_ReadSector(0, sector_buf)) return 0;
    uint32_t part_lba = 0;
    if (*sector_buf != 0xEB && *sector_buf != 0xE9) {
        part_lba = Read32(sector_buf + 446 + 8);
        if (!SD_ReadSector(part_lba, sector_buf)) return 0;
    }

    uint16_t reserved_sectors = Read16(sector_buf + 14);
    uint8_t  num_fats         = *(sector_buf + 16);
    uint32_t fat_size_sectors = Read32(sector_buf + 36);
    sectors_per_cluster       = *(sector_buf + 13);
    root_cluster              = Read32(sector_buf + 44);

    fat_start_lba  = part_lba + reserved_sectors;
    data_start_lba = fat_start_lba + (num_fats * fat_size_sectors);
    return 1;
}

uint32_t ClusterToLBA(uint32_t cluster) {
    return data_start_lba + ((cluster - 2) * sectors_per_cluster);
}

uint32_t GetNextCluster(uint32_t current_cluster) {
    uint32_t fat_offset = current_cluster * 4;
    uint32_t fat_sector = fat_start_lba + (fat_offset / SECTOR_SIZE);
    uint16_t entry_offset = fat_offset % SECTOR_SIZE;
    if (!SD_ReadSector(fat_sector, sector_buf)) return 0x0FFFFFFF;
    return Read32(sector_buf + entry_offset) & 0x0FFFFFFF;
}

uint8_t FAT32_FindTestWav(uint32_t *first_cluster, uint32_t *file_size) {
    uint32_t root_lba = ClusterToLBA(root_cluster);
    for (uint8_t s = 0; s < sectors_per_cluster; s++) {
        if (!SD_ReadSector(root_lba + s, sector_buf)) return 0;
        for (uint16_t off = 0; off < SECTOR_SIZE; off += 32) {
            uint8_t first_char = *(sector_buf + off);
            if (first_char == 0x00) return 0;
            if (first_char == 0xE5) continue;
            if (memcmp(sector_buf + off, "TEST    WAV", 11) == 0) {
                uint32_t hi = Read16(sector_buf + off + 20);
                uint32_t lo = Read16(sector_buf + off + 26);
                *first_cluster = (hi << 16) | lo;
                *file_size = Read32(sector_buf + off + 28);
                return 1;
            }
        }
    }
    return 0;
}
// ============================================================================
// 7. AKTUALIZACJA INTERFEJSU LCD - DESKTOP
// ============================================================================
int16_t scroll_offset = 0;
uint8_t last_track = 255;

void UI_UpdatePlayer(uint32_t bytes_played, uint32_t total_bytes) {
    memset(lcd_buffer, 0x00, LCD_BUF_SIZE);

    // 1. Ramka 1 px wokó? ekranu
    for (uint8_t x = 0; x < 128; x++) {
        LCD_SetPixel(x, 0, 1);
        LCD_SetPixel(x, 63, 1);
    }
    for (uint8_t y = 0; y < 64; y++) {
        LCD_SetPixel(0, y, 1);
        LCD_SetPixel(127, y, 1);
    }

    LCD_DrawString(16, 3, "ELEKTRON", 2);
    LCD_DrawString(5, 24, "Odtwarzanie:", 1);
    uint16_t sec = play_seconds;
    uint8_t track = 0;
    const char *title = "TEST.WAV";
/*
    if (sec >= 400) { // Od 06:40 (400 s) do ko?ca
        track = 2;
        title = "Ace of Base - Beautiful Life";
    } else if (sec >= 242) { // Od 04:02 (242 s) do 06:40
        track = 1;
        title = "E-Rotic - Max Don't Have Sex with Your Ex";
    }
*/

    if (track != last_track) {
        last_track = track;
        scroll_offset = 0;
    }

    // P?ynne przewijanie tytu?u co 250 ms
    int16_t text_px = (int16_t)strlen(title) * 6;
    LCD_DrawString(5 - scroll_offset, 37, title, 1);
    scroll_offset += 2;
    if (scroll_offset > text_px + 20) {
        scroll_offset = -120;
    }

    // Czyszczenie lewej i prawej kraw?dzi ramki (?eby przewijany napis nie przecina? ramki)
    for (uint8_t y = 36; y < 46; y++) {
        LCD_SetPixel(0, y, 1); LCD_SetPixel(1, y, 0); LCD_SetPixel(2, y, 0);
        LCD_SetPixel(125, y, 0); LCD_SetPixel(126, y, 0); LCD_SetPixel(127, y, 1);
    }

    // 5. Zegarek czasu rzeczywistego MM:SS (y=51) + Pasek post?pu
    char time_str[6];
    uint16_t mins = sec / 60;
    uint16_t secs = sec % 60;
    *(time_str + 0) = '0' + (mins / 10);
    *(time_str + 1) = '0' + (mins % 10);
    *(time_str + 2) = ':';
    *(time_str + 3) = '0' + (secs / 10);
    *(time_str + 4) = '0' + (secs % 10);
    *(time_str + 5) = '\0';
    LCD_DrawString(5, 51, time_str, 1);

    // Pasek post?pu obok zegarka (x=42..122, y=52..57)
    for (uint8_t x = 42; x <= 122; x++) {
        LCD_SetPixel(x, 52, 1);
        LCD_SetPixel(x, 57, 1);
    }
    for (uint8_t y = 53; y <= 56; y++) {
        LCD_SetPixel(42, y, 1);
        LCD_SetPixel(122, y, 1);
    }

    if (total_bytes > 0) {
        uint8_t fill_w = (uint8_t)(((uint64_t)bytes_played * 78) / total_bytes);
        if (fill_w > 78) fill_w = 78;
        for (uint8_t x = 0; x < fill_w; x++) {
            LCD_SetPixel(44 + x, 54, 1);
            LCD_SetPixel(44 + x, 55, 1);
        }
    }

    LCD_Update();
}

// ============================================================================
// 8. MAIN
// ============================================================================
int main(void) {
    AD1PCFGL = 0xFFFF;
    AD2PCFGL = 0xFFFF;

    AMP_MUTE_TRIS = 0;
    AMP_MUTE_LAT = 0;

    Clock_Init();
    PCM1742_Init();

    if (!SD_Init() || !FAT32_Mount()) {
        while (1);
    }

    LCD_Init();
    Timer1_UI_Init();

    uint32_t start_cluster = 0, total_size = 0;
    if (!FAT32_FindTestWav(&start_cluster, &total_size)) {
        while (1) {
            AMP_MUTE_LAT ^= 1;
            __delay32(10000000);
        }
    }

    I2S_DMA_Init();
    __delay32(4000000);
    AMP_MUTE_LAT = 1;

    while (1) {
        uint32_t cur_cluster = start_cluster;
        uint32_t bytes_left = total_size;
        uint8_t header_skipped = 0;

        play_ticks_250ms = 0;
        play_seconds = 0;
        ui_refresh_needed = 1;

        while (cur_cluster < 0x0FFFFFF8 && bytes_left > 0) {
            uint32_t lba = ClusterToLBA(cur_cluster);

            for (uint8_t s = 0; s < sectors_per_cluster && bytes_left > 0; s++) {
                if (ui_refresh_needed) {
                    ui_refresh_needed = 0;
                    UI_UpdatePlayer(total_size - bytes_left, total_size);
                }

                SD_ReadSector(lba + s, sector_buf);

                uint16_t start_byte = 0;
                if (!header_skipped) {
                    start_byte = 44;
                    header_skipped = 1;
                }

                for (uint16_t i = start_byte; i + 1 < SECTOR_SIZE && bytes_left >= 2; i += 2) {
                    uint16_t sample_word = Read16(sector_buf + i);
                    bytes_left -= 2;

                    uint16_t next_head = (ring_head + 1) & RING_BUF_MASK;
                    while (next_head == ring_tail) {
                        if (ui_refresh_needed) {
                            ui_refresh_needed = 0;
                            UI_UpdatePlayer(total_size - bytes_left, total_size);
                        }
                    }

                    ring_buf[ring_head] = sample_word;
                    ring_head = next_head;
                }
            }
            cur_cluster = GetNextCluster(cur_cluster);
        }
    }
    return 0;
}
