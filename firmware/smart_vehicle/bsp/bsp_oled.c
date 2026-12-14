#include "bsp_oled.h"
#include <stdio.h>
#include <stddef.h>

/*
 * 6×8 ASCII字库。
 * 范围：0x20（空格）到0x7E（~）
 *
 * 每个字符占6字节：
 * 前5字节为字形，最后1字节留空作为字符间距。
 */
static const uint8_t OLED_Font6x8[][6] =
{
    {0x00,0x00,0x00,0x00,0x00,0x00}, /* space */
    {0x00,0x00,0x5F,0x00,0x00,0x00}, /* ! */
    {0x00,0x07,0x00,0x07,0x00,0x00}, /* " */
    {0x14,0x7F,0x14,0x7F,0x14,0x00}, /* # */
    {0x24,0x2A,0x7F,0x2A,0x12,0x00}, /* $ */
    {0x23,0x13,0x08,0x64,0x62,0x00}, /* % */
    {0x36,0x49,0x55,0x22,0x50,0x00}, /* & */
    {0x00,0x05,0x03,0x00,0x00,0x00}, /* ' */
    {0x00,0x1C,0x22,0x41,0x00,0x00}, /* ( */
    {0x00,0x41,0x22,0x1C,0x00,0x00}, /* ) */
    {0x14,0x08,0x3E,0x08,0x14,0x00}, /* * */
    {0x08,0x08,0x3E,0x08,0x08,0x00}, /* + */
    {0x00,0x50,0x30,0x00,0x00,0x00}, /* , */
    {0x08,0x08,0x08,0x08,0x08,0x00}, /* - */
    {0x00,0x60,0x60,0x00,0x00,0x00}, /* . */
    {0x20,0x10,0x08,0x04,0x02,0x00}, /* / */

    {0x3E,0x51,0x49,0x45,0x3E,0x00}, /* 0 */
    {0x00,0x42,0x7F,0x40,0x00,0x00}, /* 1 */
    {0x42,0x61,0x51,0x49,0x46,0x00}, /* 2 */
    {0x21,0x41,0x45,0x4B,0x31,0x00}, /* 3 */
    {0x18,0x14,0x12,0x7F,0x10,0x00}, /* 4 */
    {0x27,0x45,0x45,0x45,0x39,0x00}, /* 5 */
    {0x3C,0x4A,0x49,0x49,0x30,0x00}, /* 6 */
    {0x01,0x71,0x09,0x05,0x03,0x00}, /* 7 */
    {0x36,0x49,0x49,0x49,0x36,0x00}, /* 8 */
    {0x06,0x49,0x49,0x29,0x1E,0x00}, /* 9 */

    {0x00,0x36,0x36,0x00,0x00,0x00}, /* : */
    {0x00,0x56,0x36,0x00,0x00,0x00}, /* ; */
    {0x08,0x14,0x22,0x41,0x00,0x00}, /* < */
    {0x14,0x14,0x14,0x14,0x14,0x00}, /* = */
    {0x00,0x41,0x22,0x14,0x08,0x00}, /* > */
    {0x02,0x01,0x51,0x09,0x06,0x00}, /* ? */
    {0x32,0x49,0x79,0x41,0x3E,0x00}, /* @ */

    {0x7E,0x11,0x11,0x11,0x7E,0x00}, /* A */
    {0x7F,0x49,0x49,0x49,0x36,0x00}, /* B */
    {0x3E,0x41,0x41,0x41,0x22,0x00}, /* C */
    {0x7F,0x41,0x41,0x22,0x1C,0x00}, /* D */
    {0x7F,0x49,0x49,0x49,0x41,0x00}, /* E */
    {0x7F,0x09,0x09,0x09,0x01,0x00}, /* F */
    {0x3E,0x41,0x49,0x49,0x7A,0x00}, /* G */
    {0x7F,0x08,0x08,0x08,0x7F,0x00}, /* H */
    {0x00,0x41,0x7F,0x41,0x00,0x00}, /* I */
    {0x20,0x40,0x41,0x3F,0x01,0x00}, /* J */
    {0x7F,0x08,0x14,0x22,0x41,0x00}, /* K */
    {0x7F,0x40,0x40,0x40,0x40,0x00}, /* L */
    {0x7F,0x02,0x0C,0x02,0x7F,0x00}, /* M */
    {0x7F,0x04,0x08,0x10,0x7F,0x00}, /* N */
    {0x3E,0x41,0x41,0x41,0x3E,0x00}, /* O */
    {0x7F,0x09,0x09,0x09,0x06,0x00}, /* P */
    {0x3E,0x41,0x51,0x21,0x5E,0x00}, /* Q */
    {0x7F,0x09,0x19,0x29,0x46,0x00}, /* R */
    {0x46,0x49,0x49,0x49,0x31,0x00}, /* S */
    {0x01,0x01,0x7F,0x01,0x01,0x00}, /* T */
    {0x3F,0x40,0x40,0x40,0x3F,0x00}, /* U */
    {0x1F,0x20,0x40,0x20,0x1F,0x00}, /* V */
    {0x3F,0x40,0x38,0x40,0x3F,0x00}, /* W */
    {0x63,0x14,0x08,0x14,0x63,0x00}, /* X */
    {0x07,0x08,0x70,0x08,0x07,0x00}, /* Y */
    {0x61,0x51,0x49,0x45,0x43,0x00}, /* Z */

    {0x00,0x7F,0x41,0x41,0x00,0x00}, /* [ */
    {0x02,0x04,0x08,0x10,0x20,0x00}, /* \ */
    {0x00,0x41,0x41,0x7F,0x00,0x00}, /* ] */
    {0x04,0x02,0x01,0x02,0x04,0x00}, /* ^ */
    {0x40,0x40,0x40,0x40,0x40,0x00}, /* _ */
    {0x00,0x01,0x02,0x04,0x00,0x00}, /* ` */

    {0x20,0x54,0x54,0x54,0x78,0x00}, /* a */
    {0x7F,0x48,0x44,0x44,0x38,0x00}, /* b */
    {0x38,0x44,0x44,0x44,0x20,0x00}, /* c */
    {0x38,0x44,0x44,0x48,0x7F,0x00}, /* d */
    {0x38,0x54,0x54,0x54,0x18,0x00}, /* e */
    {0x08,0x7E,0x09,0x01,0x02,0x00}, /* f */
    {0x0C,0x52,0x52,0x52,0x3E,0x00}, /* g */
    {0x7F,0x08,0x04,0x04,0x78,0x00}, /* h */
    {0x00,0x44,0x7D,0x40,0x00,0x00}, /* i */
    {0x20,0x40,0x44,0x3D,0x00,0x00}, /* j */
    {0x7F,0x10,0x28,0x44,0x00,0x00}, /* k */
    {0x00,0x41,0x7F,0x40,0x00,0x00}, /* l */
    {0x7C,0x04,0x18,0x04,0x78,0x00}, /* m */
    {0x7C,0x08,0x04,0x04,0x78,0x00}, /* n */
    {0x38,0x44,0x44,0x44,0x38,0x00}, /* o */
    {0x7C,0x14,0x14,0x14,0x08,0x00}, /* p */
    {0x08,0x14,0x14,0x18,0x7C,0x00}, /* q */
    {0x7C,0x08,0x04,0x04,0x08,0x00}, /* r */
    {0x48,0x54,0x54,0x54,0x20,0x00}, /* s */
    {0x04,0x3F,0x44,0x40,0x20,0x00}, /* t */
    {0x3C,0x40,0x40,0x20,0x7C,0x00}, /* u */
    {0x1C,0x20,0x40,0x20,0x1C,0x00}, /* v */
    {0x3C,0x40,0x30,0x40,0x3C,0x00}, /* w */
    {0x44,0x28,0x10,0x28,0x44,0x00}, /* x */
    {0x0C,0x50,0x50,0x50,0x3C,0x00}, /* y */
    {0x44,0x64,0x54,0x4C,0x44,0x00}, /* z */

    {0x00,0x08,0x36,0x41,0x00,0x00}, /* { */
    {0x00,0x00,0x7F,0x00,0x00,0x00}, /* | */
    {0x00,0x41,0x36,0x08,0x00,0x00}, /* } */
    {0x08,0x04,0x08,0x10,0x08,0x00}  /* ~ */
};

static void OLED_DC_High(void)
{
    HAL_GPIO_WritePin(
        OLED_DC_GPIO_PORT,
        OLED_DC_GPIO_PIN,
        GPIO_PIN_SET
    );
}

static void OLED_DC_Low(void)
{
    HAL_GPIO_WritePin(
        OLED_DC_GPIO_PORT,
        OLED_DC_GPIO_PIN,
        GPIO_PIN_RESET
    );
}

static void OLED_RST_High(void)
{
    HAL_GPIO_WritePin(
        OLED_RST_GPIO_PORT,
        OLED_RST_GPIO_PIN,
        GPIO_PIN_SET
    );
}

static void OLED_RST_Low(void)
{
    HAL_GPIO_WritePin(
        OLED_RST_GPIO_PORT,
        OLED_RST_GPIO_PIN,
        GPIO_PIN_RESET
    );
}

static void OLED_DIN_High(void)
{
    HAL_GPIO_WritePin(
        OLED_DIN_GPIO_PORT,
        OLED_DIN_GPIO_PIN,
        GPIO_PIN_SET
    );
}

static void OLED_DIN_Low(void)
{
    HAL_GPIO_WritePin(
        OLED_DIN_GPIO_PORT,
        OLED_DIN_GPIO_PIN,
        GPIO_PIN_RESET
    );
}

static void OLED_CLK_High(void)
{
    HAL_GPIO_WritePin(
        OLED_CLK_GPIO_PORT,
        OLED_CLK_GPIO_PIN,
        GPIO_PIN_SET
    );
}

static void OLED_CLK_Low(void)
{
    HAL_GPIO_WritePin(
        OLED_CLK_GPIO_PORT,
        OLED_CLK_GPIO_PIN,
        GPIO_PIN_RESET
    );
}

void OLED_WriteByte(
    uint8_t data,
    uint8_t data_or_command
)
{
    uint8_t bit_index;

    if (data_or_command == OLED_DATA)
    {
        OLED_DC_High();
    }
    else
    {
        OLED_DC_Low();
    }

    /*
     * MSB first，和官方OLED_WR_Byte()一致。
     */
    for (bit_index = 0U; bit_index < 8U; bit_index++)
    {
        OLED_CLK_Low();

        if ((data & 0x80U) != 0U)
        {
            OLED_DIN_High();
        }
        else
        {
            OLED_DIN_Low();
        }

        OLED_CLK_High();

        data <<= 1U;
    }

    OLED_DC_High();
}

void OLED_SetPosition(
    uint8_t x,
    uint8_t page
)
{
    if (x >= OLED_WIDTH)
    {
        x = OLED_WIDTH - 1U;
    }

    if (page >= OLED_PAGE_NUM)
    {
        page = OLED_PAGE_NUM - 1U;
    }

    OLED_WriteByte(
        (uint8_t)(0xB0U + page),
        OLED_CMD
    );

    OLED_WriteByte(
        (uint8_t)(x & 0x0FU),
        OLED_CMD
    );

    OLED_WriteByte(
        (uint8_t)(0x10U | (x >> 4U)),
        OLED_CMD
    );
}

void OLED_Fill(uint8_t data)
{
    uint8_t page;
    uint8_t column;

    for (page = 0U; page < OLED_PAGE_NUM; page++)
    {
        OLED_SetPosition(0U, page);

        for (column = 0U; column < OLED_WIDTH; column++)
        {
            OLED_WriteByte(
                data,
                OLED_DATA
            );
        }
    }
}

void OLED_Clear(void)
{
    OLED_Fill(0x00U);
}

void OLED_DisplayOn(void)
{
    OLED_WriteByte(0x8DU, OLED_CMD);
    OLED_WriteByte(0x14U, OLED_CMD);
    OLED_WriteByte(0xAFU, OLED_CMD);
}

void OLED_DisplayOff(void)
{
    OLED_WriteByte(0x8DU, OLED_CMD);
    OLED_WriteByte(0x10U, OLED_CMD);
    OLED_WriteByte(0xAEU, OLED_CMD);
}

void OLED_Init(void)
{
    /*
     * CubeMX已经完成GPIO初始化，
     * 此处只复位并初始化OLED控制器。
     */
    OLED_CLK_High();
    OLED_DIN_High();
    OLED_DC_High();

    OLED_RST_Low();
    HAL_Delay(100U);
    OLED_RST_High();
    HAL_Delay(100U);

    OLED_WriteByte(0xAEU, OLED_CMD); /* Display off */

    OLED_WriteByte(0xD5U, OLED_CMD); /* Clock divide */
    OLED_WriteByte(0x50U, OLED_CMD);

    OLED_WriteByte(0xA8U, OLED_CMD); /* Multiplex ratio */
    OLED_WriteByte(0x3FU, OLED_CMD);

    OLED_WriteByte(0xD3U, OLED_CMD); /* Display offset */
    OLED_WriteByte(0x00U, OLED_CMD);

    OLED_WriteByte(0x40U, OLED_CMD); /* Start line */

    OLED_WriteByte(0x8DU, OLED_CMD); /* Charge pump */
    OLED_WriteByte(0x14U, OLED_CMD);

    OLED_WriteByte(0x20U, OLED_CMD); /* Address mode */
    OLED_WriteByte(0x02U, OLED_CMD); /* Page addressing */

    OLED_WriteByte(0xA1U, OLED_CMD); /* Segment remap */

    /*
     * 官方源码使用0xC0。
     * 如果屏幕上下颠倒，可改为0xC8。
     */
    OLED_WriteByte(0xC8U, OLED_CMD);

    OLED_WriteByte(0xDAU, OLED_CMD); /* COM pins */
    OLED_WriteByte(0x12U, OLED_CMD);

    OLED_WriteByte(0x81U, OLED_CMD); /* Contrast */
    OLED_WriteByte(0xEFU, OLED_CMD);

    OLED_WriteByte(0xD9U, OLED_CMD); /* Pre-charge */
    OLED_WriteByte(0xF1U, OLED_CMD);

    OLED_WriteByte(0xDBU, OLED_CMD); /* VCOMH */
    OLED_WriteByte(0x30U, OLED_CMD);

    OLED_WriteByte(0xA4U, OLED_CMD); /* RAM display */
    OLED_WriteByte(0xA6U, OLED_CMD); /* Normal display */
    OLED_WriteByte(0xAFU, OLED_CMD); /* Display on */

    OLED_Clear();
}

void OLED_ShowChar(
    uint8_t x,
    uint8_t page,
    char character
)
{
    uint8_t index;
    uint8_t column;

    if ((character < ' ') || (character > '~'))
    {
        character = '?';
    }

    index = (uint8_t)(character - ' ');

    OLED_SetPosition(x, page);

    for (column = 0U; column < 6U; column++)
    {
        OLED_WriteByte(
            OLED_Font6x8[index][column],
            OLED_DATA
        );
    }
}

void OLED_ShowString(
    uint8_t x,
    uint8_t page,
    const char *string
)
{
    if (string == NULL)
    {
        return;
    }

    while (*string != '\0')
    {
        if ((uint16_t)x + 6U > OLED_WIDTH)
        {
            x = 0U;
            page++;

            if (page >= OLED_PAGE_NUM)
            {
                break;
            }
        }

        OLED_ShowChar(
            x,
            page,
            *string
        );

        x += 6U;
        string++;
    }
}

static uint32_t OLED_Pow10(uint8_t exponent)
{
    uint32_t result = 1U;

    while (exponent > 0U)
    {
        result *= 10U;
        exponent--;
    }

    return result;
}

void OLED_ShowUnsignedNumber(
    uint8_t x,
    uint8_t page,
    uint32_t number,
    uint8_t length
)
{
    uint8_t digit_index;
    uint8_t digit;
    uint8_t leading_zero = 1U;

    if (length == 0U)
    {
        return;
    }

    for (digit_index = 0U;
         digit_index < length;
         digit_index++)
    {
        digit = (uint8_t)(
            number /
            OLED_Pow10(
                (uint8_t)(length - digit_index - 1U)
            ) %
            10U
        );

        if ((digit == 0U) &&
            (leading_zero != 0U) &&
            (digit_index < length - 1U))
        {
            OLED_ShowChar(
                x,
                page,
                ' '
            );
        }
        else
        {
            leading_zero = 0U;

            OLED_ShowChar(
                x,
                page,
                (char)('0' + digit)
            );
        }

        x += 6U;
    }
}

void OLED_ShowSignedNumber(
    uint8_t x,
    uint8_t page,
    int32_t number,
    uint8_t length
)
{
    uint32_t absolute_value;

    if (number < 0)
    {
        OLED_ShowChar(
            x,
            page,
            '-'
        );

        /*
         * 避免直接-number可能导致INT32_MIN溢出。
         */
        absolute_value =
            (uint32_t)(-(number + 1)) + 1U;
    }
    else
    {
        OLED_ShowChar(
            x,
            page,
            '+'
        );

        absolute_value =
            (uint32_t)number;
    }

    OLED_ShowUnsignedNumber(
        (uint8_t)(x + 6U),
        page,
        absolute_value,
        length
    );
}
void OLED_ShowFloat(uint8_t x, uint8_t page, float number, uint8_t frac_len)
{
    char buffer[32];  // 足够容纳浮点数文本（包括符号、整数、小数点、小数和终止符）

    /* 限制小数位数，防止缓冲区溢出 */
    if (frac_len > 9U)
    {
        frac_len = 9U;
    }

    /*
     * 使用 sprintf 转换浮点数。
     * 格式 "%.*f" 表示小数位数由 frac_len 指定。
     * 正数不显示 '+'，负数自动显示 '-'。
     */
    sprintf(buffer, "%.*f", (int)frac_len, number);

    OLED_ShowString(x, page, buffer);
}

//显示固定字段

void OLED_ShowDetail()
{
	//显示标题
  OLED_ShowString(
    0,
    0,
    "SMART CAR"
);

//显示小车运动速度：m/s
OLED_ShowString(
    0,
    1,
    "A_Speed:"
);

OLED_ShowString(
    0,
    5,
    "B_Speed:"
);
OLED_ShowString(
    90,
    1,
    "m/s"
);
 OLED_ShowString(
    90,
    5,
    "m/s"
);

//显示电机的转速：rad/min
OLED_ShowString(
    0,
    2,
    "A_rpm:"
);

OLED_ShowString(
    0,
    6,
    "B_rpm:"
);
OLED_ShowString(
    90,
    2,
    "rad/m"
);
 OLED_ShowString(
    90,
    6,
    "rad/m"
);

//显示pwm
OLED_ShowString(
    0,
    8,
    "PWM_A:"
);

}
