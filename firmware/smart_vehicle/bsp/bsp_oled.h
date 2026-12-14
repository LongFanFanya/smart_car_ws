#ifndef BSP_OLED_H
#define BSP_OLED_H

#include "main.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* OLED 显示尺寸宏定义 */
#define OLED_WIDTH     128U    /*!< OLED 宽度，单位：像素 */
#define OLED_HEIGHT     64U    /*!< OLED 高度，单位：像素 */
#define OLED_PAGE_NUM    8U    /*!< OLED 页数（每页8行像素，64/8=8） */

#define OLED_CMD         0U    /*!< 写命令标识 */
#define OLED_DATA        1U    /*!< 写数据标识 */

/* ===================== 硬件引脚定义 ===================== */
/* 请根据实际电路连接修改以下引脚定义 */

#define OLED_CLK_GPIO_PORT     GPIOC   /*!< SPI 时钟引脚端口 */
#define OLED_CLK_GPIO_PIN      GPIO_PIN_14  /*!< SPI 时钟引脚 */

#define OLED_DIN_GPIO_PORT     GPIOB   /*!< SPI 数据引脚端口 */
#define OLED_DIN_GPIO_PIN      GPIO_PIN_5   /*!< SPI 数据引脚 */

#define OLED_RST_GPIO_PORT     GPIOB   /*!< 复位引脚端口 */
#define OLED_RST_GPIO_PIN      GPIO_PIN_4   /*!< 复位引脚 */

#define OLED_DC_GPIO_PORT      GPIOB   /*!< 数据/命令选择引脚端口 */
#define OLED_DC_GPIO_PIN       GPIO_PIN_3   /*!< 数据/命令选择引脚 */

/* ===================== 函数声明 ===================== */

/**
  * @brief  OLED 显示屏初始化
  * @note   初始化前需要确保 GPIO 时钟已开启，
  *         该函数会执行 OLED 的软复位、显示模式设置、
  *         亮度设置和清屏操作。
  * @retval None
  */
void OLED_Init(void);

/**
  * @brief  向 OLED 写入一个字节（命令或数据）
  * @param  data             待写入的字节数据
  * @param  data_or_command  写入类型：
  *                           - OLED_CMD（0）：写入命令
  *                           - OLED_DATA（1）：写入数据
  * @note   该函数通过 SPI 方式发送数据，
  *         发送前会自动拉低/拉高 DC 引脚以区分命令或数据。
  * @retval None
  */
void OLED_WriteByte(
    uint8_t data,
    uint8_t data_or_command
);

/**
  * @brief  设置 OLED 光标显示位置
  * @param  x     列地址，取值范围：0 ~ (OLED_WIDTH - 1)，即 0 ~ 127
  * @param  page  页地址（每页占8行像素），取值范围：0 ~ (OLED_PAGE_NUM - 1)，即 0 ~ 7
  * @note   页地址 0 对应屏幕顶部（第0~7行），
  *         页地址 7 对应屏幕底部（第56~63行）。
  * @retval None
  */
void OLED_SetPosition(
    uint8_t x,
    uint8_t page
);

/**
  * @brief  清空 OLED 屏幕（全屏填 0x00）
  * @note   此函数会将所有像素点熄灭，屏幕全黑。
  * @retval None
  */
void OLED_Clear(void);

/**
  * @brief  全屏填充指定数据
  * @param  data  填充值：
  *                - 0x00：全屏熄灭（黑色）
  *                - 0xFF：全屏点亮（白色）
  * @note   可用于测试屏幕是否完好或制作反色效果。
  * @retval None
  */
void OLED_Fill(uint8_t data);

/**
  * @brief  打开 OLED 显示
  * @note   执行后屏幕恢复显示内容。
  * @retval None
  */
void OLED_DisplayOn(void);

/**
  * @brief  关闭 OLED 显示
  * @note   执行后屏幕熄灭，但显存内容保持不变，
  *         调用 DisplayOn 可恢复显示。
  * @retval None
  */
void OLED_DisplayOff(void);

/**
  * @brief  在指定位置显示单个字符
  * @param  x         列地址，取值范围：0 ~ 127
  * @param  page      页地址，取值范围：0 ~ 7
  * @param  character 要显示的 ASCII 字符（如 'A'、'3'、'?' 等）
  * @note   字符为 8x16 像素点阵，横向占 8 列，纵向占 2 页（16行）。
  *         建议连续显示字符时，x 每次增加 8 以保持间距。
  * @retval None
  */
void OLED_ShowChar(
    uint8_t x,
    uint8_t page,
    char character
);

/**
  * @brief  在指定位置显示字符串
  * @param  x       起始列地址，取值范围：0 ~ 127
  * @param  page    起始页地址，取值范围：0 ~ 7
  * @param  string  要显示的字符串指针（以 '\0' 结尾）
  * @note   字符串会从指定位置开始连续显示，
  *         如果字符串过长，超出屏幕右侧的部分会被截断。
  * @retval None
  */
void OLED_ShowString(
    uint8_t x,
    uint8_t page,
    const char *string
);

/**
  * @brief  在指定位置显示无符号整数
  * @param  x       起始列地址，取值范围：0 ~ 127
  * @param  page    起始页地址，取值范围：0 ~ 7
  * @param  number  要显示的无符号整数（0 ~ 4294967295）
  * @param  length  显示位数（不足位时前面补 '0'）
  * @note   例如：OLED_ShowUnsignedNumber(0, 0, 42, 5) 显示 "00042"。
  *         如果实际数字位数超过 length，则按实际位数显示。
  * @retval None
  */
void OLED_ShowUnsignedNumber(
    uint8_t x,
    uint8_t page,
    uint32_t number,
    uint8_t length
);

/**
  * @brief  在指定位置显示有符号整数
  * @param  x       起始列地址，取值范围：0 ~ 127
  * @param  page    起始页地址，取值范围：0 ~ 7
  * @param  number  要显示的有符号整数（-2147483648 ~ 2147483647）
  * @param  length  显示位数（不含负号，不足位时前面补 '0'）
  * @note   负数会在最前面显示 '-' 号。
  *         例如：OLED_ShowSignedNumber(0, 0, -42, 5) 显示 "-00042"。
  * @retval None
  */
void OLED_ShowSignedNumber(
    uint8_t x,
    uint8_t page,
    int32_t number,
    uint8_t length
);
/**
  * @brief  显示浮点数（正数无符号，负数带负号）
  * @param  x         起始列地址，取值范围：0 ~ 127
  * @param  page      起始页地址，取值范围：0 ~ 7
  * @param  number    要显示的浮点数
  * @param  frac_len  小数位数（0~9），不足补零
  * @note   - 正数不显示 '+' 号，负数显示 '-' 号。
  *         - 使用 sprintf 转换，需在工程中启用微库的浮点支持。
  *         - 若小数位数为 0，则显示为整数（不显示小数点）。
  * @retval None
  */
void OLED_ShowFloat(uint8_t x, uint8_t page, float number, uint8_t frac_len);

void OLED_ShowDetail();


#ifdef __cplusplus
}
#endif

#endif /* BSP_OLED_H */
